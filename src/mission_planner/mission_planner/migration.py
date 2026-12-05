"""Convert legacy waypoint geometry into a validated solo GeoJSON document."""

import argparse
import json
import math
import sys
from dataclasses import dataclass, replace
from pathlib import Path

from swarm_geometry.geography import (
    GeographicOrigin,
    enu_to_geographic,
    geographic_to_enu,
)
from swarm_geometry.site_profile import SoloSite, load_solo_site

from .compiler import FlightIntent, parse_origin, select_intent
from .flight_plan import (
    JsonValue,
    decode_document,
    finite_number,
    object_fields,
    read_document,
)
from .geojson_plan import (
    SCHEMA_VERSION,
    Action,
    Mission,
    Step,
    identifier,
    maximum_stage_time_sec,
    minimum_stage_time_sec,
    parse_geojson,
    select_solo_route,
    site_pad,
    validate_solo_geometry,
)
from .lawnmower import Point

ADDITIONAL_CONVERSION_BUDGET_SEC: float = 3.0
MICROSECONDS_PER_SECOND: int = 1_000_000
UNMAPPED_FIELDS: dict[str, str] = {
    'roi': 'ROI',
    'region_of_interest': 'ROI',
    'look_at_point_of_interest': 'ROI',
    'look_at_offset': 'ROI',
    'orbit': 'orbit',
    'orbit_after_waypoints': 'orbit',
    'trajectory': 'timed trajectory',
    'waypoint_timeout_sec': 'per-waypoint timing',
    'mission_timeout_sec': 'mission timing',
    'timeout_sec': 'stage timing',
    'time_from_start_sec': 'timed trajectory',
}


@dataclass(frozen=True)
class ConversionContext:
    """Bind the legacy start, datum, and any estimator or heading snapshot to one ID."""

    vehicle_id: str
    start: GeographicOrigin
    estimator_reference: GeographicOrigin | None
    yaw_rad: float | None


def _source_time(value: JsonValue) -> int:
    """Require a positive ROS-compatible source timestamp in microseconds."""
    if type(value) is not int or not 0 < value < 2**64:
        raise ValueError('sample_time_usec must be a positive uint64')
    return value


def parse_context(context_json: str, profile: SoloSite) -> ConversionContext:
    """Require labeled and synchronized metric and heading input for offline conversion."""
    fields: dict[str, JsonValue] = object_fields(
        decode_document(context_json),
        {'vehicle_id', 'altitude_datum', 'start_position'},
        {'estimator_reference', 'sample_time_usec', 'heading'},
    )
    if fields['altitude_datum'] != profile['altitude_datum']:
        raise ValueError('conversion context altitude_datum must match the installed site')
    reference: GeographicOrigin | None = (
        parse_origin(fields['estimator_reference']) if 'estimator_reference' in fields else None
    )
    start_time_usec: int | None = (
        _source_time(fields['sample_time_usec']) if 'sample_time_usec' in fields else None
    )
    yaw_rad: float | None = None
    if 'heading' in fields:
        heading: dict[str, JsonValue] = object_fields(
            fields['heading'], {'frame_id', 'yaw_deg', 'sample_time_usec', 'valid'}
        )
        heading_time_usec: int = _source_time(heading['sample_time_usec'])
        yaw_deg: float = finite_number(heading['yaw_deg'], 'yaw_deg')
        if (
            heading['frame_id'] != 'local_enu'
            or heading['valid'] is not True
            or not -180.0 <= yaw_deg <= 180.0
            or start_time_usec is None
            or abs(heading_time_usec - start_time_usec)
            > profile['maximum_position_sample_gap_sec'] * MICROSECONDS_PER_SECOND
        ):
            raise ValueError('heading must be valid ENU yaw from the start snapshot')
        yaw_rad = math.radians(yaw_deg)
    return ConversionContext(
        identifier(fields['vehicle_id'], 'vehicle_id'),
        parse_origin(fields['start_position']),
        reference,
        yaw_rad,
    )


def _unmapped_behaviors(value: JsonValue) -> set[str]:
    """Find unsupported flight behaviors before interpreting their geometry."""
    if isinstance(value, dict):
        unmapped: set[str] = {UNMAPPED_FIELDS[key] for key in value if key in UNMAPPED_FIELDS}
        if value.get('type') in ('trajectory', 'timed_trajectory'):
            unmapped.add('timed trajectory')
        for member in value.values():
            unmapped.update(_unmapped_behaviors(member))
        return unmapped
    if isinstance(value, list):
        return set().union(*(_unmapped_behaviors(member) for member in value))
    return set()


def _waypoint_position(
    point: Point,
    intent: FlightIntent,
    context: ConversionContext,
) -> GeographicOrigin:
    """Resolve one legacy point once in its explicitly labeled coordinate frame."""
    if intent.origin is not None:
        height_m: float = 0.0 if intent.frame == 'wgs84' else intent.takeoff_altitude_m
        return enu_to_geographic(*point, height_m, intent.origin)
    if intent.frame == 'local_enu':
        if context.estimator_reference is None:
            raise ValueError('version 1 local_enu requires estimator_reference and start_position')
        return enu_to_geographic(*point, intent.takeoff_altitude_m, context.estimator_reference)
    if intent.frame == 'relative_body':
        if context.yaw_rad is None:
            raise ValueError('relative_body requires a valid timestamped start heading')
        cosine_yaw: float = math.cos(context.yaw_rad)
        sine_yaw: float = math.sin(context.yaw_rad)
        point = Point(
            point.east_m * cosine_yaw - point.north_m * sine_yaw,
            point.east_m * sine_yaw + point.north_m * cosine_yaw,
        )
    return enu_to_geographic(*point, intent.takeoff_altitude_m, context.start)


def _feature(step: Step, vehicle_id: str) -> dict[str, JsonValue]:
    """Encode a generated action in the coordinate order required by GeoJSON."""
    return {
        'type': 'Feature',
        'id': step.feature_id,
        'geometry': {
            'type': 'Point',
            'coordinates': [step.target.longitude_deg, step.target.latitude_deg],
        },
        'properties': {
            'vehicle_id': vehicle_id,
            'sequence': step.sequence,
            'action': step.action.value,
            'altitude_amsl_m': step.target.altitude_amsl_m,
            'timeout_sec': step.timeout_sec,
        },
    }


def convert_legacy(
    plan_json: str,
    mission_id: str,
    context: ConversionContext,
    profile: SoloSite,
) -> str:
    """Create a commissioned solo route or fail with an actionable conversion diagnostic."""
    mission_id = identifier(mission_id, 'mission_id')
    document: dict[str, JsonValue] = decode_document(plan_json)
    unmapped: set[str] = _unmapped_behaviors(document)
    if unmapped:
        raise ValueError(f'unmapped legacy behavior requires review: {", ".join(sorted(unmapped))}')
    intent: FlightIntent = select_intent(document, context.vehicle_id, require_solo=True)
    if intent.orbit is not None:
        raise ValueError('unmapped legacy behavior requires review: orbit')

    pad: GeographicOrigin = site_pad(profile)
    waypoints: list[GeographicOrigin] = [
        _waypoint_position(point, intent, context) for point in intent.waypoints
    ]
    takeoff_altitude_amsl_m: float = context.start.altitude_amsl_m + intent.takeoff_altitude_m
    if intent.frame == 'local_enu' and context.estimator_reference is not None:
        takeoff_altitude_amsl_m = (
            context.estimator_reference.altitude_amsl_m + intent.takeoff_altitude_m
        )
    if takeoff_altitude_amsl_m <= context.start.altitude_amsl_m:
        raise ValueError('legacy takeoff altitude must exceed the supplied start altitude')
    takeoff: GeographicOrigin = replace(pad, altitude_amsl_m=takeoff_altitude_amsl_m)

    last_east_m, last_north_m, _ = geographic_to_enu(waypoints[-1], pad)
    if math.hypot(last_east_m, last_north_m) > profile['horizontal_arrival_tolerance_m']:
        waypoints.append(replace(pad, altitude_amsl_m=waypoints[-1].altitude_amsl_m))
    ordered_targets: list[tuple[Action, GeographicOrigin]] = [
        (Action.TAKEOFF, takeoff),
        *((Action.GOTO, position) for position in waypoints),
        (Action.LAND, pad),
    ]

    features: list[JsonValue] = []
    budget_sec: float = 0.0
    last_enu: tuple[float, float, float] = geographic_to_enu(context.start, pad)
    for sequence, (action, target) in enumerate(ordered_targets, 1):
        target_enu: tuple[float, float, float] = geographic_to_enu(target, pad)
        minimum_sec: float = minimum_stage_time_sec(last_enu, target_enu, 0.0, profile)
        timeout_sec: float = min(
            maximum_stage_time_sec(action, profile),
            math.ceil(minimum_sec + ADDITIONAL_CONVERSION_BUDGET_SEC),
        )
        step = Step(f'step_{sequence}', sequence, action, target, timeout_sec)
        features.append(_feature(step, context.vehicle_id))
        budget_sec += timeout_sec
        last_enu = target_enu

    result: str = (
        json.dumps(
            {
                'type': 'FeatureCollection',
                'drone_swarming': {
                    'schema_version': SCHEMA_VERSION,
                    'mission_id': mission_id,
                    'site_profile': profile['site_profile'],
                    'mission_timeout_sec': budget_sec,
                },
                'features': features,
            },
            indent=2,
            allow_nan=False,
        )
        + '\n'
    )
    parsed: Mission = parse_geojson(result)
    route: tuple[Step, ...] = select_solo_route(parsed, context.vehicle_id, '', profile)
    validate_solo_geometry(route, context.start, profile)
    return result


def validate_main() -> int:
    """Check GeoJSON schema and route structure without starting ROS."""
    parser = argparse.ArgumentParser(description='Validate GeoJSON flight plan schema offline.')
    parser.add_argument('plan_file', type=Path)
    arguments: argparse.Namespace = parser.parse_args()
    try:
        mission: Mission = parse_geojson(read_document(arguments.plan_file))
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(f'{mission.mission_id} | schema valid | assignments={len(mission.routes)}')
    return 0


def convert_main() -> int:
    """Write fully validated GeoJSON to standard output using a supplied start snapshot."""
    parser = argparse.ArgumentParser(description='Convert a legacy flight plan to solo GeoJSON.')
    parser.add_argument('plan_file', type=Path)
    parser.add_argument('--context', type=Path, required=True)
    parser.add_argument('--mission-id', required=True)
    arguments: argparse.Namespace = parser.parse_args()
    try:
        profile: SoloSite = load_solo_site()
        context: ConversionContext = parse_context(read_document(arguments.context), profile)
        converted: str = convert_legacy(
            read_document(arguments.plan_file), arguments.mission_id, context, profile
        )
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(
        'Converted with installed arrival tolerances and generated stage budgets.', file=sys.stderr
    )
    print(converted, end='')
    return 0
