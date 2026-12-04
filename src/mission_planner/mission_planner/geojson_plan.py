"""Validate GeoJSON syntax, solo assignment, and surveyed flight bounds."""

import math
from dataclasses import dataclass
from enum import Enum, StrEnum, auto

from swarm_geometry.geography import (
    POSITION_COMPARISON_TOLERANCE_M,
    GeographicOrigin,
    geographic_to_enu,
)
from swarm_geometry.site_profile import SoloSite

from .compiler import MAXIMUM_ASSIGNMENTS, VEHICLE_ID_PATTERN
from .flight_plan import JsonValue, decode_document, finite_number, object_fields
from .lawnmower import MAXIMUM_MISSION_WAYPOINTS

MAXIMUM_FEATURES: int = 1024
MAXIMUM_DOCUMENT_TIMEOUT_SEC: float = 3600.0
SCHEMA_VERSION: int = 1


class ValidationCode(Enum):
    """Name the diagnostics exported by the PlanFlight response."""

    INVALID_DOCUMENT = auto()
    MULTI_VEHICLE_UNSUPPORTED = auto()
    WRONG_VEHICLE = auto()
    PROFILE_MISMATCH = auto()
    START_UNAVAILABLE = auto()
    OUTSIDE_VOLUME = auto()
    INFEASIBLE_TIMING = auto()
    INVALID_ROUTE = auto()


class PlanValidationError(ValueError):
    """Carry a stable wire diagnostic with a human-readable failure."""

    def __init__(self, code: ValidationCode, message: str) -> None:
        """Associate a rejected input with its diagnostic."""
        self.code: ValidationCode = code
        super().__init__(f'{code.name}: {message}')


class Action(StrEnum):
    """Identify executable step actions by their GeoJSON property values."""

    TAKEOFF = auto()
    GOTO = auto()
    HOLD = auto()
    LAND = auto()


@dataclass(frozen=True)
class Step:
    """Store one ordered action and its fixed WGS84 and AMSL target."""

    feature_id: str
    sequence: int
    action: Action
    target: GeographicOrigin
    timeout_sec: float
    hold_duration_sec: float = 0.0


@dataclass(frozen=True)
class Mission:
    """Store all structural assignments from one GeoJSON feature collection."""

    mission_id: str
    site_profile: str
    timeout_sec: float
    routes: dict[str, tuple[Step, ...]]


def identifier(value: JsonValue, name: str) -> str:
    """Accept an ASCII identifier shared by GeoJSON and the ROS assignment contract."""
    if not isinstance(value, str) or not VEHICLE_ID_PATTERN.fullmatch(value):
        raise ValueError(f'{name} must be 1 to 64 ASCII ID characters starting with a letter')
    return value


def _parse_step(value: JsonValue) -> tuple[str, Step]:
    """Validate one GeoJSON Point feature and return its explicit vehicle assignment."""
    feature: dict[str, JsonValue] = object_fields(value, {'type', 'id', 'geometry', 'properties'})
    geometry: dict[str, JsonValue] = object_fields(feature['geometry'], {'type', 'coordinates'})
    coordinates: JsonValue = geometry['coordinates']
    if (
        feature['type'] != 'Feature'
        or geometry['type'] != 'Point'
        or not isinstance(coordinates, list)
        or len(coordinates) != 2
    ):
        raise ValueError('every feature must contain a Point with two coordinates')

    required: set[str] = {'vehicle_id', 'sequence', 'action', 'altitude_amsl_m', 'timeout_sec'}
    properties: dict[str, JsonValue] = object_fields(
        feature['properties'], required, {'duration_sec'}
    )
    action_value: JsonValue = properties['action']
    if not isinstance(action_value, str):
        raise ValueError('action must be takeoff, goto, hold, or land')
    action = Action(action_value)
    if ('duration_sec' in properties) != (action == Action.HOLD):
        raise ValueError('duration_sec is required for hold and allowed only on hold')
    sequence: JsonValue = properties['sequence']
    if type(sequence) is not int or not 1 <= sequence <= MAXIMUM_MISSION_WAYPOINTS:
        raise ValueError('sequence must be an integer from 1 to 256')
    target = GeographicOrigin(
        finite_number(coordinates[1], 'latitude_deg'),
        finite_number(coordinates[0], 'longitude_deg'),
        finite_number(properties['altitude_amsl_m'], 'altitude_amsl_m'),
    )
    timeout_sec: float = finite_number(properties['timeout_sec'], 'timeout_sec', True)
    hold_duration_sec: float = (
        finite_number(properties['duration_sec'], 'duration_sec', True)
        if action == Action.HOLD
        else 0.0
    )
    return identifier(properties['vehicle_id'], 'vehicle_id'), Step(
        identifier(feature['id'], 'feature id'),
        sequence,
        action,
        target,
        timeout_sec,
        hold_duration_sec,
    )


def _validate_structure(route: tuple[Step, ...], mission_timeout_sec: float) -> None:
    """Require a contiguous takeoff, airborne sequence, and terminal landing."""
    if (
        len(route) > MAXIMUM_MISSION_WAYPOINTS
        or any(step.sequence != index for index, step in enumerate(route, 1))
        or route[0].action != Action.TAKEOFF
        or route[-1].action != Action.LAND
        or any(step.action not in (Action.GOTO, Action.HOLD) for step in route[1:-1])
        or not any(step.action == Action.GOTO for step in route)
    ):
        raise PlanValidationError(
            ValidationCode.INVALID_ROUTE,
            'sequence must start with takeoff, include goto, and end with land',
        )
    for previous, current in zip(route, route[1:]):
        if current.action == Action.HOLD and current.target != previous.target:
            raise PlanValidationError(
                ValidationCode.INVALID_ROUTE, f'{current.feature_id} must hold the preceding target'
            )
    if math.fsum(step.timeout_sec for step in route) > mission_timeout_sec or any(
        step.hold_duration_sec >= step.timeout_sec for step in route
    ):
        raise PlanValidationError(
            ValidationCode.INFEASIBLE_TIMING,
            'step budgets must fit the mission and each hold deadline',
        )


def parse_geojson(plan_json: str) -> Mission:
    """Decode schema v1 without requiring a site installation or vehicle state."""
    try:
        document: dict[str, JsonValue] = object_fields(
            decode_document(plan_json), {'type', 'drone_swarming', 'features'}
        )
        schema: dict[str, JsonValue] = object_fields(
            document['drone_swarming'],
            {'schema_version', 'mission_id', 'site_profile', 'mission_timeout_sec'},
        )
        version: JsonValue = schema['schema_version']
        if (
            document['type'] != 'FeatureCollection'
            or type(version) is not int
            or version != SCHEMA_VERSION
        ):
            raise ValueError('expected a schema_version 1 FeatureCollection')
        mission_id: str = identifier(schema['mission_id'], 'mission_id')
        site_profile: str = identifier(schema['site_profile'], 'site_profile')
        timeout_sec: float = finite_number(
            schema['mission_timeout_sec'], 'mission_timeout_sec', True
        )
        features: JsonValue = document['features']
        if not isinstance(features, list) or not 1 <= len(features) <= MAXIMUM_FEATURES:
            raise ValueError('feature count must be between 1 and 1024')
        groups: dict[str, list[Step]] = {}
        feature_ids: set[str] = set()
        for value in features:
            vehicle_id, step = _parse_step(value)
            if step.feature_id in feature_ids:
                raise ValueError(f'duplicate feature ID {step.feature_id}')
            feature_ids.add(step.feature_id)
            groups.setdefault(vehicle_id, []).append(step)
        if len(groups) > MAXIMUM_ASSIGNMENTS:
            raise ValueError('document exceeds 64 vehicles')
    except ValueError as error:
        raise PlanValidationError(ValidationCode.INVALID_DOCUMENT, str(error)) from error

    if timeout_sec > MAXIMUM_DOCUMENT_TIMEOUT_SEC or any(
        step.timeout_sec > MAXIMUM_DOCUMENT_TIMEOUT_SEC
        for group in groups.values()
        for step in group
    ):
        raise PlanValidationError(ValidationCode.INFEASIBLE_TIMING, 'deadline exceeds 3600 seconds')
    routes: dict[str, tuple[Step, ...]] = {
        vehicle_id: tuple(sorted(steps, key=lambda step: step.sequence))
        for vehicle_id, steps in groups.items()
    }
    for route in routes.values():
        _validate_structure(route, timeout_sec)
    return Mission(mission_id, site_profile, timeout_sec, routes)


def select_solo_route(
    mission: Mission,
    vehicle_id: str,
    requested_profile: str,
    profile: SoloSite,
) -> tuple[Step, ...]:
    """Select only a sole matching assignment validated against the installed site ID."""
    if len(mission.routes) != 1:
        raise PlanValidationError(
            ValidationCode.MULTI_VEHICLE_UNSUPPORTED, 'solo execution requires exactly one vehicle'
        )
    if vehicle_id not in mission.routes:
        raise PlanValidationError(
            ValidationCode.WRONG_VEHICLE, 'assignment does not match vehicle_id'
        )
    if mission.site_profile != profile['site_profile'] or requested_profile not in (
        '',
        profile['site_profile'],
    ):
        raise PlanValidationError(
            ValidationCode.PROFILE_MISMATCH, 'profile does not match the installed site'
        )
    if mission.timeout_sec > profile['maximum_mission_timeout_sec']:
        raise PlanValidationError(
            ValidationCode.INFEASIBLE_TIMING, 'mission exceeds the site deadline cap'
        )
    return mission.routes[vehicle_id]


def site_pad(profile: SoloSite) -> GeographicOrigin:
    """Construct the surveyed pad location in the profile's vertical datum."""
    return GeographicOrigin(
        profile['pad_latitude_deg'], profile['pad_longitude_deg'], profile['pad_altitude_amsl_m']
    )


def minimum_travel_sec(distance_m: float, speed_mps: float, acceleration_mps2: float) -> float:
    """Compute a rest-to-rest lower bound for a triangular or trapezoidal speed profile."""
    if distance_m <= speed_mps**2 / acceleration_mps2:
        return 2.0 * math.sqrt(distance_m / acceleration_mps2)
    return distance_m / speed_mps + speed_mps / acceleration_mps2


def minimum_stage_time_sec(
    origin_enu: tuple[float, float, float],
    target_enu: tuple[float, float, float],
    hold_duration_sec: float,
    profile: SoloSite,
) -> float:
    """Budget simultaneous horizontal and vertical travel, settling, and elapsed hold."""
    horizontal_time_sec: float = minimum_travel_sec(
        math.hypot(target_enu[0] - origin_enu[0], target_enu[1] - origin_enu[1]),
        profile['maximum_horizontal_speed_mps'],
        profile['maximum_horizontal_acceleration_mps2'],
    )
    vertical_time_sec: float = minimum_travel_sec(
        abs(target_enu[2] - origin_enu[2]),
        profile['maximum_vertical_speed_mps'],
        profile['maximum_vertical_acceleration_mps2'],
    )
    return (
        max(horizontal_time_sec, vertical_time_sec)
        + profile['settling_duration_sec']
        + profile['command_margin_sec']
        + hold_duration_sec
    )


def maximum_stage_time_sec(action: Action, profile: SoloSite) -> float:
    """Return the commissioned cap for a single action."""
    return {
        Action.TAKEOFF: profile['maximum_takeoff_timeout_sec'],
        Action.GOTO: profile['maximum_goto_timeout_sec'],
        Action.HOLD: profile['maximum_hold_timeout_sec'],
        Action.LAND: profile['maximum_land_timeout_sec'],
    }[action]


def validate_solo_geometry(
    route: tuple[Step, ...],
    starting_position: GeographicOrigin,
    profile: SoloSite,
) -> None:
    """Check the start, every leg, the guarded approach, and site deadline feasibility."""
    pad: GeographicOrigin = site_pad(profile)
    try:
        start_east_m, start_north_m, start_up_m = geographic_to_enu(starting_position, pad)
    except ValueError as error:
        raise PlanValidationError(ValidationCode.START_UNAVAILABLE, str(error)) from error
    if (
        math.hypot(start_east_m, start_north_m) > profile['maximum_start_horizontal_error_m']
        or abs(start_up_m) > profile['maximum_ground_altitude_error_m']
    ):
        raise PlanValidationError(
            ValidationCode.START_UNAVAILABLE, 'start is outside the surveyed pad bounds'
        )

    previous_enu = (start_east_m, start_north_m, start_up_m)
    margin_m: float = profile['containment_margin_m']
    for step in route:
        try:
            east_m, north_m, up_m = geographic_to_enu(step.target, pad)
        except ValueError as error:
            raise PlanValidationError(ValidationCode.OUTSIDE_VOLUME, str(error)) from error
        if step.action in (Action.TAKEOFF, Action.LAND) and (
            math.hypot(east_m, north_m) > POSITION_COMPARISON_TOLERANCE_M
        ):
            raise PlanValidationError(
                ValidationCode.OUTSIDE_VOLUME, f'{step.feature_id} must target the surveyed pad'
            )
        if step.action == Action.LAND:
            if abs(up_m) > POSITION_COMPARISON_TOLERANCE_M:
                raise PlanValidationError(
                    ValidationCode.OUTSIDE_VOLUME,
                    f'{step.feature_id} must use the pad elevation in AMSL',
                )
            if math.hypot(*previous_enu[:2]) > profile['horizontal_arrival_tolerance_m']:
                raise PlanValidationError(
                    ValidationCode.INVALID_ROUTE,
                    f'{step.feature_id} requires a settled approach over the pad',
                )
        elif not (
            profile['minimum_cruise_altitude_amsl_m']
            <= step.target.altitude_amsl_m
            <= profile['maximum_cruise_altitude_amsl_m']
        ):
            raise PlanValidationError(
                ValidationCode.OUTSIDE_VOLUME, f'{step.feature_id} violates cruise altitude bounds'
            )

        # The inset rectangle is convex, so the full straight leg fits when its endpoints fit.
        if not (
            profile['minimum_east_m'] + margin_m <= east_m <= profile['maximum_east_m'] - margin_m
            and profile['minimum_north_m'] + margin_m
            <= north_m
            <= profile['maximum_north_m'] - margin_m
        ):
            raise PlanValidationError(
                ValidationCode.OUTSIDE_VOLUME, f'{step.feature_id} violates the inset site bounds'
            )

        step_enu = (east_m, north_m, up_m)
        minimum_timeout_sec: float = minimum_stage_time_sec(
            previous_enu, step_enu, step.hold_duration_sec, profile
        )
        maximum_timeout_sec: float = maximum_stage_time_sec(step.action, profile)
        if not minimum_timeout_sec <= step.timeout_sec <= maximum_timeout_sec:
            raise PlanValidationError(
                ValidationCode.INFEASIBLE_TIMING,
                f'{step.feature_id} requires {minimum_timeout_sec:.2f} to {maximum_timeout_sec:.2f} seconds',
            )
        previous_enu = step_enu
