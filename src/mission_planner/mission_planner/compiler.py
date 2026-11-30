# Portions Copyright (c) 2026, vijaymanbajracharya. See LICENSE.sar-drone.
"""Compile fleet intent into fixed geographic destinations and bounded metric geometry."""

import math
import re
from dataclasses import dataclass
from struct import Struct
from typing import Literal, cast

from swarm_geometry.geography import POSITION_COMPARISON_TOLERANCE_M

from .flight_plan import (
    MAXIMUM_ACCEPTANCE_RADIUS_M,
    MAXIMUM_ORBIT_SPEED_M_S,
    MINIMUM_ORBIT_RADIUS_M,
    CircleOrbit,
    JsonValue,
    object_fields,
    finite_number,
    expand_path,
    decode_document,
    parse_legacy_fields,
)

from .geography import GeographicOrigin, enu_to_geographic, geographic_to_enu
from .lawnmower import MAXIMUM_MISSION_WAYPOINTS, Point

MAXIMUM_ASSIGNMENTS: int = 64
HARD_MAXIMUM_ALTITUDE_M: float = 120.0
HARD_MAXIMUM_DISTANCE_M: float = 1000.0
MAXIMUM_ORBIT_TIMEOUT_SEC: float = 600.0
MINIMUM_ORBIT_TIMEOUT_SEC: float = 60.0
ORBIT_APPROACH_MARGIN_SEC: float = 30.0
MAXIMUM_ORBIT_ACCELERATION_MPS2: float = 2.0
ROS_FLOAT32 = Struct('!f')
VEHICLE_ID_PATTERN: re.Pattern[str] = re.compile(r'[A-Za-z][A-Za-z0-9_-]{0,63}\Z')
Frame = Literal['local_enu', 'relative_enu', 'relative_body', 'shared_enu', 'wgs84']


@dataclass(frozen=True)
class PlanningLimits:
    """Bound each vehicle's flight and retain the execution boundary's orbit limits."""

    maximum_altitude_m: float = 30.0
    maximum_distance_m: float = 100.0
    maximum_orbit_radius_m: float = 20.0
    maximum_orbit_speed_mps: float = 3.0
    maximum_orbit_center_distance_m: float = 100.0

    def __post_init__(self) -> None:
        """Reject non-finite limits and values beyond the inherited hard bounds."""
        limits: tuple[tuple[float, float], ...] = (
            (self.maximum_altitude_m, HARD_MAXIMUM_ALTITUDE_M),
            (self.maximum_distance_m, HARD_MAXIMUM_DISTANCE_M),
            (self.maximum_orbit_radius_m, HARD_MAXIMUM_DISTANCE_M),
            (self.maximum_orbit_speed_mps, MAXIMUM_ORBIT_SPEED_M_S),
            (self.maximum_orbit_center_distance_m, HARD_MAXIMUM_DISTANCE_M),
        )
        if any(not math.isfinite(value) or not 0.0 < value <= maximum for value, maximum in limits):
            raise ValueError('invalid planner altitude, distance, radius, or speed limit')
        if self.maximum_orbit_radius_m < MINIMUM_ORBIT_RADIUS_M:
            message = 'orbit radius limit must be at least 1 m'
            raise ValueError(message)


@dataclass(frozen=True)
class StartingPosition:
    """Capture position, geographic reference, and optional yaw at command start."""

    east_m: float
    north_m: float
    up_m: float
    reference: GeographicOrigin | None = None
    yaw_rad: float | None = None
    geographic_position: GeographicOrigin | None = None

    def __post_init__(self) -> None:
        """Reject unavailable or non-finite local coordinates before compiling a plan."""
        if not all(math.isfinite(value) for value in (self.east_m, self.north_m, self.up_m)):
            raise ValueError('starting local_enu position must be finite')


@dataclass(frozen=True)
class MissionInstructions:
    """Retain fixed geographic destinations after resolving the selected input frame once."""

    takeoff_altitude_m: float
    waypoint_positions: tuple[GeographicOrigin, ...]
    position_tolerance_m: float
    orbit_center_geographic: GeographicOrigin | None
    orbit_radius_m: float = 0.0
    orbit_speed_mps: float = 0.0
    orbit_timeout_sec: float = 0.0
    landing_position: GeographicOrigin | None = None


@dataclass(frozen=True)
class FlightIntent:
    """Retain canonical geometry independently of any vehicle's estimator origin."""

    frame: Frame
    takeoff_altitude_m: float
    acceptance_radius_m: float
    waypoints: tuple[Point, ...]
    orbit: CircleOrbit | None
    origin: GeographicOrigin | None
    geographic_waypoints: tuple[GeographicOrigin, ...] | None = None
    landing_position: GeographicOrigin | None = None


def parse_origin(value: JsonValue) -> GeographicOrigin:
    """Decode WGS84 coordinates and explicit AMSL height."""
    origin: dict[str, JsonValue] = object_fields(
        value, {'latitude_deg', 'longitude_deg', 'altitude_amsl_m'}
    )
    return GeographicOrigin(
        finite_number(origin['latitude_deg'], 'latitude_deg'),
        finite_number(origin['longitude_deg'], 'longitude_deg'),
        finite_number(origin['altitude_amsl_m'], 'altitude_amsl_m'),
    )


def geographic_pair(value: JsonValue, altitude_amsl_m: float) -> GeographicOrigin:
    """Decode a latitude/longitude pair without using GeoJSON's longitude-first order."""
    if not isinstance(value, list) or len(value) != 2:
        raise ValueError('GPS coordinates must be [latitude_deg, longitude_deg] pairs')
    return GeographicOrigin(
        finite_number(value[0], 'latitude_deg'),
        finite_number(value[1], 'longitude_deg'),
        altitude_amsl_m,
    )


def _encode_positive_float32(
    value: float, field: str, maximum: float, minimum: float = 0.0
) -> float:
    """Validate a required positive ROS scalar before and after binary32 encoding."""
    if not 0.0 < value <= maximum or value < minimum:
        raise ValueError(f'{field} must be positive and within [{minimum:g}, {maximum:g}]')
    encoded: float = ROS_FLOAT32.unpack(ROS_FLOAT32.pack(value))[0]
    if not 0.0 < encoded <= maximum or encoded < minimum:
        raise ValueError(f'{field} encodes outside the positive ROS float32 bounds')
    return encoded


def project_path(
    path: dict[str, JsonValue], altitude_amsl_m: float
) -> tuple[dict[str, JsonValue], GeographicOrigin]:
    """Use a path-derived shared anchor so fleet GPS routes expand identically."""
    anchor: GeographicOrigin | None = None

    def project_point(value: JsonValue) -> list[JsonValue]:
        """Project each geographic vertex into the path's shared planning frame."""
        nonlocal anchor
        position: GeographicOrigin = geographic_pair(value, altitude_amsl_m)
        if anchor is None:
            anchor = position
        east_m, north_m, _ = geographic_to_enu(position, anchor)
        return [east_m, north_m]

    projected: dict[str, JsonValue] = dict(path)
    if path.get('type') == 'waypoints':
        points: JsonValue = path.get('points')
        if not isinstance(points, list) or not 1 <= len(points) <= MAXIMUM_MISSION_WAYPOINTS:
            raise ValueError('waypoint count must be between 1 and 256')
        projected['points'] = [project_point(point) for point in points]
    elif path.get('type') == 'circle':
        projected['center'] = project_point(path.get('center'))
    elif path.get('type') == 'lawnmower':
        area: dict[str, JsonValue] = object_fields(
            path.get('area'), {'type'}, {'vertices', 'center', 'radius_m'}
        )
        projected_area: dict[str, JsonValue] = dict(area)
        if area['type'] == 'polygon':
            vertices: JsonValue = area.get('vertices')
            if not isinstance(vertices, list) or not 3 <= len(vertices) <= 512:
                raise ValueError('polygon vertex count must be between 3 and 512')
            projected_area['vertices'] = [project_point(vertex) for vertex in vertices]
        elif area['type'] == 'circle':
            projected_area['center'] = project_point(area.get('center'))
        else:
            raise ValueError('lawnmower area type must be polygon or circle')
        projected['area'] = projected_area
    else:
        raise ValueError('path type must be waypoints, circle, or lawnmower')
    if anchor is None:
        raise ValueError('GPS path has no coordinates')
    return projected, anchor


def parse_intent(entry: dict[str, JsonValue]) -> FlightIntent:
    """Validate one assignment without needing another vehicle's local reference."""
    required: set[str] = {
        'frame_id',
        'takeoff_altitude_m',
        'waypoint_acceptance_radius_m',
        'path',
    }
    object_fields(
        entry,
        required | {'vehicle_ids'},
        {'origin', 'altitude_amsl_m', 'landing_position'},
    )
    frame_value: JsonValue = entry['frame_id']
    if frame_value not in ('relative_enu', 'relative_body', 'shared_enu', 'wgs84'):
        raise ValueError('version 2 requires relative_enu, relative_body, shared_enu, or wgs84')
    # Membership validation above narrows the external string to the supported frame set.
    frame: Frame = cast(Frame, frame_value)
    altitude_m: float = finite_number(entry['takeoff_altitude_m'], 'takeoff_altitude_m', True)
    if altitude_m > HARD_MAXIMUM_ALTITUDE_M:
        raise ValueError('takeoff altitude exceeds the 120 m hard limit')
    acceptance_m: float = finite_number(
        entry['waypoint_acceptance_radius_m'], 'waypoint_acceptance_radius_m', True
    )
    if acceptance_m > MAXIMUM_ACCEPTANCE_RADIUS_M:
        raise ValueError('waypoint acceptance radius exceeds 10 m')
    origin: GeographicOrigin | None = None
    altitude_amsl_m: float | None = None
    if frame == 'wgs84':
        if 'altitude_amsl_m' not in entry or 'origin' in entry:
            raise ValueError('wgs84 requires altitude_amsl_m and does not accept origin')
        altitude_amsl_m = finite_number(entry['altitude_amsl_m'], 'altitude_amsl_m')
    elif 'altitude_amsl_m' in entry:
        raise ValueError('relative_enu uses altitude above its origin, not altitude_amsl_m')
    elif 'origin' in entry:
        origin = parse_origin(entry['origin'])
    path: JsonValue = entry['path']
    if not isinstance(path, dict):
        raise ValueError('path must be an object')
    if frame == 'shared_enu' and origin is None:
        raise ValueError('shared_enu requires a geographic origin')
    if frame == 'relative_body' and origin is not None:
        raise ValueError('relative_body does not accept a geographic origin')
    landing_position: GeographicOrigin | None = (
        parse_origin(entry['landing_position']) if 'landing_position' in entry else None
    )
    if landing_position is not None and path.get('type') == 'circle':
        raise ValueError('explicit landing position requires native landing without a circle')
    if path.get('type') == 'waypoints' and path.get('points') == []:
        object_fields(path, {'type', 'points'})
        if landing_position is None:
            raise ValueError('an empty waypoint route requires an explicit landing position')
        return FlightIntent(
            frame, altitude_m, acceptance_m, (), None, origin, landing_position=landing_position
        )
    geographic_waypoints: tuple[GeographicOrigin, ...] | None = None
    if frame == 'wgs84' and altitude_amsl_m is not None:
        if path.get('type') == 'waypoints':
            points: JsonValue = path.get('points')
            if not isinstance(points, list) or not 1 <= len(points) <= MAXIMUM_MISSION_WAYPOINTS:
                raise ValueError('waypoint count must be between 1 and 256')
            geographic_waypoints = tuple(
                geographic_pair(point, altitude_amsl_m) for point in points
            )
        path, origin = project_path(path, altitude_amsl_m)
    waypoints, orbit = expand_path(path, HARD_MAXIMUM_DISTANCE_M)
    if any(math.hypot(*point) > HARD_MAXIMUM_DISTANCE_M for point in waypoints):
        raise ValueError('path exceeds the 1000 m hard planning envelope')
    return FlightIntent(
        frame,
        altitude_m,
        acceptance_m,
        tuple(waypoints),
        orbit,
        origin,
        geographic_waypoints,
        landing_position,
    )


def select_intent(document: dict[str, JsonValue], vehicle_id: str) -> FlightIntent:
    """Require exactly one explicit assignment for this vehicle in a fleet document."""
    if not VEHICLE_ID_PATTERN.fullmatch(vehicle_id):
        raise ValueError(
            'vehicle_id must be 1 to 64 ASCII letters, digits, underscores, or hyphens, starting with a letter'
        )
    version: JsonValue = document.get('version')
    if type(version) is not int:
        raise ValueError('version must be integer 1 or 2')
    if version == 1:
        legacy = parse_legacy_fields(document, HARD_MAXIMUM_ALTITUDE_M, HARD_MAXIMUM_DISTANCE_M)
        return FlightIntent(
            'local_enu',
            legacy.takeoff_altitude_m,
            legacy.waypoint_acceptance_radius_m,
            legacy.waypoints,
            legacy.orbit,
            None,
        )
    if version != 2:
        raise ValueError('unsupported flight plan version')
    object_fields(document, {'version', 'missions'})
    missions: JsonValue = document['missions']
    if not isinstance(missions, list) or not 1 <= len(missions) <= MAXIMUM_ASSIGNMENTS:
        raise ValueError('missions must contain 1 to 64 explicit assignments')
    assigned_ids: set[str] = set()
    selected: FlightIntent | None = None
    for value in missions:
        if not isinstance(value, dict):
            raise ValueError('each mission assignment must be an object')
        identifiers: JsonValue = value.get('vehicle_ids')
        if not isinstance(identifiers, list) or not 1 <= len(identifiers) <= MAXIMUM_ASSIGNMENTS:
            raise ValueError('vehicle_ids must contain 1 to 64 explicit vehicle IDs')
        for identifier in identifiers:
            if not isinstance(identifier, str) or not VEHICLE_ID_PATTERN.fullmatch(identifier):
                raise ValueError('invalid assignment vehicle ID')
            if identifier in assigned_ids:
                raise ValueError(f'duplicate assignment for vehicle {identifier}')
            assigned_ids.add(identifier)
        intent: FlightIntent = parse_intent(value)
        if vehicle_id in identifiers:
            selected = intent
    if selected is None:
        raise ValueError(f'no mission assignment for vehicle {vehicle_id}')
    return selected


def compile_plan(
    plan_json: str,
    vehicle_id: str,
    start: StartingPosition,
    limits: PlanningLimits = PlanningLimits(),
) -> MissionInstructions:
    """Resolve input coordinates once and validate the entire geographic route before flight."""
    intent: FlightIntent = select_intent(decode_document(plan_json), vehicle_id)
    if start.geographic_position is not None:
        starting_global: GeographicOrigin = start.geographic_position
    elif start.reference is not None:
        starting_global = enu_to_geographic(
            start.east_m, start.north_m, start.up_m, start.reference
        )
    else:
        raise ValueError('all missions require a valid geographic reference and position')
    if intent.frame == 'relative_body' and (
        start.yaw_rad is None or not math.isfinite(start.yaw_rad)
    ):
        raise ValueError('relative_body requires valid command-start yaw')
    takeoff_climb_m: float = intent.takeoff_altitude_m
    if intent.frame == 'local_enu':
        takeoff_climb_m -= start.up_m
    takeoff_climb_m = _encode_positive_float32(
        takeoff_climb_m, 'takeoff climb (m)', limits.maximum_altitude_m
    )
    if starting_global.altitude_amsl_m + takeoff_climb_m <= starting_global.altitude_amsl_m:
        raise ValueError('takeoff climb (m) does not increase the AMSL altitude')
    acceptance_radius_m: float = _encode_positive_float32(
        intent.acceptance_radius_m, 'waypoint acceptance radius (m)', MAXIMUM_ACCEPTANCE_RADIUS_M
    )

    def destination(point: Point, stage: str) -> GeographicOrigin:
        """Resolve shared-map geometry or one captured relative position and heading."""
        if intent.origin is not None:
            height_m: float = 0.0 if intent.frame == 'wgs84' else intent.takeoff_altitude_m
            return enu_to_geographic(*point, height_m, intent.origin)
        if intent.frame == 'local_enu':
            if start.reference is None:
                raise ValueError('legacy local_enu requires the estimator geographic reference')
            return enu_to_geographic(*point, intent.takeoff_altitude_m, start.reference)
        east_m, north_m = point
        if math.hypot(east_m, north_m) > limits.maximum_distance_m:
            raise ValueError(f'{stage} exceeds the configured horizontal distance from mission start')
        if intent.frame == 'relative_body' and start.yaw_rad is not None:
            east_m, north_m = (
                math.cos(start.yaw_rad) * point.east_m - math.sin(start.yaw_rad) * point.north_m,
                math.sin(start.yaw_rad) * point.east_m + math.cos(start.yaw_rad) * point.north_m,
            )
        return enu_to_geographic(east_m, north_m, intent.takeoff_altitude_m, starting_global)

    def validate_destination(
        position: GeographicOrigin, stage: str, radius_m: float = 0.0, *, requires_climb: bool = True
    ) -> None:
        """Bound geographic destinations in meters about the captured launch position."""
        east_m, north_m, up_m = geographic_to_enu(position, starting_global)
        if (
            math.hypot(east_m, north_m) + radius_m
            > limits.maximum_distance_m + POSITION_COMPARISON_TOLERANCE_M
        ):
            raise ValueError(f'{stage} exceeds the configured horizontal distance from mission start')
        if abs(up_m) > limits.maximum_altitude_m + POSITION_COMPARISON_TOLERANCE_M:
            raise ValueError(f'{stage} altitude exceeds the configured limit from mission start')
        if requires_climb and up_m <= 0.0:
            raise ValueError(f'{stage} altitude must be above mission start')

    positions: tuple[GeographicOrigin, ...] = (
        intent.geographic_waypoints
        if intent.geographic_waypoints is not None
        else tuple(
            destination(point, f'waypoint {index}')
            for index, point in enumerate(intent.waypoints, start=1)
        )
    )
    for index, position in enumerate(positions, start=1):
        validate_destination(position, f'waypoint {index}')
    if intent.landing_position is not None:
        validate_destination(intent.landing_position, 'landing', requires_climb=False)
    if intent.orbit is None:
        return MissionInstructions(
            takeoff_climb_m,
            positions,
            acceptance_radius_m,
            None,
            landing_position=intent.landing_position,
        )
    orbit: CircleOrbit = intent.orbit
    radius_m: float = _encode_positive_float32(
        orbit.radius_m, 'orbit radius (m)', limits.maximum_orbit_radius_m, MINIMUM_ORBIT_RADIUS_M
    )
    speed_mps: float = _encode_positive_float32(
        orbit.speed_m_s, 'orbit speed (m/s)', limits.maximum_orbit_speed_mps
    )
    center: GeographicOrigin = destination(orbit.center, 'orbit center')
    validate_destination(center, 'orbit sweep', max(orbit.radius_m, radius_m))
    if start.reference is None:
        raise ValueError('orbit center requires a valid estimator geographic reference')
    center_east_m, center_north_m, _ = geographic_to_enu(center, start.reference)
    if math.hypot(center_east_m, center_north_m) > limits.maximum_orbit_center_distance_m:
        raise ValueError('orbit center exceeds the vehicle-control local-origin distance limit')
    if (
        orbit.speed_m_s**2 / orbit.radius_m >= MAXIMUM_ORBIT_ACCELERATION_MPS2
        or speed_mps**2 / radius_m >= MAXIMUM_ORBIT_ACCELERATION_MPS2
    ):
        raise ValueError('orbit acceleration must be below 2 m/s^2')
    revolution_sec: float = max(
        math.tau * orbit.radius_m / orbit.speed_m_s, math.tau * radius_m / speed_mps
    )
    timeout_sec: float = _encode_positive_float32(
        max(MINIMUM_ORBIT_TIMEOUT_SEC, revolution_sec + ORBIT_APPROACH_MARGIN_SEC),
        'orbit duration (s)',
        MAXIMUM_ORBIT_TIMEOUT_SEC,
    )
    return MissionInstructions(
        takeoff_climb_m,
        positions,
        acceptance_radius_m,
        center,
        radius_m,
        speed_mps,
        timeout_sec,
    )
