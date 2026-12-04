"""Verify schema boundaries, geographic admission, and offline conversion."""

import json
from pathlib import Path

import pytest
from swarm_geometry.geography import (
    GeographicOrigin,
    enu_to_geographic,
    geographic_to_enu,
)
from swarm_geometry.site_profile import SoloSite, load_solo_site

from mission_planner.flight_plan import JsonValue
from mission_planner.geojson_plan import (
    Action,
    Mission,
    PlanValidationError,
    Step,
    ValidationCode,
    parse_geojson,
    select_solo_route,
    site_pad,
    validate_solo_geometry,
)
from mission_planner.migration import ConversionContext, convert_legacy, parse_context

FIXTURES: Path = Path(__file__).resolve().parents[3] / 'tests' / 'fixtures' / 'gps_mission'
SOLO_JSON: str = (FIXTURES / 'solo.geojson').read_text(encoding='utf-8')
DUAL_JSON: str = (FIXTURES / 'dual.geojson').read_text(encoding='utf-8')
PROFILE: SoloSite = load_solo_site()
PAD: GeographicOrigin = site_pad(PROFILE)


def validate_solo(
    plan_json: str, vehicle_id: str = 'uav_1', profile_id: str = ''
) -> tuple[Step, ...]:
    """Apply the active profile's admission checks to a supplied fixture."""
    mission: Mission = parse_geojson(plan_json)
    route: tuple[Step, ...] = select_solo_route(mission, vehicle_id, profile_id, PROFILE)
    validate_solo_geometry(route, PAD, PROFILE)
    return route


def test_solo_steps_keep_feature_order_and_fixed_targets() -> None:
    """Feature order in the file stays independent of step order."""
    document: dict[str, JsonValue] = json.loads(SOLO_JSON)
    document['features'] = list(reversed(document['features']))
    route: tuple[Step, ...] = validate_solo(json.dumps(document))
    assert [step.feature_id for step in route] == [
        'solo_takeoff',
        'solo_north',
        'solo_hold',
        'solo_return',
        'solo_land',
    ]
    assert route[2].action == Action.HOLD
    assert route[2].target == route[1].target
    assert route[2].hold_duration_sec == 5.0
    assert geographic_to_enu(route[1].target, PAD) == pytest.approx((0.0, 6.671696, 3.0), abs=0.001)


def test_dual_schema_and_solo_rejection_are_independent() -> None:
    """The future profile needs neither publication nor a configured site to validate schema."""
    mission: Mission = parse_geojson(DUAL_JSON)
    assert tuple(mission.routes) == ('uav_1', 'uav_2')
    with pytest.raises(PlanValidationError) as raised:
        select_solo_route(mission, 'uav_1', '', PROFILE)
    assert raised.value.code == ValidationCode.MULTI_VEHICLE_UNSUPPORTED


@pytest.mark.parametrize(
    ('vehicle_id', 'profile_id', 'code'),
    [
        ('uav_2', '', ValidationCode.WRONG_VEHICLE),
        ('uav_1', 'other_profile', ValidationCode.PROFILE_MISMATCH),
    ],
)
def test_execution_identity(vehicle_id: str, profile_id: str, code: ValidationCode) -> None:
    """An executable document must match the request ID and profile."""
    with pytest.raises(PlanValidationError) as raised:
        validate_solo(SOLO_JSON, vehicle_id, profile_id)
    assert raised.value.code == code


@pytest.mark.parametrize(
    ('original', 'changed', 'code'),
    [
        (
            '"type": "FeatureCollection",',
            '"type": "FeatureCollection", "type": "FeatureCollection",',
            ValidationCode.INVALID_DOCUMENT,
        ),
        ('"schema_version": 1', '"schema_version": true', ValidationCode.INVALID_DOCUMENT),
        ('8.546, 47.39801', '181, 47.39801', ValidationCode.INVALID_DOCUMENT),
        ('8.546, 47.39801', '8.546, 91', ValidationCode.INVALID_DOCUMENT),
        ('8.546, 47.39801', '8.546, 47.39801, 3', ValidationCode.INVALID_DOCUMENT),
        ('8.546, 47.39801', '8.546, 47.39801, 3, 4', ValidationCode.INVALID_DOCUMENT),
        ('8.546, 47.39801', '47.39801, 8.546', ValidationCode.OUTSIDE_VOLUME),
        ('"timeout_sec": 20', '"timeout_sec": 1', ValidationCode.INFEASIBLE_TIMING),
        ('"timeout_sec": 20', '"timeout_sec": 46', ValidationCode.INFEASIBLE_TIMING),
        (
            '"mission_timeout_sec": 150',
            '"mission_timeout_sec": 20',
            ValidationCode.INFEASIBLE_TIMING,
        ),
        (
            '"mission_timeout_sec": 150',
            '"mission_timeout_sec": 181',
            ValidationCode.INFEASIBLE_TIMING,
        ),
        (
            '"mission_timeout_sec": 150',
            '"mission_timeout_sec": 1e500',
            ValidationCode.INVALID_DOCUMENT,
        ),
        ('"duration_sec": 5', '"duration_sec": NaN', ValidationCode.INVALID_DOCUMENT),
        ('"duration_sec": 5', '"duration_sec": true', ValidationCode.INVALID_DOCUMENT),
        ('"duration_sec": 5', '"duration_sec": 9', ValidationCode.INFEASIBLE_TIMING),
        ('"sequence": 5', '"sequence": 6', ValidationCode.INVALID_ROUTE),
        ('"action": "land"', '"action": "goto"', ValidationCode.INVALID_ROUTE),
        ('"altitude_amsl_m": 0', '"altitude_amsl_m": 3', ValidationCode.OUTSIDE_VOLUME),
        ('"id": "solo_hold"', '"id": "solo_north"', ValidationCode.INVALID_DOCUMENT),
    ],
)
def test_malformed_or_unflyable_documents(
    original: str, changed: str, code: ValidationCode
) -> None:
    """Reject malformed or unsafe intent anywhere in the executable collection."""
    mutated: str = SOLO_JSON.replace(original, changed)
    assert mutated != SOLO_JSON
    with pytest.raises(PlanValidationError) as raised:
        validate_solo(mutated)
    assert raised.value.code == code


def test_document_bounds_apply_before_route_expansion() -> None:
    """Bound UTF-8 bytes and JSON nesting independently of the route shape."""
    with pytest.raises(PlanValidationError, match='65536 bytes'):
        parse_geojson(SOLO_JSON + ' ' * 65_536)
    with pytest.raises(PlanValidationError, match='65536 bytes'):
        parse_geojson('é' * 32_769)
    with pytest.raises(PlanValidationError, match='16 nested'):
        parse_geojson('{"layer":' + '[' * 16 + 'null' + ']' * 16 + '}')


def test_guarded_land_requires_approach_target_near_pad() -> None:
    """Reject a land stage whose previous target is outside the approved approach."""
    mission: dict[str, JsonValue] = json.loads(SOLO_JSON)
    mission['features'][-2]['geometry']['coordinates'] = [8.546, 47.39801]
    with pytest.raises(PlanValidationError, match='requires a settled approach'):
        validate_solo(json.dumps(mission))


def legacy_assignment(frame_id: str, points: list[JsonValue]) -> dict[str, JsonValue]:
    """Construct a minimal two-dimensional legacy waypoint assignment."""
    return {
        'vehicle_ids': ['uav_1'],
        'frame_id': frame_id,
        'takeoff_altitude_m': 3.0,
        'waypoint_acceptance_radius_m': 0.5,
        'path': {'type': 'waypoints', 'points': points},
    }


@pytest.mark.parametrize(
    'frame_id', ['local_enu', 'relative_enu', 'shared_enu', 'relative_body', 'wgs84']
)
def test_legacy_frames_freeze_the_same_destination(frame_id: str) -> None:
    """A three-meter north leg remains fixed across the supported import frames."""
    endpoint: GeographicOrigin = enu_to_geographic(0.0, 3.0, 3.0, PAD)
    assignment: dict[str, JsonValue] = legacy_assignment(frame_id, [[0.0, 3.0]])
    if frame_id == 'relative_body':
        assignment['path'] = {'type': 'waypoints', 'points': [[3.0, 0.0]]}
    elif frame_id == 'wgs84':
        assignment['altitude_amsl_m'] = 3.0
        assignment['path'] = {
            'type': 'waypoints',
            'points': [[endpoint.latitude_deg, endpoint.longitude_deg]],
        }
    elif frame_id == 'shared_enu':
        assignment['origin'] = {
            'latitude_deg': PAD.latitude_deg,
            'longitude_deg': PAD.longitude_deg,
            'altitude_amsl_m': PAD.altitude_amsl_m,
        }
    if frame_id == 'local_enu':
        assignment.pop('vehicle_ids')
        document: dict[str, JsonValue] = {'version': 1, **assignment}
    else:
        document = {'version': 2, 'missions': [assignment]}
    context: ConversionContext = parse_context(
        json.dumps(
            {
                'vehicle_id': 'uav_1',
                'altitude_datum': PROFILE['altitude_datum'],
                'start_position': {
                    'latitude_deg': PAD.latitude_deg,
                    'longitude_deg': PAD.longitude_deg,
                    'altitude_amsl_m': PAD.altitude_amsl_m,
                },
                'estimator_reference': {
                    'latitude_deg': PAD.latitude_deg,
                    'longitude_deg': PAD.longitude_deg,
                    'altitude_amsl_m': PAD.altitude_amsl_m,
                },
                'sample_time_usec': 1000000,
                'heading': {
                    'frame_id': 'local_enu',
                    'yaw_deg': 90.0,
                    'sample_time_usec': 1000000,
                    'valid': True,
                },
            }
        ),
        PROFILE,
    )
    geojson: str = convert_legacy(json.dumps(document), 'legacy_north', context, PROFILE)
    route: tuple[Step, ...] = validate_solo(geojson)
    assert [step.action for step in route] == [
        Action.TAKEOFF,
        Action.GOTO,
        Action.GOTO,
        Action.LAND,
    ]
    assert geographic_to_enu(route[1].target, PAD) == pytest.approx((0.0, 3.0, 3.0), abs=0.001)
    assert geographic_to_enu(route[2].target, PAD) == pytest.approx((0.0, 0.0, 3.0), abs=0.001)


def test_legacy_conversion_requires_heading_and_rejects_unmapped_behavior() -> None:
    """Body vectors require a heading and unsupported behaviors cannot disappear silently."""
    assignment: dict[str, JsonValue] = legacy_assignment('relative_body', [[3.0, 0.0]])
    context = ConversionContext('uav_1', PAD, None, None)
    with pytest.raises(ValueError, match='valid timestamped start heading'):
        convert_legacy(
            json.dumps({'version': 2, 'missions': [assignment]}), 'trial', context, PROFILE
        )
    assignment['look_at_point_of_interest'] = True
    with pytest.raises(ValueError, match='unmapped legacy behavior requires review: ROI'):
        convert_legacy(
            json.dumps({'version': 2, 'missions': [assignment]}), 'trial', context, PROFILE
        )
    assignment.pop('look_at_point_of_interest')
    assignment['path'] = {'type': 'circle', 'center': [0, 0], 'radius_m': 1}
    with pytest.raises(ValueError, match='unmapped legacy behavior requires review: orbit'):
        convert_legacy(
            json.dumps({'version': 2, 'missions': [assignment]}), 'trial', context, PROFILE
        )


def test_legacy_conversion_rejects_a_second_assignment() -> None:
    """A single installed operating volume cannot validate a fleet import."""
    assignment: dict[str, JsonValue] = legacy_assignment('relative_enu', [[3.0, 0.0]])
    assignment['vehicle_ids'] = ['uav_1', 'uav_2']
    context = ConversionContext('uav_1', PAD, None, None)
    with pytest.raises(ValueError, match='conversion requires one assignment'):
        convert_legacy(
            json.dumps({'version': 2, 'missions': [assignment]}), 'trial', context, PROFILE
        )
