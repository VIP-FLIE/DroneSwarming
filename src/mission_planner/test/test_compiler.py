"""Check legacy path parsing and assignment validation used by offline conversion."""

import json
import math

import pytest
from swarm_geometry.geography import (
    EARTH_RADIUS_M,
    GeographicOrigin,
    enu_to_geographic,
    geographic_to_enu,
)

from mission_planner.compiler import select_intent
from mission_planner.flight_plan import JsonValue, decode_document


def assignment(vehicle_ids: list[str] | None = None) -> dict[str, JsonValue]:
    """Create a two-point route relative to the executing vehicle's captured start."""
    return {
        'vehicle_ids': vehicle_ids or ['uav_1'],
        'frame_id': 'relative_enu',
        'takeoff_altitude_m': 3.0,
        'waypoint_acceptance_radius_m': 0.5,
        'path': {'type': 'waypoints', 'points': [[3.0, 0.0], [3.0, 3.0]]},
    }


def document(*missions: dict[str, JsonValue]) -> str:
    """Encode a fleet document with explicit per-vehicle assignments."""
    return json.dumps({'version': 2, 'missions': missions or [assignment()]})


def test_selects_only_the_explicit_assignment() -> None:
    other = assignment(['uav_2'])
    other['path'] = {'type': 'waypoints', 'points': [[-4.0, 0.0]]}
    encoded = decode_document(document(assignment(), other))
    assert select_intent(encoded, 'uav_1').waypoints[0].east_m == 3.0
    assert select_intent(encoded, 'uav_2').waypoints[0].east_m == -4.0
    with pytest.raises(ValueError, match='no mission assignment'):
        select_intent(encoded, 'uav_3')


@pytest.mark.parametrize('vehicle_ids', [['*'], ['uav_1', 'uav_1']])
def test_invalid_or_duplicate_identifiers_are_rejected(vehicle_ids: list[str]) -> None:
    with pytest.raises(ValueError):
        select_intent(decode_document(document(assignment(vehicle_ids))), 'uav_1')


def test_duplicate_assignments_are_rejected_across_entries() -> None:
    with pytest.raises(ValueError, match='duplicate assignment'):
        select_intent(decode_document(document(assignment(), assignment())), 'uav_1')


def test_unselected_assignment_cannot_hide_invalid_fields() -> None:
    other = assignment(['uav_2'])
    other['unknown'] = True
    with pytest.raises(ValueError, match='expected fields'):
        select_intent(decode_document(document(assignment(), other)), 'uav_1')


@pytest.mark.parametrize('latitude_deg,longitude_deg', [(0.0, 0.0), (60.0, 10.0), (0.0, 179.999)])
def test_geographic_round_trip_and_axis_convention(
    latitude_deg: float, longitude_deg: float
) -> None:
    reference = GeographicOrigin(latitude_deg, longitude_deg, 500.0)
    destination = enu_to_geographic(20.0, 30.0, 5.0, reference)
    assert geographic_to_enu(destination, reference) == pytest.approx((20.0, 30.0, 5.0), abs=1e-8)
    east = enu_to_geographic(100.0, 0.0, 0.0, GeographicOrigin(0, 0, 0))
    assert east.longitude_deg == pytest.approx(math.degrees(100.0 / EARTH_RADIUS_M))


def test_gps_lawnmower_shares_one_geographic_anchor() -> None:
    reference = GeographicOrigin(47.0, 8.0, 500.0)
    corners = [
        enu_to_geographic(east, north, 0, reference)
        for east, north in ((0, 0), (10, 0), (10, 6), (0, 6))
    ]
    mission = assignment(['uav_1', 'uav_2'])
    mission['frame_id'] = 'wgs84'
    mission['altitude_amsl_m'] = 503.0
    mission['path'] = {
        'type': 'lawnmower',
        'area': {
            'type': 'polygon',
            'vertices': [[corner.latitude_deg, corner.longitude_deg] for corner in corners],
        },
        'stripe_gap_m': 2.0,
        'stripe_heading_deg': 0.0,
    }
    encoded = decode_document(document(mission))
    first = select_intent(encoded, 'uav_1')
    assert first == select_intent(encoded, 'uav_2')
    assert first.origin == GeographicOrigin(reference.latitude_deg, reference.longitude_deg, 503.0)
    assert len(first.waypoints) >= 6


@pytest.mark.parametrize(
    'encoded',
    [
        '{"version":2,"version":2}',
        '{"version":NaN}',
        '[]',
        json.dumps({'version': True}),
        '{"version":2,"missions":[]}',
        '[' * 1100 + '0' + ']' * 1100,
        ' ' * 65537,
    ],
)
def test_invalid_documents_are_rejected(encoded: str) -> None:
    with pytest.raises(ValueError):
        select_intent(decode_document(encoded), 'uav_1')


@pytest.mark.parametrize(
    'change',
    [
        {'takeoff_altitude_m': True},
        {'takeoff_altitude_m': math.inf},
        {'takeoff_altitude_m': -1},
        {'frame_id': 'ned'},
        {'waypoint_acceptance_radius_m': 0},
        {'origin': {'latitude_deg': 91, 'longitude_deg': 0, 'altitude_amsl_m': 0}},
    ],
)
def test_invalid_assignment_values_are_rejected(change: dict[str, JsonValue]) -> None:
    with pytest.raises(ValueError):
        select_intent(decode_document(document(assignment() | change)), 'uav_1')


def test_entire_path_must_fit_the_legacy_planning_bound() -> None:
    mission = assignment()
    mission['path'] = {'type': 'waypoints', 'points': [[1, 0], [1_001, 0]]}
    with pytest.raises(ValueError, match='planning envelope'):
        select_intent(decode_document(document(mission)), 'uav_1')
