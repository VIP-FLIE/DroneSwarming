"""Verify the generated ROS planner request and response fields."""

import hashlib
import json
from collections.abc import Iterator
from pathlib import Path

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from swarm_geometry.geography import GeographicOrigin
from swarm_geometry.site_profile import load_solo_site
from swarm_interfaces.msg import GeographicPosition, VehicleState
from swarm_interfaces.srv import PlanFlight

from mission_planner.geojson_plan import site_pad
from mission_planner.node import MissionPlanner

FIXTURES: Path = Path(__file__).resolve().parents[3] / 'tests' / 'fixtures' / 'gps_mission'


@pytest.fixture
def planner() -> Iterator[MissionPlanner]:
    """Provide a namespaced planner without any vehicle command clients."""
    rclpy.init()
    node = MissionPlanner(namespace='/planner_test')
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def ready_start() -> VehicleState:
    """Supply an estimator origin and settled start at the fixture pad."""
    pad: GeographicOrigin = site_pad(load_solo_site())
    state = VehicleState(
        vehicle_id='uav_1',
        position_valid=True,
        velocity_valid=True,
        global_position_valid=True,
        global_reference_valid=True,
        global_position=GeographicPosition(
            latitude_deg=pad.latitude_deg,
            longitude_deg=pad.longitude_deg,
            altitude_amsl_m=pad.altitude_amsl_m,
        ),
        reference_latitude_deg=pad.latitude_deg,
        reference_longitude_deg=pad.longitude_deg,
        reference_altitude_amsl_m=pad.altitude_amsl_m,
        source_epoch=1,
        source_sample_time_usec=1_000_000,
        local_frame_revision=1,
        landed=True,
    )
    state.header.frame_id = 'local_enu'
    return state


def call_plan(planner: MissionPlanner, request: PlanFlight.Request) -> PlanFlight.Response:
    """Call the fully qualified planning service through ROS discovery and serialization."""
    peer = rclpy.create_node('planner_probe', namespace='/planner_test')
    client = peer.create_client(PlanFlight, 'mission_planner/plan_flight')
    executor = SingleThreadedExecutor()
    try:
        executor.add_node(planner)
        executor.add_node(peer)
        assert client.wait_for_service(timeout_sec=5.0)
        future = client.call_async(request)
        executor.spin_until_future_complete(future, timeout_sec=5.0)
        result: PlanFlight.Response | None = future.result()
        assert result is not None
        return result
    finally:
        executor.remove_node(planner)
        executor.shutdown()
        peer.destroy_node()


def test_service_compiles_exact_wire_steps(planner: MissionPlanner) -> None:
    """The normal planning endpoint echoes metadata and typed steps from the shared fixture."""
    solo_json: str = (FIXTURES / 'solo.geojson').read_text(encoding='utf-8')
    request = PlanFlight.Request(
        plan_json=solo_json, vehicle_id='uav_1', starting_state=ready_start()
    )
    result: PlanFlight.Response = call_plan(planner, request)
    expected: dict = json.loads((FIXTURES / 'expected.json').read_text(encoding='utf-8'))
    assert result.success
    assert result.validation_code == result.OK
    assert result.plan_sha256 == hashlib.sha256(solo_json.encode('utf-8')).hexdigest()
    assert result.mission_id == expected['mission_id']
    assert result.site_profile == expected['site_profile']
    assert result.vehicle_id == expected['vehicle_id']
    assert result.mission_timeout_sec == expected['mission_timeout_sec']
    for step, fields in zip(result.steps, expected['steps'], strict=True):
        assert step.feature_id == fields['feature_id']
        assert step.sequence == fields['sequence']
        assert step.action == fields['action']
        assert step.timeout_sec == fields['timeout_sec']
        assert step.hold_duration_sec == fields['hold_duration_sec']
        assert step.target.latitude_deg == fields['target']['latitude_deg']
        assert step.target.longitude_deg == fields['target']['longitude_deg']
        assert step.target.altitude_amsl_m == fields['target']['altitude_amsl_m']


def test_service_rejects_dual_before_telemetry(planner: MissionPlanner) -> None:
    """Dual validation has a stable result even during passive startup."""
    request = PlanFlight.Request(
        plan_json=(FIXTURES / 'dual.geojson').read_text(encoding='utf-8'),
        vehicle_id='uav_1',
    )
    result: PlanFlight.Response = call_plan(planner, request)
    assert not result.success
    assert not result.steps
    assert result.validation_code == result.MULTI_VEHICLE_UNSUPPORTED


@pytest.mark.parametrize(
    ('field_name', 'rejected_value'),
    [
        ('global_position_valid', False),
        ('source_sample_time_usec', 0),
        ('reference_altitude_amsl_m', 1.0),
        ('vehicle_id', 'other_vehicle'),
        ('offboard', True),
    ],
)
def test_service_rejects_incoherent_telemetry(
    planner: MissionPlanner, field_name: str, rejected_value: bool | int | float | str
) -> None:
    """The start snapshot must be valid, recent at the source, and internally coherent."""
    state: VehicleState = ready_start()
    setattr(state, field_name, rejected_value)
    request = PlanFlight.Request(
        plan_json=(FIXTURES / 'solo.geojson').read_text(encoding='utf-8'),
        vehicle_id='uav_1',
        starting_state=state,
    )
    result: PlanFlight.Response = planner.plan_flight(request, PlanFlight.Response())
    assert not result.success
    assert not result.steps
    assert result.validation_code == result.START_UNAVAILABLE
