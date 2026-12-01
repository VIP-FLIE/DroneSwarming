# Copyright 2026 DroneSwarming maintainers.
"""Verify hold timing and flight termination with synthetic telemetry."""

from collections.abc import Callable
from unittest.mock import Mock

import pytest
from geometry_msgs.msg import Point
from swarm_interfaces.action import Land, Takeoff
from swarm_interfaces.msg import VehicleState

import first_hover
from first_hover import HoverFlight


@pytest.fixture
def flight(monkeypatch: pytest.MonkeyPatch) -> HoverFlight:
    """Create a flight with an in-process clock and no ROS graph."""
    flight = HoverFlight.__new__(HoverFlight)
    now_sec = 0.0

    def spin_once(node: HoverFlight, *, timeout_sec: float) -> None:
        """Advance the test clock by the requested wait."""
        nonlocal now_sec
        assert node is flight
        now_sec += timeout_sec

    monkeypatch.setattr(first_hover, 'time', Mock(monotonic=lambda: now_sec))
    monkeypatch.setattr(first_hover.rclpy, 'ok', Mock(return_value=True))
    monkeypatch.setattr(first_hover.rclpy, 'spin_once', spin_once)
    flight._await_ready = Mock(return_value=VehicleState(landed=True, connection_epoch=1))
    flight.takeoff_client = Mock()
    flight.land_client = Mock()
    flight.get_logger = Mock()
    return flight


def observe_hold_then_landing(
    flight: HoverFlight, observe_landing: Callable[[], VehicleState]
) -> Mock:
    """Simulate one second of altitude settling before a stable hover."""
    settling = VehicleState(armed=True, holding=True, connection_epoch=1, position=Point(z=1.1))
    hovering = VehicleState(armed=True, holding=True, connection_epoch=1, position=Point(z=1.5))
    execute = Mock()
    flight._execute = execute

    def observe_state() -> VehicleState:
        """Report height and landing state for the current test phase."""
        if execute.call_count == 2:
            return observe_landing()
        return settling if first_hover.time.monotonic() < 1.0 else hovering

    flight._fresh_state = Mock(side_effect=observe_state)
    return execute


def test_land_follows_five_seconds_of_hold(flight: HoverFlight) -> None:
    """Request the fixed takeoff height and wait five seconds before landing."""
    execute = observe_hold_then_landing(
        flight, lambda: VehicleState(landed=True, connection_epoch=1)
    )
    action_times_sec: list[float] = []

    def record_action(client: object, goal: Takeoff.Goal | Land.Goal, name: str) -> None:
        """Record when each action is sent and validate its target."""
        action_times_sec.append(first_hover.time.monotonic())
        if name == 'Takeoff':
            assert client is flight.takeoff_client
            assert isinstance(goal, Takeoff.Goal)
            assert goal.altitude_m == 1.5
        else:
            assert name == 'Land'
            assert client is flight.land_client
            assert isinstance(goal, Land.Goal)

    execute.side_effect = record_action
    flight.run()
    assert len(action_times_sec) == 2
    assert 6.0 <= action_times_sec[1] - action_times_sec[0] <= 6.05


@pytest.mark.parametrize(
    ('state', 'diagnostic'),
    [
        (None, 'Native Hold or its telemetry was lost'),
        (VehicleState(armed=True, connection_epoch=1), 'Native Hold or its telemetry was lost'),
        (
            VehicleState(
                armed=True, holding=True, connection_epoch=1, position=Point(x=1.1, z=1.5)
            ),
            'Hover exceeded its position limits',
        ),
    ],
)
def test_hold_failure_stops_before_land(
    flight: HoverFlight, state: VehicleState | None, diagnostic: str
) -> None:
    """Leave recovery with the pilot after mode, position, or telemetry loss."""
    hovering = VehicleState(armed=True, holding=True, connection_epoch=1, position=Point(z=1.5))
    flight._fresh_state = Mock(side_effect=[hovering, state])
    execute = Mock()
    flight._execute = execute
    with pytest.raises(RuntimeError, match=diagnostic):
        flight.run()
    execute.assert_called_once_with(flight.takeoff_client, Takeoff.Goal(altitude_m=1.5), 'Takeoff')


def test_touchdown_without_disarm_fails(flight: HoverFlight) -> None:
    """Require disarm telemetry even after a successful Land action."""
    observe_hold_then_landing(
        flight, lambda: VehicleState(armed=True, landed=True, connection_epoch=1)
    )
    with pytest.raises(RuntimeError, match='Fresh telemetry did not confirm touchdown and disarm'):
        flight.run()
