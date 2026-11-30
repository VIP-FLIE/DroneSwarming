# Copyright 2026 DroneSwarming maintainers.
"""Verify every flight case creates command clients only for mission execution."""

from pathlib import Path
from unittest.mock import Mock

import pytest
import rclpy
from flight_test.runner import FlightTestRunner

from flight_test import runner as runner_module


@pytest.mark.parametrize('case_id', [f'FT-{index:02d}' for index in range(8)])
@pytest.mark.parametrize('namespace', ['/', '/site/uav_1'])
def test_case_command_clients_target_mission_execution(
    case_id: str, namespace: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Retain all operation types while excluding internal execution endpoints."""
    action_client = Mock()
    monkeypatch.setattr(runner_module, 'ActionClient', action_client)
    rclpy.init()
    runner = FlightTestRunner(case_id, tmp_path, namespace)
    try:
        prefix: str = namespace.rstrip('/')
        endpoints: set[str] = {
            runner.resolve_topic_name(call.args[2]) for call in action_client.call_args_list
        }
        assert endpoints == {
            f'{prefix}/execute_waypoint_mission',
            f'{prefix}/mission_execution/takeoff',
            f'{prefix}/mission_execution/navigate_to',
            f'{prefix}/mission_execution/follow_trajectory',
            f'{prefix}/mission_execution/orbit_point',
            f'{prefix}/mission_execution/land',
        }
        assert runner.state_subscription.topic_name == f'{prefix}/vehicle_state'
        assert len(action_client.call_args_list) == len(endpoints)
    finally:
        runner.telemetry_file.close()
        runner.command_file.close()
        runner.feedback_file.close()
        runner.destroy_node()
        rclpy.shutdown()
