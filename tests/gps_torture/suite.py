"""Replay geographic mission invariants against the real application and a DDS peer."""

from __future__ import annotations

import json
import os
import random
import signal
import subprocess
import unittest
from collections.abc import Callable
from pathlib import Path
from typing import cast

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from px4_msgs.msg import VehicleCommand
from rclpy.action.client import ClientGoalHandle
from swarm_interfaces.action import ExecuteFlightPlan
from swarm_interfaces.msg import VehicleState
from swarm_interfaces.srv import PlanFlight

from .peer import LinkFault, Peer

FIXTURES = Path(__file__).resolve().parents[1] / 'fixtures' / 'gps_mission'
FIRST_GOTO = 'solo_north'
OBSERVATION_SEC = 1.2
RESULT_TIMEOUT_SEC = 65.0
OFFSET_OLDER_USEC = -300_000


class GpsCases(unittest.TestCase):
    """Drive each case through installed nodes on a fresh namespace."""

    def setUp(self) -> None:
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.directory = Path(os.environ['ROS_LOG_DIR']).parent
        self.seed = int(os.environ['DRONE_TEST_SEED'])
        self.peer = Peer(self.directory, self.seed)
        self.addCleanup(self.peer.close)
        self.solo_text = (FIXTURES / 'solo.geojson').read_text(encoding='utf-8')

    def confirm_grounded_fixture(self, *, enabled: bool = True) -> None:
        """Wait for georeferenced grounded input before testing admission."""
        self.peer.ground()
        self.peer.start(enabled=enabled)
        self.wait_state(lambda state: state.global_position_valid and state.landed, 'valid ground')
        self.assert_passive()

    def assert_passive(self) -> None:
        """Require the full observation window to contain no actuation traffic."""
        self.peer.pump(OBSERVATION_SEC)
        counts = {name: self.peer.counts[name] for name in ('setpoint', 'command', 'heartbeat')}
        self.peer.check(
            not any(counts.values()), 'passive traffic', counts, dict.fromkeys(counts, 0)
        )

    def wait_state(self, predicate: Callable[[VehicleState], bool], description: str) -> None:
        """Require a matching state sample from the actual controller node."""
        self.peer.wait(
            lambda: self.peer.latest_state is not None and predicate(self.peer.latest_state),
            description,
            4.0,
        )

    def submit(self, encoded: str) -> ClientGoalHandle:
        """Submit file content through the public mission action."""
        goal = ExecuteFlightPlan.Goal(plan_json=encoded)
        handle = self.peer.send('execute_flight_plan', ExecuteFlightPlan, goal)
        self.assertTrue(handle.accepted)
        return handle

    def mission_result(self, handle: ClientGoalHandle) -> tuple[int, ExecuteFlightPlan.Result]:
        """Retain the terminal mission status and the typed application verdict."""
        result = self.peer.outcome(handle, RESULT_TIMEOUT_SEC)
        payload = cast(ExecuteFlightPlan.Result, result.result)
        self.peer.message('mission_result', payload)
        return result.status, payload

    def confirm_outbound(self, *, follow: bool = True, encoded: str | None = None) -> ClientGoalHandle:
        """Reach the first navigation dispatch before touching the synthetic peer."""
        self.confirm_grounded_fixture()
        self.peer.follow_setpoints = True
        handle = self.submit(self.solo_text if encoded is None else encoded)
        self.peer.wait(
            lambda: any(item.current_step_id == FIRST_GOTO for item in self.peer.mission_feedback),
            'first geographic navigation dispatch',
            32.0,
        )
        self.peer.follow_setpoints = follow
        return handle

    def test_healthy_solo(self) -> None:
        """Observe geographic step order, matched success, and a single authorized landing."""
        self.confirm_grounded_fixture()
        reference = json.loads(self.solo_text)
        expected = [
            feature['id']
            for feature in sorted(reference['features'], key=lambda feature: feature['properties']['sequence'])
        ]
        self.peer.follow_setpoints = True
        status, result = self.mission_result(self.submit(self.solo_text))
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assertTrue(result.success)
        self.assertEqual(result.outcome_code, ExecuteFlightPlan.Result.SUCCEEDED)
        self.assertEqual(result.completed_steps, len(expected))
        self.assertEqual(result.vehicle_id, 'uav_1')
        self.assertEqual(result.mission_id, reference['drone_swarming']['mission_id'])
        self.assertRegex(result.run_id, r'^[0-9a-f]{32}$')
        visits = list(dict.fromkeys(
            item.current_step_id for item in self.peer.mission_feedback if item.current_step_id
        ))
        self.assertEqual(visits, expected)
        self.assertTrue(all(item.run_id == result.run_id for item in self.peer.mission_feedback if item.run_id))
        land_commands = [
            command for command in self.peer.commands
            if command.command == VehicleCommand.VEHICLE_CMD_NAV_LAND
        ]
        self.assertEqual(len(land_commands), 1)
        self.assertTrue(all(command.target_system == 1 for command in self.peer.commands))
        self.wait_state(lambda state: state.landed and not state.armed and not state.offboard, 'landed and disarmed')
        self.assertEqual(self.peer.counts['nonfinite_setpoint'], 0)

    def test_normal_file_cli(self) -> None:
        """Run the installed file submitter and observe ordered steps and landing independently."""
        self.confirm_grounded_fixture()
        self.peer.follow_setpoints = True
        self.peer.restore_offboard_after_landing = True
        binary = Path(get_package_prefix('mission_planner')) / 'lib/mission_planner/submit_flight_plan'
        command = [str(binary), str(FIXTURES / 'solo.geojson'), '--namespace', self.peer.namespace]
        self.peer.event('file_submission', command=command)
        with (self.directory / 'file-submission.log').open('wb') as log:
            with subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT) as process:
                try:
                    self.peer.wait(lambda: process.poll() is not None, 'file submission', RESULT_TIMEOUT_SEC)
                finally:
                    if process.poll() is None:
                        process.kill()
                self.assertEqual(process.returncode, 0)
        expected = json.loads((FIXTURES / 'expected.json').read_text(encoding='utf-8'))['steps']
        observed = list(dict.fromkeys(
            item.current_step_id for item in self.peer.mission_feedback if item.current_step_id
        ))
        self.assertEqual(observed, [step['feature_id'] for step in expected])
        self.wait_state(lambda state: state.landed and not state.armed and not state.offboard, 'landed')
        self.assertEqual(sum(
            command.command == VehicleCommand.VEHICLE_CMD_NAV_LAND
            for command in self.peer.commands
        ), 1)
        hold_after_landing = self.peer.commands[-1]
        self.assertEqual(hold_after_landing.command, VehicleCommand.VEHICLE_CMD_DO_SET_MODE)
        self.assertEqual(
            (hold_after_landing.param1, hold_after_landing.param2, hold_after_landing.param3),
            (1.0, 4.0, 3.0),
        )

    def test_passive_disabled(self) -> None:
        """Observe valid grounded telemetry while disabled startup emits no actuation."""
        self.confirm_grounded_fixture(enabled=False)

    def test_passive_airborne_restart(self) -> None:
        """Observe a control-plane restart beside unrelated Offboard authority."""
        self.peer.start()
        self.wait_state(lambda state: state.offboard and state.armed, 'external Offboard')
        self.assert_passive()

    def test_dual_rejected(self) -> None:
        """Reject the future multi-assignment schema through the normal action."""
        self.confirm_grounded_fixture()
        encoded = (FIXTURES / 'dual.geojson').read_text(encoding='utf-8')
        status, result = self.mission_result(self.submit(encoded))
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.success)
        self.assertEqual(result.validation_code, PlanFlight.Response.MULTI_VEHICLE_UNSUPPORTED)
        self.assertEqual(result.completed_steps, 0)
        self.assert_passive()

    def test_wrong_vehicle_rejected(self) -> None:
        """Reject an otherwise matching route assigned to another vehicle."""
        self.confirm_grounded_fixture()
        status, result = self.mission_result(self.submit(self.solo_text.replace('"uav_1"', '"uav_2"')))
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.success)
        self.assertEqual(result.validation_code, PlanFlight.Response.WRONG_VEHICLE)
        self.assertEqual(result.completed_steps, 0)
        self.assert_passive()

    def test_strict_parser(self) -> None:
        """Check parser failures on the real service and confirm a post-fault positive control."""
        self.confirm_grounded_fixture()
        client = self.peer.create_client(PlanFlight, 'mission_planner/plan_flight')
        self.peer.wait(client.service_is_ready, 'planner service', 4.0)
        randomizer = random.Random(self.seed)
        invalid = [
            '{',
            '[' * 1_500,
            'x' * 65_537,
            '{"type":NaN}',
            '{"type":"FeatureCollection","type":"FeatureCollection"}',
            self.solo_text.replace('"schema_version": 1', '"schema_version": true'),
        ]
        fuzz_count = int(os.environ['DRONE_TEST_FUZZ_COUNT'])
        for _ in range(fuzz_count):
            document = json.loads(self.solo_text)
            feature = randomizer.choice(document['features'])
            feature['geometry']['coordinates'][randomizer.randrange(2)] = randomizer.uniform(181, 5_000)
            invalid.append(json.dumps(document))
        for index, encoded in enumerate([*invalid, self.solo_text]):
            with self.subTest(index=index):
                request = PlanFlight.Request(
                    plan_json=encoded, vehicle_id='uav_1', starting_state=self.peer.latest_state
                )
                response = self.peer.resolve(client.call_async(request), 'parser result')
                self.assertEqual(response.success, index == len(invalid), response.message)
                self.assertEqual(bool(response.steps), index == len(invalid))
        self.assert_passive()

    def test_stale_position(self) -> None:
        """Stop reported progress and setpoint output after active telemetry drops."""
        handle = self.confirm_outbound(follow=False)
        self.peer.fault('position', LinkFault(paused=True))
        self.peer.fault('geography', LinkFault(paused=True))
        _, result = self.mission_result(handle)
        self.assertFalse(result.success)
        self.assertLessEqual(result.completed_steps, 1)
        self.wait_state(lambda state: not state.global_position_valid, 'stale geography invalid')
        self.peer.pump(OBSERVATION_SEC)
        count = self.peer.counts['heartbeat']
        self.peer.pump(OBSERVATION_SEC)
        self.assertEqual(self.peer.counts['heartbeat'], count)

    def test_frozen_position(self) -> None:
        """Expire fresh-looking deliveries with an unchanged source sample time."""
        self.confirm_grounded_fixture()
        self.peer.fault('position', LinkFault(freeze_timestamp=True))
        self.peer.fault('geography', LinkFault(freeze_timestamp=True))
        self.wait_state(lambda state: not state.global_position_valid, 'frozen geography invalid')
        self.assert_passive()

    def test_reordered_position(self) -> None:
        """Ignore a poisoned replay carrying an older source time."""
        self.confirm_grounded_fixture()
        self.peer.fault('position', LinkFault(timestamp_offset_us=OFFSET_OLDER_USEC))
        self.peer.fault('geography', LinkFault(timestamp_offset_us=OFFSET_OLDER_USEC))
        self.peer.position.y = 400.0
        self.peer.pump(0.10)
        state = self.peer.latest_state
        self.assertIsNotNone(state)
        assert state is not None
        self.assertTrue(state.position_valid)
        self.assertAlmostEqual(state.position.x, 0.0)
        self.assert_passive()

    def test_nonarrival(self) -> None:
        """Withhold movement after the outbound dispatch and require no visit credit."""
        handle = self.confirm_outbound(follow=False)
        _, result = self.mission_result(handle)
        self.assertFalse(result.success)
        self.assertEqual(result.failed_step_id, FIRST_GOTO)
        self.assertEqual(result.completed_steps, 1)
        self.assertFalse(any(
            item.current_step_id == 'solo_hold' for item in self.peer.mission_feedback
        ))

    def test_cancel_navigation(self) -> None:
        """Cancel during an active geographic child and forbid later normal dispatch."""
        handle = self.confirm_outbound(follow=False)
        response = self.peer.resolve(handle.cancel_goal_async(), 'cancel acknowledgement')
        self.assertTrue(response.goals_canceling)
        status, result = self.mission_result(handle)
        self.assertEqual(status, GoalStatus.STATUS_CANCELED, result.message)
        self.assertFalse(result.success)
        self.assertEqual(result.outcome_code, ExecuteFlightPlan.Result.CANCELED)
        self.assertEqual(result.completed_steps, 1)

    def test_controller_loss(self) -> None:
        """Kill only the synthetic controller process and require a truthful failure."""
        handle = self.confirm_outbound(follow=False)
        self.peer.stop_process('vehicle_control', signal.SIGKILL)
        _, result = self.mission_result(handle)
        self.assertFalse(result.success)
        self.assertEqual(result.recovery_code, ExecuteFlightPlan.Result.RECOVERY_UNCONFIRMED)
        self.assertLessEqual(result.completed_steps, 1)
