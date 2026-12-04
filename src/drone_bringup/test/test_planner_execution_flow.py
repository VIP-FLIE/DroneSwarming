# Copyright 2026 DroneSwarming maintainers.
"""Exercise the installed planner and executor against typed solo child actions."""

from __future__ import annotations

import signal
import subprocess
import tempfile
import threading
import time
import unittest
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from rclpy.action import ActionClient, ActionServer
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future
from swarm_interfaces.action import ExecuteFlightPlan, HoldGeographic, Land, NavigateTo, Takeoff
from swarm_interfaces.msg import GeographicPosition, VehicleState
from swarm_interfaces.srv import PlanFlight

FIXTURES = Path(__file__).resolve().parents[3] / 'tests' / 'fixtures' / 'gps_mission'
NAMESPACE = '/planner_flow'
PAD_LATITUDE_DEG = 47.39795
PAD_LONGITUDE_DEG = 8.546
SAMPLE_PERIOD_SEC = 0.02
CHILD_SAMPLE_SEC = 0.08
CLIENT_TIMEOUT_SEC = 12.0


class VehicleBackend(Node):
    """Provide a coherent stationary snapshot and measured typed child completions."""

    def __init__(self) -> None:
        super().__init__('vehicle_backend', namespace=NAMESPACE)
        self.state = VehicleState(
            vehicle_id='uav_1',
            source_epoch=1,
            local_frame_revision=1,
            position_valid=True,
            velocity_valid=True,
            landed=True,
            global_reference_valid=True,
            global_position_valid=True,
            reference_latitude_deg=PAD_LATITUDE_DEG,
            reference_longitude_deg=PAD_LONGITUDE_DEG,
            global_position=GeographicPosition(
                latitude_deg=PAD_LATITUDE_DEG,
                longitude_deg=PAD_LONGITUDE_DEG,
            ),
        )
        self.state.header.frame_id = 'local_enu'
        self.operations: list[tuple[str, GeographicPosition]] = []
        self.lock = threading.Lock()
        self.publisher = self.create_publisher(VehicleState, 'vehicle_state', 10)
        self.timer = self.create_timer(SAMPLE_PERIOD_SEC, self.publish_state)
        group = ReentrantCallbackGroup()
        self.servers: list[ActionServer] = [
            ActionServer(self, Takeoff, 'vehicle_control/takeoff', self.takeoff, callback_group=group),
            ActionServer(
                self, NavigateTo, 'vehicle_control/navigate_to', self.navigate, callback_group=group
            ),
            ActionServer(
                self, HoldGeographic, 'vehicle_control/hold_geographic', self.hold,
                callback_group=group,
            ),
            ActionServer(self, Land, 'vehicle_control/land', self.land, callback_group=group),
        ]

    def publish_state(self) -> None:
        """Publish an advancing observation with no estimator frame changes."""
        with self.lock:
            self.state.header.stamp = self.get_clock().now().to_msg()
            self.state.source_sample_time_usec = time.monotonic_ns() // 1000
            self.publisher.publish(self.state)

    def observe_target(self, stage: str, target: GeographicPosition) -> VehicleState:
        """Apply a geographic child target to the fake vehicle's settled observation."""
        with self.lock:
            self.operations.append((stage, target))
            self.state.global_position = target
            self.state.position.y = (target.latitude_deg - PAD_LATITUDE_DEG) * 111_194.93
            self.state.position.z = target.altitude_amsl_m
            self.state.armed = self.state.offboard = stage != 'land'
            self.state.landed = stage == 'land'
        time.sleep(CHILD_SAMPLE_SEC)
        with self.lock:
            return VehicleState(**{
                key: getattr(self.state, key) for key in self.state.get_fields_and_field_types()
            })

    def takeoff(self, handle: ServerGoalHandle) -> Takeoff.Result:
        """Confirm a climb to the fixed geographic altitude."""
        if not handle.request.use_geographic_target:
            handle.abort()
            return Takeoff.Result(message='Expected a geographic takeoff')
        position = self.observe_target('takeoff', handle.request.geographic_target)
        handle.succeed()
        return Takeoff.Result(success=True, geographic_completion_valid=True, final_state=position)

    def navigate(self, handle: ServerGoalHandle) -> NavigateTo.Result:
        """Confirm arrival at a fixed geographic waypoint."""
        if not handle.request.use_geographic_target:
            handle.abort()
            return NavigateTo.Result(message='Expected geographic navigation')
        position = self.observe_target('goto', handle.request.geographic_target)
        handle.succeed()
        return NavigateTo.Result(success=True, geographic_completion_valid=True, final_state=position)

    def hold(self, handle: ServerGoalHandle) -> HoldGeographic.Result:
        """Confirm that the hold target stays settled for its requested duration."""
        time.sleep(handle.request.duration_sec)
        position = self.observe_target('hold', handle.request.geographic_target)
        handle.succeed()
        return HoldGeographic.Result(
            success=True, geographic_completion_valid=True, final_state=position
        )

    def land(self, handle: ServerGoalHandle) -> Land.Result:
        """Confirm a guarded geographic touchdown and disarm observation."""
        if not handle.request.use_geographic_target:
            handle.abort()
            return Land.Result(message='Expected geographic landing')
        position = self.observe_target('land', handle.request.geographic_target)
        handle.succeed()
        return Land.Result(
            success=True, landed=True, geographic_completion_valid=True, final_state=position
        )


def stop_node(process: subprocess.Popen[bytes]) -> None:
    """Reap a node while keeping failure to shut down visible to the test."""
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=3.0)
            raise
    if process.returncode:
        raise RuntimeError(f'Application process {process.pid} exited with {process.returncode}')


class PlannerExecutionFlow(unittest.TestCase):
    """Verify that only one configured vehicle can dispatch a fully validated plan."""

    def setUp(self) -> None:
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.backend = VehicleBackend()
        self.addCleanup(self.backend.destroy_node)
        self.peer = Node('planner_flow_client', namespace=NAMESPACE)
        self.addCleanup(self.peer.destroy_node)
        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(self.backend)
        self.executor.add_node(self.peer)
        self.thread = threading.Thread(target=self.executor.spin)
        self.thread.start()
        self.addCleanup(self.stop_executor)
        self.logs = tempfile.TemporaryFile(mode='w+')
        self.addCleanup(self.logs.close)
        self.addCleanup(self.print_logs)
        for package in ('mission_execution', 'mission_planner'):
            executable = Path(get_package_prefix(package)) / 'lib' / package / f'{package}_node'
            process = subprocess.Popen(
                [str(executable), '--ros-args', '-r', f'__ns:={NAMESPACE}', '-p', 'vehicle_id:=uav_1'],
                stdout=self.logs,
                stderr=subprocess.STDOUT,
            )
            self.addCleanup(stop_node, process)
        self.client = ActionClient(self.peer, ExecuteFlightPlan, 'mission_execution/execute_flight_plan')
        self.addCleanup(self.client.destroy)
        self.assertTrue(self.client.wait_for_server(timeout_sec=5.0))

    def stop_executor(self) -> None:
        """Stop processing ROS callbacks before disposing their nodes."""
        self.assertTrue(self.executor.shutdown(timeout_sec=5.0))
        self.thread.join(timeout=5.0)
        self.assertFalse(self.thread.is_alive())

    def print_logs(self) -> None:
        """Retain the installed nodes' logs in colcon test output."""
        self.logs.seek(0)
        print(self.logs.read())

    def wait_future(self, future: Future) -> None:
        """Bound the ROS response wait using the monotonic clock."""
        deadline = time.monotonic() + CLIENT_TIMEOUT_SEC
        while not future.done() and time.monotonic() < deadline:
            time.sleep(SAMPLE_PERIOD_SEC)
        self.assertTrue(future.done(), 'ROS operation timed out')

    def submit(self, document: str) -> ExecuteFlightPlan.Impl.GetResultService.Response:
        """Submit unchanged file content to the namespaced executor."""
        future = self.client.send_goal_async(ExecuteFlightPlan.Goal(plan_json=document))
        self.wait_future(future)
        handle = future.result()
        self.assertTrue(handle.accepted)
        final = handle.get_result_async()
        self.wait_future(final)
        return final.result()

    def test_solo_steps_execute_in_order(self) -> None:
        """Require the valid document to execute five typed children before landing."""
        response = self.submit((FIXTURES / 'solo.geojson').read_text(encoding='utf-8'))
        self.assertEqual(response.status, GoalStatus.STATUS_SUCCEEDED, response.result.message)
        self.assertTrue(response.result.success)
        self.assertEqual(response.result.completed_steps, 5)
        self.assertEqual(response.result.vehicle_id, 'uav_1')
        self.assertEqual(
            [operation for operation, _ in self.backend.operations],
            ['takeoff', 'goto', 'hold', 'goto', 'land'],
        )
        self.assertEqual(self.backend.operations[1][1], self.backend.operations[2][1])
        self.assertEqual(self.backend.operations[-1][1].altitude_amsl_m, 0.0)

    def test_dual_and_malformed_never_dispatch(self) -> None:
        """Verify schema and admission failure before any child operation."""
        dual = (FIXTURES / 'dual.geojson').read_text(encoding='utf-8')
        for document, code in (
            (dual, PlanFlight.Response.MULTI_VEHICLE_UNSUPPORTED),
            ('{"type":1,"type":2}', PlanFlight.Response.INVALID_DOCUMENT),
        ):
            with self.subTest(code=code):
                response = self.submit(document)
                self.assertEqual(response.status, GoalStatus.STATUS_ABORTED)
                self.assertEqual(response.result.validation_code, code)
                self.assertEqual(response.result.completed_steps, 0)
                self.assertEqual(self.backend.operations, [])


if __name__ == '__main__':
    unittest.main()
