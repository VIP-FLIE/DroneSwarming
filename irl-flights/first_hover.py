# Copyright 2026 DroneSwarming maintainers.
"""Run the commissioned multicopter's first native PX4 hover flight."""

from __future__ import annotations

import argparse
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.exceptions import InvalidNamespaceException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.task import Future
from rclpy.validate_namespace import validate_namespace
from swarm_interfaces.action import Land, Takeoff
from swarm_interfaces.msg import VehicleState

TAKEOFF_HEIGHT_M = 1.5
HOLD_DURATION_SEC = 5.0
TAKEOFF_HEIGHT_TOLERANCE_M = 0.5
HOLD_HEIGHT_TOLERANCE_M = 0.25
HORIZONTAL_TOLERANCE_M = 1.0
SETTLE_TIMEOUT_SEC = 5.0
STATE_TIMEOUT_SEC = 1.0
DISCOVERY_TIMEOUT_SEC = 30.0
GOAL_RESPONSE_TIMEOUT_SEC = 10.0
ACTION_RESULT_TIMEOUT_SEC = 110.0
POLL_INTERVAL_SEC = 0.05
FLIGHT_NODES = ('vehicle_control', 'mission_execution')


class HoverFlight(Node):
    """Sequence public Takeoff and Land actions for one aircraft."""

    def __init__(self, namespace: str) -> None:
        """Subscribe to the selected aircraft and resolve its public action clients."""
        super().__init__('first_hover', namespace=namespace)
        self.state: VehicleState | None = None
        self.state_received_sec = 0.0
        self.state_topic = self.resolve_topic_name('vehicle_state')
        self.expected_frame = f'{namespace.rstrip("/")}/local_enu'.lstrip('/')
        self.state_subscription = self.create_subscription(
            VehicleState, self.state_topic, self._receive_state, 1
        )
        self.takeoff_client = ActionClient(self, Takeoff, 'mission_execution/takeoff')
        self.land_client = ActionClient(self, Land, 'mission_execution/land')

    def _receive_state(self, state: VehicleState) -> None:
        """Record the newest observation and its monotonic receipt time."""
        self.state = state
        self.state_received_sec = time.monotonic()

    def _fresh_state(self) -> VehicleState | None:
        """Require valid telemetry from the selected, identity-verified controller."""
        state = self.state
        if (
            state is None
            or time.monotonic() - self.state_received_sec > STATE_TIMEOUT_SEC
            or state.header.frame_id != self.expected_frame
            or state.connection_epoch == 0
            or not state.px4_identity_verified
            or not state.status_valid
            or not state.land_state_valid
            or not state.position_valid
            or not all(
                math.isfinite(axis)
                for axis in (state.position.x, state.position.y, state.position.z)
            )
        ):
            return None
        publishers = self.get_publishers_info_by_topic(self.state_topic)
        if len(publishers) != 1 or (publishers[0].node_name, publishers[0].node_namespace) != (
            'vehicle_control',
            self.get_namespace(),
        ):
            return None
        return state

    def _await_ready(self) -> VehicleState:
        """Require a unique flight stack and a landed, disarmed start before sending a goal."""
        required_nodes = [(name, self.get_namespace()) for name in FLIGHT_NODES]
        deadline = time.monotonic() + DISCOVERY_TIMEOUT_SEC
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=POLL_INTERVAL_SEC)
            state = self._fresh_state()
            if (
                state is not None
                and state.landed
                and not state.armed
                and not state.failsafe
                and not state.offboard
                and state.global_position_valid
                and self.takeoff_client.server_is_ready()
                and self.land_client.server_is_ready()
            ):
                nodes = self.get_node_names_and_namespaces()
                if all(nodes.count(node) == 1 for node in required_nodes):
                    return state
        raise RuntimeError(
            'Unique flight nodes or fresh, verified landed telemetry are unavailable'
        )

    def _await_future(self, future: Future, timeout_sec: float, description: str) -> None:
        """Wait for a goal response or result without retransmitting a command."""
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_sec)
        if not future.done() or future.cancelled():
            raise RuntimeError(f'{description} was not confirmed')

    def _execute(self, client: ActionClient, goal: Takeoff.Goal | Land.Goal, name: str) -> None:
        """Require action acceptance and a successful terminal response."""
        if not client.server_is_ready():
            raise RuntimeError(f'{name} action server is unavailable')
        goal_future = client.send_goal_async(goal)
        self._await_future(goal_future, GOAL_RESPONSE_TIMEOUT_SEC, f'{name} goal response')
        handle = goal_future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError(f'{name} goal was rejected')
        result_future = handle.get_result_async()
        self._await_future(result_future, ACTION_RESULT_TIMEOUT_SEC, f'{name} result')
        response = result_future.result()
        if response is None:
            raise RuntimeError(f'{name} returned no action result')
        if response.status != GoalStatus.STATUS_SUCCEEDED or not response.result.success:
            raise RuntimeError(f'{name} failed ({response.result.message})')
        if isinstance(goal, Land.Goal) and not response.result.landed:
            raise RuntimeError('Land result did not confirm touchdown')

    def _verify_hold(self, start: VehicleState, height_tolerance_m: float) -> float:
        """Check continued native Hold and position relative to the launch point."""
        state = self._fresh_state()
        if (
            state is None
            or state.connection_epoch != start.connection_epoch
            or state.local_frame_revision != start.local_frame_revision
            or not state.armed
            or state.landed
            or not state.holding
            or state.offboard
            or state.failsafe
        ):
            raise RuntimeError('Native Hold or its telemetry was lost')
        height_m = state.position.z - start.position.z
        horizontal_drift_m = math.hypot(
            state.position.x - start.position.x, state.position.y - start.position.y
        )
        if (
            abs(height_m - TAKEOFF_HEIGHT_M) > height_tolerance_m
            or horizontal_drift_m > HORIZONTAL_TOLERANCE_M
        ):
            raise RuntimeError(
                f'Hover exceeded its position limits (height {height_m:.2f} m, '
                f'horizontal drift {horizontal_drift_m:.2f} m)'
            )
        return height_m

    def run(self) -> None:
        """Take off, observe five seconds of native Hold, and confirm landing and disarm."""
        start = self._await_ready()
        self.get_logger().info(f'Requesting {TAKEOFF_HEIGHT_M:.1f} m native Takeoff')
        self._execute(self.takeoff_client, Takeoff.Goal(altitude_m=TAKEOFF_HEIGHT_M), 'Takeoff')
        settle_deadline = time.monotonic() + SETTLE_TIMEOUT_SEC
        while rclpy.ok() and time.monotonic() < settle_deadline:
            height_m = self._verify_hold(start, TAKEOFF_HEIGHT_TOLERANCE_M)
            if abs(height_m - TAKEOFF_HEIGHT_M) <= HOLD_HEIGHT_TOLERANCE_M:
                self.get_logger().info(f'Hover established at {height_m:.2f} m above launch')
                break
            rclpy.spin_once(self, timeout_sec=POLL_INTERVAL_SEC)
        else:
            raise RuntimeError('Native Hold did not reach the hover height tolerance')
        hold_until = time.monotonic() + HOLD_DURATION_SEC
        while rclpy.ok() and time.monotonic() < hold_until:
            rclpy.spin_once(self, timeout_sec=POLL_INTERVAL_SEC)
            self._verify_hold(start, HOLD_HEIGHT_TOLERANCE_M)
        if not rclpy.ok():
            raise RuntimeError('ROS shut down during Hold')

        self.get_logger().info(f'{HOLD_DURATION_SEC:.0f} s of Hold confirmed. Requesting Land.')
        self._execute(self.land_client, Land.Goal(), 'Land')
        deadline = time.monotonic() + STATE_TIMEOUT_SEC
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=POLL_INTERVAL_SEC)
            state = self._fresh_state()
            if (
                state is not None
                and state.connection_epoch == start.connection_epoch
                and state.landed
                and not state.armed
            ):
                self.get_logger().info('PX4 touchdown and disarm confirmed')
                return
        raise RuntimeError('Fresh telemetry did not confirm touchdown and disarm')


def main() -> int:
    """Run one flight in the explicitly selected ROS namespace."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('namespace', help='Absolute ROS namespace of the commissioned aircraft')
    arguments = parser.parse_args()
    try:
        validate_namespace(arguments.namespace)
    except InvalidNamespaceException as error:
        parser.error(str(error))
    try:
        rclpy.init(args=[])
        try:
            flight = HoverFlight(arguments.namespace)
            try:
                flight.run()
            finally:
                flight.destroy_node()
        finally:
            rclpy.try_shutdown()
    except (RuntimeError, ExternalShutdownException, KeyboardInterrupt) as error:
        print(f'Flight ended without confirmation ({error or "interrupted"}).', file=sys.stderr)
        print(
            'Use the pilot recovery procedure if the aircraft may still be armed.', file=sys.stderr
        )
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
