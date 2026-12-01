"""Inspect two flight-disabled application graphs without any PX4 peers."""

import time
import unittest
from pathlib import Path

import launch_testing
import launch_testing.actions
import launch_testing.asserts
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.action.graph import get_action_server_names_and_types_by_node
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


def generate_test_description() -> LaunchDescription:
    """Start the installed flight-disabled application launch."""
    launch_file = Path(get_package_share_directory('drone_bringup')) / 'launch'
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(launch_file / 'fleet_observe.launch.py')),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class FleetObserveLaunchTest(unittest.TestCase):
    """Verify the installed example maps application and PX4 topic namespaces."""

    def test_namespaces_bind_only_to_the_assigned_topics(self) -> None:
        """Inspect the launched names and PX4 subscriptions on a local-only ROS domain."""
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = Node('fleet_launch_inspector')
        try:
            deadline = time.monotonic() + 18.0
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
                if all(self.has_bound_stack(node, aircraft) for aircraft in ('alpha', 'bravo')):
                    return
            self.fail(f'Fleet graphs did not match manifest: {node.get_topic_names_and_types()}')
        finally:
            node.destroy_node()
            rclpy.shutdown()

    @staticmethod
    def has_bound_stack(node: Node, aircraft: str) -> bool:
        """Check a complete node group with its own action and PX4 stream prefix."""
        namespace = f'/fleet_sim/{aircraft}'
        expected_prefix = f'/fleet_sim_px4/{aircraft}/fmu/out/'
        graph = node.get_node_names_and_namespaces()
        if any(
            graph.count((name, namespace)) != 1
            for name in ('vehicle_control', 'mission_execution', 'mission_planner', 'peer_status')
        ):
            return False
        subscriptions = node.get_subscriber_names_and_types_by_node('vehicle_control', namespace)
        px4_topics = [
            topic
            for topic, types in subscriptions
            if any(topic_type.startswith('px4_msgs/') for topic_type in types)
        ]
        public_actions = dict(
            get_action_server_names_and_types_by_node(node, 'mission_execution', namespace)
        )
        peer_subscriptions = dict(node.get_subscriber_names_and_types_by_node('peer_status', namespace))
        peer_aircraft = 'alpha' if aircraft == 'bravo' else 'bravo'
        return (
            any(topic.startswith(f'{expected_prefix}vehicle_status') for topic in px4_topics)
            and all(topic.startswith(expected_prefix) for topic in px4_topics)
            and f'{namespace}/mission_execution/takeoff' in public_actions
            and f'/fleet_sim/{peer_aircraft}/peer_status' in peer_subscriptions
            and f'{namespace}/vehicle_state' in peer_subscriptions
        )


@launch_testing.post_shutdown_test()
class FleetObserveShutdown(unittest.TestCase):
    """Verify launched nodes exited without a watchdog or crash."""

    def test_exit_codes(self, proc_info: launch_testing.ProcInfoHandler) -> None:
        """Require successful exit from every launched application process."""
        launch_testing.asserts.assertExitCodes(proc_info)
