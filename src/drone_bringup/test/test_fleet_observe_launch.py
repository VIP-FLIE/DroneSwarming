"""Inspect two flight-disabled application graphs without any PX4 peers."""

import os
import signal
import subprocess
import tempfile
import time
import unittest

import rclpy
from rclpy.action.graph import get_action_server_names_and_types_by_node
from rclpy.node import Node


class FleetObserveLaunchTest(unittest.TestCase):
    """Verify the installed example maps application and PX4 topic namespaces."""

    def test_namespaces_bind_only_to_the_assigned_topics(self) -> None:
        """Inspect the launched names and PX4 subscriptions on a local-only ROS domain."""
        with tempfile.TemporaryFile(mode='w+') as launch_log:
            process = subprocess.Popen(
                ['ros2', 'launch', 'drone_bringup', 'fleet_observe.launch.py'],
                stdout=launch_log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            rclpy.init()
            node = Node('fleet_launch_inspector')
            try:
                deadline = time.monotonic() + 18.0
                while time.monotonic() < deadline:
                    self.assertIsNone(process.poll(), 'Fleet launch exited')
                    rclpy.spin_once(node, timeout_sec=0.05)
                    if all(self.has_bound_stack(node, aircraft) for aircraft in ('alpha', 'bravo')):
                        return
                self.fail(f'Fleet graphs did not match manifest: {node.get_topic_names_and_types()}')
            finally:
                node.destroy_node()
                rclpy.shutdown()
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=10.0)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5.0)
                launch_log.seek(0)
                print(launch_log.read())

    @staticmethod
    def has_bound_stack(node: Node, aircraft: str) -> bool:
        """Check a complete node group with its own action and PX4 stream prefix."""
        namespace = f'/fleet_sim/{aircraft}'
        expected_prefix = f'/fleet_sim_px4/{aircraft}/fmu/out/'
        graph = node.get_node_names_and_namespaces()
        if any(
            graph.count((name, namespace)) != 1
            for name in ('vehicle_control', 'mission_execution', 'mission_planner')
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
        return (
            any(topic.startswith(f'{expected_prefix}vehicle_status') for topic in px4_topics)
            and all(topic.startswith(expected_prefix) for topic in px4_topics)
            and f'{namespace}/mission_execution/takeoff' in public_actions
        )


if __name__ == '__main__':
    unittest.main()
