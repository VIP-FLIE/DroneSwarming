# Copyright 2026 DroneSwarming maintainers.
"""Inspect the actual namespaced launch without enabling flight commands."""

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
from rclpy.action import ActionClient
from rclpy.action.graph import (
    get_action_client_names_and_types_by_node,
    get_action_server_names_and_types_by_node,
)
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from swarm_interfaces.action import Takeoff

TEST_NAMESPACE = '/command_boundary'


def generate_test_description() -> LaunchDescription:
    """Start the installed flight-disabled application launch."""
    launch_file = Path(get_package_share_directory('drone_bringup')) / 'launch'
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(launch_file / 'single_vehicle.launch.py')),
                launch_arguments={
                    'namespace': TEST_NAMESPACE,
                    'px4_topic_prefix': f'{TEST_NAMESPACE}/fmu',
                }.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class CommandEndpoints(unittest.TestCase):
    """Verify public ownership, internal clients, and unique launch endpoints."""

    def test_namespaced_command_boundary(self) -> None:
        """Launch all three nodes and compare their actual ROS action graph."""
        namespace = TEST_NAMESPACE
        operations: dict[str, str] = {
            'takeoff': 'Takeoff',
            'navigate_to': 'NavigateTo',
            'follow_trajectory': 'FollowTrajectory',
            'orbit_point': 'OrbitPoint',
            'land': 'Land',
        }
        expected_internal: dict[str, list[str]] = {
            f'{namespace}/vehicle_control/{name}': [f'swarm_interfaces/action/{action}']
            for name, action in operations.items()
        }
        expected_internal[f'{namespace}/vehicle_control/fly_mission'] = [
            'swarm_interfaces/action/FlyMission'
        ]
        expected_public: dict[str, list[str]] = {
            f'{namespace}/mission_execution/{name}': [f'swarm_interfaces/action/{action}']
            for name, action in operations.items()
        }
        expected_public[f'{namespace}/mission_execution/execute_flight_plan'] = [
            'swarm_interfaces/action/ExecuteFlightPlan'
        ]
        expected_public[f'{namespace}/execute_waypoint_mission'] = [
            'swarm_interfaces/action/ExecuteWaypointMission'
        ]
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = Node('command_boundary_inspector')
        try:
            deadline: float = time.monotonic() + 15.0
            public: dict[str, list[str]] = {}
            internal: dict[str, list[str]] = {}
            clients: dict[str, list[str]] = {}
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
                graph: list[tuple[str, str]] = node.get_node_names_and_namespaces()
                if any(
                    (name, namespace) not in graph
                    for name in ('vehicle_control', 'mission_execution', 'mission_planner')
                ):
                    continue
                public = dict(
                    get_action_server_names_and_types_by_node(node, 'mission_execution', namespace)
                )
                internal = dict(
                    get_action_server_names_and_types_by_node(node, 'vehicle_control', namespace)
                )
                clients = dict(
                    get_action_client_names_and_types_by_node(node, 'mission_execution', namespace)
                )
                if (
                    public == expected_public
                    and internal == expected_internal
                    and clients == expected_internal
                ):
                    break
            self.assertEqual(public, expected_public)
            self.assertEqual(internal, expected_internal)
            self.assertEqual(clients, expected_internal)
            self.assertEqual(
                get_action_client_names_and_types_by_node(node, 'vehicle_control', namespace),
                [],
            )
            graph = node.get_node_names_and_namespaces()
            self.assertEqual(graph.count(('vehicle_control', namespace)), 1)
            self.assertEqual(graph.count(('mission_execution', namespace)), 1)
            self.assertEqual(graph.count(('mission_planner', namespace)), 1)
            self.assertEqual(
                get_action_client_names_and_types_by_node(node, 'mission_planner', namespace),
                [],
            )
            for server in ('mission_execution', 'vehicle_control'):
                client = ActionClient(node, Takeoff, f'{namespace}/{server}/takeoff')
                self.assertTrue(client.wait_for_server(timeout_sec=2.0))
                pending = client.send_goal_async(Takeoff.Goal(altitude_m=3.0))
                rclpy.spin_until_future_complete(node, pending, timeout_sec=2.0)
                self.assertTrue(pending.done())
                self.assertFalse(pending.result().accepted)
                client.destroy()
        finally:
            node.destroy_node()
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
class CommandEndpointsShutdown(unittest.TestCase):
    """Verify launched nodes exited without a watchdog or crash."""

    def test_exit_codes(self, proc_info: launch_testing.ProcInfoHandler) -> None:
        """Require successful exit from every launched application process."""
        launch_testing.asserts.assertExitCodes(proc_info)
