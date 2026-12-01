# Copyright 2026 DroneSwarming maintainers.
"""Exercise local coordinator action admission with isolated ROS test doubles."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic, time_ns
from typing import TYPE_CHECKING
from unittest import TestCase, main

import rclpy
from rclpy.action import ActionServer, GoalResponse
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from swarm_geometry.geography import GeographicOrigin, enu_to_geographic
from swarm_interfaces.action import ExecuteWaypointMission, Land
from swarm_interfaces.msg import GeographicPosition, PeerStatus, VehicleState

from swarm_coordination.peer_transport import PEER_STATUS_QOS
from swarm_coordination.sector_coordinator import SectorCoordinator

if TYPE_CHECKING:
    from collections.abc import Callable

    from rclpy.action.server import ServerGoalHandle

ALPHA_NS = '/fleet_sim/alpha'
BRAVO_NS = '/fleet_sim/bravo'
ALPHA_BOOT = 'alpha-test-boot'
BRAVO_BOOT = 'bravo-test-boot'
SITE = GeographicOrigin(47.397971057728974, 8.546163739800146, 0.0)
NATIVE_PLAN = (
    Path(__file__).resolve().parents[2]
    / 'mission_planner/examples/synthetic/two-sector-native.json'
)
DIGEST = 'ddc77d78ba1f7d318e84efc43b11a3593726dcd7414eb7cd95488a0fe675e3ee'
NANOSECONDS_PER_SECOND = 1_000_000_000


class SectorCoordinatorRosTest(TestCase):
    """Check local execution, priority, and compatible peer rejoin through ROS endpoints."""

    def setUp(self) -> None:
        """Start ordered local test doubles on the loopback ROS graph."""
        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        self._directory = TemporaryDirectory()
        self.addCleanup(self._directory.cleanup)
        self._intent = Path(self._directory.name)
        self._executor = SingleThreadedExecutor()
        self.addCleanup(self._executor.shutdown)
        self._backend = Node('coordinator_native_actions', namespace=ALPHA_NS)
        self.addCleanup(self._backend.destroy_node)
        self._peer = Node('coordinator_peer', namespace=BRAVO_NS)
        self.addCleanup(self._peer.destroy_node)
        self._executor.add_node(self._backend)
        self._executor.add_node(self._peer)

        self._mission_goals: list[ExecuteWaypointMission.Goal] = []
        self._land_goals: list[Land.Goal] = []
        self._mission_results = 0
        self._reports: list[int] = []
        self._mission = ActionServer(
            self._backend,
            ExecuteWaypointMission,
            'execute_waypoint_mission',
            self._execute_mission,
            goal_callback=self._admit_mission,
        )
        self._land = ActionServer(self._backend, Land, 'mission_execution/land', self._execute_land)
        self._state_publisher = self._backend.create_publisher(VehicleState, 'vehicle_state', 10)
        self._peer_publisher = self._peer.create_publisher(
            PeerStatus, 'peer_status', PEER_STATUS_QOS
        )
        self._peer.create_subscription(
            PeerStatus, f'{ALPHA_NS}/peer_status', self._observe_report, PEER_STATUS_QOS
        )
        parameters = [
            Parameter(name, value=value)
            for name, value in {
                'enable_simulated_commands': True,
                'aircraft_id': 'uav_alpha',
                'boot_id': ALPHA_BOOT,
                'sector_plan_path': str(NATIVE_PLAN),
                'sector_plan_sha256': DIGEST,
                'ground_intent_directory': str(self._intent),
                'peer_bindings': json.dumps([[BRAVO_NS, 'uav_bravo', BRAVO_BOOT]]),
            }.items()
        ]
        self.assertEqual(hashlib.sha256(NATIVE_PLAN.read_bytes()).hexdigest(), DIGEST)
        self._coordinator = SectorCoordinator(namespace=ALPHA_NS, parameter_overrides=parameters)
        self.addCleanup(self._coordinator.close)
        self._executor.add_node(self._coordinator)
        self._wait_for(lambda: len(self._reports) > 0)

    def test_local_marker_mismatch_partition_rejoin_and_completion(self) -> None:
        """Require current matching peer evidence and independent local touchdown."""
        self._publish_state(east_m=-25.0)
        self._publish_peer(1, digest='b' * 64)
        self._spin_for(0.25)
        self._request('takeoff')
        self.assertEqual(self._mission_goals, [])
        self._spin_for(1.05)

        self._publish_state(east_m=-25.0)
        self._publish_peer(2, boot_id='unverified-new-boot')
        self._spin_for(0.2)
        self._request('takeoff')
        self.assertEqual(self._mission_goals, [])

        for sequence, task_id in ((2, ''), (3, 'survey_alpha'), (3, 'survey_bravo')):
            with self.subTest(sequence=sequence, task_id=task_id):
                self._publish_peer(sequence, task_id=task_id)
                self._publish_state(east_m=-25.0)
                self._spin_for(0.15)
                self._request('takeoff')
                self.assertEqual(self._mission_goals, [])

        self._publish_peer(4)
        self._publish_state(east_m=-25.0)
        self._spin_for(0.15)
        self._publish_peer(5)
        self._publish_state(east_m=-25.0, is_identity_verified=False)
        self._spin_for(0.2)
        self._request('takeoff')
        self.assertEqual(self._mission_goals, [])
        self._publish_state(east_m=-25.0)
        self._spin_for(0.15)
        self._request('takeoff')
        self._wait_for(lambda: self._mission_results == 1)
        self._wait_for(lambda: (self._intent / 'takeoff.admission-observed').is_file())
        self.assertEqual(len(self._mission_goals), 1)
        self.assertTrue(self._mission_goals[0].has_explicit_landing_position)
        self.assertEqual(self._mission_goals[0].frame_id, 'wgs84')
        self.assertEqual(len(self._mission_goals[0].waypoint_positions), 4)
        self._request('takeoff')
        self.assertEqual(len(self._mission_goals), 1)
        self.assertNotIn(PeerStatus.COMPLETED, self._reports)
        self._publish_state(east_m=-29.0)
        self._spin_for(0.15)
        self.assertNotIn(PeerStatus.COMPLETED, self._reports)
        self._publish_state(east_m=-25.0)
        self._wait_for(lambda: PeerStatus.COMPLETED in self._reports)

    def test_local_landing_precedes_takeoff_and_dispatches_once(self) -> None:
        """Keep local landing available during peer loss and block all later launch attempts."""
        self._publish_state(east_m=-25.0)
        self._publish_peer(1)
        self._spin_for(0.2)
        (self._intent / 'takeoff').touch()
        (self._intent / 'land').touch()
        self._wait_for(lambda: len(self._land_goals) == 1)
        self._request('takeoff')
        self.assertEqual(self._mission_goals, [])
        (self._intent / 'land').touch()
        self._spin_for(0.25)
        self.assertEqual(len(self._land_goals), 1)
        self.assertTrue((self._intent / 'land.dispatched').exists())
        self.assertFalse((self._intent / 'land').exists())

    def _admit_mission(self, goal: ExecuteWaypointMission.Goal) -> GoalResponse:
        """Count exact native public requests before accepting test flight."""
        self._mission_goals.append(goal)
        return GoalResponse.ACCEPT

    def _execute_mission(self, goal: ServerGoalHandle) -> ExecuteWaypointMission.Result:
        """Return successful native execution without generating physical evidence."""
        self._mission_results += 1
        goal.succeed()
        return ExecuteWaypointMission.Result(success=True, completed_waypoints=4)

    def _execute_land(self, goal: ServerGoalHandle) -> Land.Result:
        """Count and acknowledge local recovery requests."""
        self._land_goals.append(goal.request)
        goal.succeed()
        return Land.Result(success=True, landed=True)

    def _observe_report(self, report: PeerStatus) -> None:
        """Record the coordinator's status stream."""
        self._reports.append(report.task_status)

    def _publish_state(self, east_m: float, *, is_identity_verified: bool = True) -> None:
        """Publish a fresh, landed local estimate at the given site position."""
        point = enu_to_geographic(east_m, 0.0, 0.0, SITE)
        stamp_sec, stamp_nanosec = divmod(time_ns(), NANOSECONDS_PER_SECOND)
        state = VehicleState(
            connection_epoch=1,
            px4_identity_verified=is_identity_verified,
            status_valid=True,
            position_valid=True,
            land_state_valid=True,
            landed=True,
            global_position_valid=True,
            geographic_position=GeographicPosition(
                latitude_deg=point.latitude_deg,
                longitude_deg=point.longitude_deg,
                altitude_amsl_m=point.altitude_amsl_m,
            ),
            horizontal_position_uncertainty_m=0.25,
            vertical_position_uncertainty_m=0.25,
        )
        state.header.frame_id = f'{ALPHA_NS[1:]}/local_enu'
        state.header.stamp.sec = stamp_sec
        state.header.stamp.nanosec = stamp_nanosec
        self._state_publisher.publish(state)

    def _publish_peer(
        self,
        sequence: int,
        *,
        digest: str = DIGEST,
        boot_id: str = BRAVO_BOOT,
        task_id: str = 'survey_bravo',
    ) -> None:
        """Report one peer observation without exercising any ground input."""
        self._peer_publisher.publish(
            PeerStatus(
                aircraft_id='uav_bravo',
                boot_id=boot_id,
                sequence=sequence,
                flight_plan_id=digest if task_id else '',
                task_id=task_id,
                task_status=PeerStatus.GROUNDED if task_id else PeerStatus.UNKNOWN,
            )
        )

    def _request(self, name: str) -> None:
        """Wait until the coordinator has consumed the locally authored request."""
        request = self._intent / name
        request.touch()
        self._wait_for(lambda: not request.exists())

    def _spin_for(self, duration_sec: float) -> None:
        """Process the loopback graph for a bounded observation interval."""
        end = monotonic() + duration_sec
        while monotonic() < end:
            self._executor.spin_once(timeout_sec=0.02)

    def _wait_for(self, condition: Callable[[], bool]) -> None:
        """Wait for a deterministic local graph event with a finite deadline."""
        end = monotonic() + 3.0
        while not condition() and monotonic() < end:
            self._executor.spin_once(timeout_sec=0.02)
        self.assertTrue(condition())


if __name__ == '__main__':
    main()
