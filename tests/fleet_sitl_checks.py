"""Verify controller routing through the networkless dual PX4 harness."""

from __future__ import annotations

import argparse
import json
from copy import deepcopy
from functools import partial
from pathlib import Path
from time import monotonic
from typing import TYPE_CHECKING

import rclpy
from action_msgs.msg import GoalStatus
from drone_bringup.fleet_manifest import AircraftIdentity, load_fleet_manifest
from geometry_msgs.msg import Point
from px4_msgs.msg import VehicleCommand, VehicleStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from swarm_interfaces.action import ExecuteWaypointMission, Land
from swarm_interfaces.msg import PeerStatus, VehicleState

if TYPE_CHECKING:
    from collections.abc import Callable

_ROUTING_SCENARIOS = ('crossed-dds', 'crossed-mavlink', 'matched', 'concurrent')
_EXPECTED_FLEET_SIZE = 2
_FIRST_ROUTE_DISTANCE_M = 4.0
_ROUTE_ALTITUDE_M = 5.0
_SIMULATION_QOS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)


def generate_manifests(manifest_path: Path, artifact_directory: Path) -> None:
    """Create known-good and crossed bindings using the same two aircraft records."""
    load_fleet_manifest(manifest_path)
    matched = json.loads(manifest_path.read_text(encoding='utf-8'))
    if len(matched['aircraft']) != _EXPECTED_FLEET_SIZE:
        message = 'Fleet SITL requires the two-aircraft simulation fixture'
        raise ValueError(message)
    for scenario in ('matched', 'concurrent'):
        (artifact_directory / f'{scenario}.json').write_text(
            json.dumps(matched, indent=2) + '\n', encoding='utf-8'
        )
    for scenario, field in (
        ('crossed-dds', 'px4_topic_prefix'),
        ('crossed-mavlink', 'mission_connection_url'),
    ):
        crossed = deepcopy(matched)
        alpha, bravo = crossed['aircraft']
        alpha[field], bravo[field] = bravo[field], alpha[field]
        (artifact_directory / f'{scenario}.json').write_text(
            json.dumps(crossed, indent=2) + '\n', encoding='utf-8'
        )


class FleetCheck(Node):
    """Collect loopback ROS and PX4 evidence and submit ordinary public or internal test goals."""

    def __init__(self, manifest: tuple[AircraftIdentity, ...]) -> None:
        """Subscribe to both commissioned graphs before running one test scenario."""
        super().__init__('fleet_sitl_check')
        self._manifest = manifest
        self._states: dict[str, VehicleState] = {}
        self._px4_status: dict[str, VehicleStatus] = {}
        self._app_peer_ids: dict[str, str] = {}
        self._target_systems: dict[str, list[int]] = {row.vehicle_id: [] for row in manifest}
        self._armed_counts = dict.fromkeys(self._target_systems, 0)
        for identity in manifest:
            vehicle_id = identity.vehicle_id
            self.create_subscription(
                VehicleState,
                f'{identity.namespace}/vehicle_state',
                partial(self._record_state, vehicle_id),
                _SIMULATION_QOS,
            )
            self.create_subscription(
                PeerStatus,
                f'{identity.namespace}/peer_status',
                partial(self._record_peer_status, vehicle_id),
                _SIMULATION_QOS,
            )
            self.create_subscription(
                VehicleStatus,
                f'{identity.px4_topic_prefix}/out/vehicle_status_v1',
                partial(self._record_px4_status, vehicle_id),
                _SIMULATION_QOS,
            )
            self.create_subscription(
                VehicleCommand,
                f'{identity.px4_topic_prefix}/in/vehicle_command',
                partial(self._record_px4_command, vehicle_id),
                _SIMULATION_QOS,
            )

    def _record_state(self, vehicle_id: str, state: VehicleState) -> None:
        """Store the latest application state observed for an assigned namespace."""
        self._states[vehicle_id] = state

    def _record_peer_status(self, vehicle_id: str, status: PeerStatus) -> None:
        """Record the aircraft identity reported by the assigned peer topic."""
        self._app_peer_ids[vehicle_id] = status.aircraft_id

    def _record_px4_status(self, vehicle_id: str, status: VehicleStatus) -> None:
        """Track each actual controller's system number and any observed arming."""
        self._px4_status[vehicle_id] = status
        if status.arming_state == VehicleStatus.ARMING_STATE_ARMED:
            self._armed_counts[vehicle_id] += 1

    def _record_px4_command(self, vehicle_id: str, command: VehicleCommand) -> None:
        """Record the target on each commissioned controller command topic."""
        self._target_systems[vehicle_id].append(command.target_system)

    def _wait_for(self, predicate: Callable[[], bool], deadline_sec: float, label: str) -> None:
        """Spin until the requested evidence arrives or a bounded deadline expires."""
        deadline = monotonic() + deadline_sec
        while monotonic() < deadline:
            if predicate():
                return
            rclpy.spin_once(self, timeout_sec=0.08)
        message = f'Timed out waiting for {label}'
        raise RuntimeError(message)

    def _has_connected_processors(self) -> bool:
        """Check both real PX4 systems and application observations are discoverable."""
        return all(
            identity.vehicle_id in self._states
            and self._app_peer_ids.get(identity.vehicle_id) == identity.vehicle_id
            and identity.vehicle_id in self._px4_status
            and self._px4_status[identity.vehicle_id].system_id == identity.px4_system_id
            for identity in self._manifest
        )

    def reject_crossed_links(self, scenario: str) -> None:
        """Require public and internal Land admission to reject crossed controller bindings."""
        self._wait_for(self._has_connected_processors, 60.0, 'two PX4 and peer status graphs')
        if scenario == 'crossed-mavlink':
            self._wait_for(
                lambda: all(state.status_valid for state in self._states.values()),
                10.0,
                'uncrossed DDS status with crossed MAVLink',
            )
        for identity in self._manifest:
            for endpoint in ('mission_execution/land', 'vehicle_control/land'):
                client = ActionClient(self, Land, f'{identity.namespace}/{endpoint}')
                try:
                    self._wait_for(client.server_is_ready, 6.0, f'{identity.namespace}/{endpoint}')
                    response = client.send_goal_async(Land.Goal())
                    self._wait_for(response.done, 10.0, 'Land admission result')
                    if response.result().accepted:
                        message = f'{scenario} admitted {identity.vehicle_id}/{endpoint}'
                        raise RuntimeError(message)
                finally:
                    client.destroy()
        if any(state.px4_identity_verified for state in self._states.values()):
            message = f'{scenario} reported a verified controller identity'
            raise RuntimeError(message)
        if any(self._target_systems.values()) or any(self._armed_counts.values()):
            message = f'{scenario} produced a controller command or an armed state'
            raise RuntimeError(message)
        print(f'{scenario}: four Land goals rejected, zero PX4 commands or armed samples', flush=True)

    def _is_ready(self, vehicle_id: str) -> bool:
        """Require confirmed identity and fresh grounded application state."""
        state = self._states.get(vehicle_id)
        return (
            state is not None
            and state.px4_identity_verified
            and state.global_position_valid
            and state.land_state_valid
            and state.status_valid
            and state.landed
            and not state.armed
            and not state.failsafe
        )

    def _run_routes(self, active: tuple[AircraftIdentity, ...]) -> None:
        """Execute one or two disjoint routes and compare per-aircraft command effects."""
        previous_commands = {vehicle_id: len(targets) for vehicle_id, targets in self._target_systems.items()}
        previous_arming = self._armed_counts.copy()
        clients = [
            ActionClient(self, ExecuteWaypointMission, f'{identity.namespace}/execute_waypoint_mission')
            for identity in active
        ]
        try:
            for client in clients:
                self._wait_for(client.server_is_ready, 12.0, 'native route action discovery')
            admissions = [
                client.send_goal_async(
                    ExecuteWaypointMission.Goal(
                        frame_id='relative_enu',
                        takeoff_altitude_m=_ROUTE_ALTITUDE_M,
                        waypoint_offsets=[Point(x=_FIRST_ROUTE_DISTANCE_M, z=_ROUTE_ALTITUDE_M)],
                        position_tolerance_m=0.75,
                        waypoint_timeout_sec=45.0,
                        land_after_waypoints=True,
                        has_explicit_landing_position=True,
                        landing_position=self._states[identity.vehicle_id].geographic_position,
                    )
                )
                for client, identity in zip(clients, active, strict=True)
            ]
            self._wait_for(lambda: all(admission.done() for admission in admissions), 12.0, 'route admission')
            handles = [admission.result() for admission in admissions]
            if not all(handle.accepted for handle in handles):
                message = 'A verified native route was rejected'
                raise RuntimeError(message)
            results = [handle.get_result_async() for handle in handles]
            self._wait_for(lambda: all(result.done() for result in results), 100.0, 'native routes')
            for result in results:
                outcome = result.result()
                if (
                    outcome.status != GoalStatus.STATUS_SUCCEEDED
                    or not outcome.result.success
                    or outcome.result.completed_waypoints != 1
                ):
                    message = f'Native route failed: {outcome.result.message}'
                    raise RuntimeError(message)
            self._wait_for(
                lambda: all(self._is_ready(identity.vehicle_id) for identity in self._manifest),
                8.0,
                'both controllers grounded and disarmed',
            )
        finally:
            for client in clients:
                client.destroy()
        for identity in self._manifest:
            vehicle_id = identity.vehicle_id
            targets = self._target_systems[vehicle_id][previous_commands[vehicle_id]:]
            armed = self._armed_counts[vehicle_id] - previous_arming[vehicle_id]
            if identity in active:
                if set(targets) != {identity.px4_system_id} or not armed:
                    message = f'{vehicle_id} lacks matching DDS command and arming evidence'
                    raise RuntimeError(message)
            elif targets or armed:
                message = f'Non-selected controller {vehicle_id} responded to another route'
                raise RuntimeError(message)
        print(
            'Route finished with independent command and arming evidence for '
            + ', '.join(identity.vehicle_id for identity in active),
            flush=True,
        )

    def prove_matched_routing(self, *, is_concurrent: bool) -> None:
        """Exercise distinct controller routing in the selected flight schedule."""
        self._wait_for(self._has_connected_processors, 60.0, 'two PX4 and peer status graphs')
        self._wait_for(
            lambda: all(self._is_ready(identity.vehicle_id) for identity in self._manifest),
            60.0,
            'commissioned controllers at their starting positions',
        )
        print(
            'Starting positions: '
            + ', '.join(
                f'{identity.vehicle_id}={self._states[identity.vehicle_id].geographic_position}'
                for identity in self._manifest
            ),
            flush=True,
        )
        if is_concurrent:
            self._run_routes(self._manifest)
        else:
            for identity in self._manifest:
                self._run_routes((identity,))


def main() -> None:
    """Select one isolated simulation check and record its result in the runner log."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenario', choices=('generate', *_ROUTING_SCENARIOS))
    parser.add_argument('manifest', type=Path)
    parser.add_argument('artifacts', type=Path)
    arguments = parser.parse_args()
    if arguments.scenario == 'generate':
        generate_manifests(arguments.manifest, arguments.artifacts)
        return
    rclpy.init()
    node = FleetCheck(load_fleet_manifest(arguments.manifest))
    try:
        if arguments.scenario in {'matched', 'concurrent'}:
            node.prove_matched_routing(is_concurrent=arguments.scenario == 'concurrent')
        else:
            node.reject_crossed_links(arguments.scenario)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
