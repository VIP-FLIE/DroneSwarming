"""Verify controller routing through the networkless dual PX4 harness."""

from __future__ import annotations

import argparse
import json
import os
import re
import signal
from contextlib import suppress
from copy import deepcopy
from functools import partial
from math import dist, isfinite
from pathlib import Path
from threading import Lock
from time import monotonic
from typing import TYPE_CHECKING

import rclpy
from action_msgs.msg import GoalStatus
from drone_bringup.fleet_manifest import AircraftIdentity, load_fleet_manifest
from geometry_msgs.msg import Point
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode
from px4_msgs.msg import VehicleCommand, VehicleStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from swarm_coordination.sector_plan import SectorPlan, load_sector_plan
from swarm_interfaces.action import ExecuteWaypointMission, Land
from swarm_interfaces.msg import PeerStatus, VehicleState

if TYPE_CHECKING:
    from collections.abc import Callable

_ROUTING_SCENARIOS = ('crossed-dds', 'crossed-mavlink', 'matched', 'concurrent', 'fixed-sectors', 'fixed-sectors-peer-loss')
_EXPECTED_FLEET_SIZE = 2
_FIRST_ROUTE_DISTANCE_M = 4.0
_ROUTE_ALTITUDE_M = 5.0
_AIRBORNE_HEIGHT_M = 2.0
_LANDING_TOLERANCE_M = 2.0
_MINIMUM_SAMPLES = 30
_PEER_EXPIRY_SEC = 1.0
_POSE_TOPIC = '/world/vip_windy/dynamic_pose/info'
_SIMULATED_MODELS = {'uav_alpha': 'x500_1', 'uav_bravo': 'x500_2'}
_PAUSED_PEER = 'uav_alpha'
_RECEIVING_PEER = 'uav_bravo'
_PEER_LOSS_SEC = 2.5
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
        self._peer_reports: dict[str, PeerStatus] = {}
        self._peer_received_at: dict[str, float] = {}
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
        self._peer_reports[vehicle_id] = status
        self._peer_received_at[vehicle_id] = monotonic()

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
            and identity.vehicle_id in self._peer_reports
            and self._peer_reports[identity.vehicle_id].aircraft_id == identity.vehicle_id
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



class _GazeboTruth:
    """Record independent world positions directly from the networkless simulator."""

    def __init__(self) -> None:
        """Subscribe to all model poses with one receiver for synchronized comparisons."""
        self._guard = Lock()
        self._samples: dict[str, list[tuple[float, float, float, float]]] = {
            vehicle_id: [] for vehicle_id in _SIMULATED_MODELS
        }
        self._minimum_separation_m = float('inf')
        self._was_concurrent = False
        self._gazebo = GazeboNode()
        if not self._gazebo.subscribe(Pose_V, _POSE_TOPIC, self._record):
            message = f'Unable to observe simulator truth on {_POSE_TOPIC}'
            raise RuntimeError(message)

    def _record(self, message: Pose_V) -> None:
        """Append same-frame samples of the two commissioned simulator models."""
        positions = {
            pose.name: (pose.position.x, pose.position.y, pose.position.z)
            for pose in message.pose
            if pose.name in _SIMULATED_MODELS.values()
        }
        if set(positions) != set(_SIMULATED_MODELS.values()):
            return
        with self._guard:
            arrival = monotonic()
            for vehicle_id, model in _SIMULATED_MODELS.items():
                self._samples[vehicle_id].append((arrival, *positions[model]))
            alpha, bravo = positions.values()
            self._minimum_separation_m = min(self._minimum_separation_m, dist(alpha, bravo))
            self._was_concurrent |= min(alpha[2], bravo[2]) >= _AIRBORNE_HEIGHT_M

    def has_samples(self) -> bool:
        """Return whether both commissioned models appeared together in Gazebo."""
        with self._guard:
            return all(self._samples.values())

    def had_airborne_pair(self) -> bool:
        """Return whether both models have been measured airborne in the same sample."""
        with self._guard:
            return self._was_concurrent

    def close(self, output: Path) -> None:
        """Save the independent trajectory trace and stop receiving Gazebo data."""
        self._gazebo.unsubscribe(_POSE_TOPIC)
        with self._guard:
            output.write_text(json.dumps(self._samples) + '\n', encoding='utf-8')

    def verify(self, plan: SectorPlan) -> float:
        """Check simultaneous flight and every sampled pose against owned reservations."""
        with self._guard:
            if not self._was_concurrent or not isfinite(self._minimum_separation_m):
                message = 'Gazebo did not record simultaneous airborne truth for both aircraft'
                raise RuntimeError(message)
            for assignment in plan.assignments:
                samples = self._samples[assignment.aircraft_id]
                route = assignment.route
                if route is None or len(samples) < _MINIMUM_SAMPLES:
                    message = f'Insufficient Gazebo positions for {assignment.aircraft_id}'
                    raise RuntimeError(message)
                landing = next(volume for volume in assignment.volumes if volume.phase == 'landing')
                for _, east_m, north_m, up_m in samples:
                    if not landing.contains((east_m, north_m, up_m), (0.0, 0.0, 0.0)):
                        message = f'{assignment.aircraft_id} left its reserve at {(east_m, north_m, up_m)}'
                        raise RuntimeError(message)
                if dist(samples[-1][1:], route.landing_enu_m) > _LANDING_TOLERANCE_M:
                    message = f'{assignment.aircraft_id} missed its planned landing in Gazebo truth'
                    raise RuntimeError(message)
            return self._minimum_separation_m


class SectorFlightCheck(FleetCheck):
    """Verify fixed-sector flight after the operator has authored both launch markers."""

    def __init__(self, manifest: tuple[AircraftIdentity, ...], plan: SectorPlan) -> None:
        """Start passive ROS, PX4 and Gazebo observers for the same two aircraft."""
        super().__init__(manifest)
        self._plan = plan
        self._assignments = {assignment.aircraft_id: assignment for assignment in plan.assignments}
        self._truth = _GazeboTruth()

    def _has_task_status(self, vehicle_id: str, status: int) -> bool:
        """Check independently published task identity and verified native progress."""
        report = self._peer_reports[vehicle_id]
        assignment = self._assignments[vehicle_id]
        return (
            report.task_status == status
            and report.flight_plan_id == self._plan.sha256
            and report.task_id == assignment.task_id
            and report.position_valid
            and report.health_valid
            and report.healthy
            and (
                status != PeerStatus.COMPLETED
                or (
                    assignment.route is not None
                    and report.route_progress_valid
                    and report.completed_waypoints == len(assignment.route.waypoints_enu_m)
                )
            )
        )

    def _exercise_peer_loss(self, artifacts: Path) -> None:
        """Pause one isolated coordinator while both actual native missions continue."""
        self._wait_for(
            lambda: self._truth.had_airborne_pair() and all(
                status.arming_state == VehicleStatus.ARMING_STATE_ARMED
                for status in self._px4_status.values()
            ),
            50.0,
            'both native controllers armed and airborne before peer loss',
        )
        application_log = artifacts / 'console/application-fixed-sectors-peer-loss.log'
        initial_log = application_log.read_text(encoding='utf-8', errors='replace')
        match = re.search(
            rf'\[sector_coordinator_{_PAUSED_PEER}-\d+\]: process started with pid \[([0-9]+)\]',
            initial_log,
        )
        if match is None:
            message = 'Could not identify the isolated coordinator process'
            raise RuntimeError(message)
        coordinator_pid = int(match[1])
        arguments = Path(f'/proc/{coordinator_pid}/cmdline').read_bytes().split(b'\0')
        local_identity = next(row for row in self._manifest if row.vehicle_id == _PAUSED_PEER)
        if not any(arg.endswith(b'/swarm_coordination/sector_coordinator') for arg in arguments) or (
            f'__ns:={local_identity.namespace}'.encode() not in arguments
        ):
            message = 'Process identity differs from the commissioned paused coordinator'
            raise RuntimeError(message)

        observed_peer = self._peer_reports[_PAUSED_PEER]
        observed_receiver = self._peer_reports[_RECEIVING_PEER]
        previous_controller_time = self._px4_status[_PAUSED_PEER].timestamp
        os.kill(coordinator_pid, signal.SIGSTOP)
        try:
            resume_at = monotonic() + _PEER_LOSS_SEC
            while monotonic() < resume_at:
                rclpy.spin_once(self, timeout_sec=0.08)
            partition_log = application_log.read_text(encoding='utf-8', errors='replace')
            if (
                f'Peer observation expired for {_PAUSED_PEER}' not in partition_log[len(initial_log):]
                or monotonic() - self._peer_received_at[_PAUSED_PEER] < _PEER_EXPIRY_SEC
                or self._peer_reports[_RECEIVING_PEER].sequence <= observed_receiver.sequence
                or self._px4_status[_PAUSED_PEER].timestamp <= previous_controller_time
                or not all(status.arming_state == VehicleStatus.ARMING_STATE_ARMED
                           for status in self._px4_status.values())
            ):
                message = 'Peer loss did not preserve both native flights and independent DDS status'
                raise RuntimeError(message)
        finally:
            with suppress(ProcessLookupError):
                os.kill(coordinator_pid, signal.SIGCONT)
        expired_sequence = self._peer_reports[_PAUSED_PEER].sequence
        self._wait_for(
            lambda: (
                self._peer_reports[_PAUSED_PEER].boot_id == observed_peer.boot_id
                and self._peer_reports[_PAUSED_PEER].sequence > expired_sequence
                and f'Peer observation is current for {_PAUSED_PEER}' in application_log.read_text(
                    encoding='utf-8', errors='replace'
                )[len(partition_log):]
            ),
            10.0,
            'same-boot increasing peer rejoin',
        )
        print('Peer observation expired while both controllers flew; same boot rejoined', flush=True)

    def prove_sector_flight(self, artifacts: Path, scenario: str) -> None:
        """Authorize one local route per vehicle and observe both complete autonomously."""
        try:
            self._wait_for(self._has_connected_processors, 60.0, 'independent PX4 and peer graphs')
            self._wait_for(
                lambda: self._truth.has_samples() and all(
                    self._is_ready(vehicle_id) and self._has_task_status(vehicle_id, PeerStatus.GROUNDED)
                    for vehicle_id in self._assignments
                ),
                60.0,
                'commissioned grounded peer and Gazebo evidence',
            )
            if any(self._armed_counts.values()) or any(self._target_systems.values()):
                message = 'Controller activity preceded authored local departure'
                raise RuntimeError(message)
            for vehicle_id in self._assignments:
                request = artifacts / f'{scenario}-intent' / vehicle_id / 'takeoff'
                request.touch(exist_ok=False)
            self._wait_for(
                lambda: all(
                    (artifacts / f'{scenario}-intent' / vehicle_id / 'takeoff.dispatched').is_file()
                    and not (artifacts / f'{scenario}-intent' / vehicle_id / 'takeoff').exists()
                    for vehicle_id in self._assignments
                ),
                12.0,
                'two local dispatch claims',
            )
            print('Both local takeoff authorizations consumed; no further ground requests', flush=True)
            if scenario == 'fixed-sectors-peer-loss':
                self._exercise_peer_loss(artifacts)
            self._wait_for(
                lambda: all(
                    self._has_task_status(vehicle_id, PeerStatus.COMPLETED) and self._is_ready(vehicle_id)
                    and self._px4_status[vehicle_id].arming_state == VehicleStatus.ARMING_STATE_DISARMED
                    for vehicle_id in self._assignments
                ),
                145.0,
                'independent native completion, touchdown and PX4 disarm',
            )
            for identity in self._manifest:
                if (
                    set(self._target_systems[identity.vehicle_id]) != {identity.px4_system_id}
                    or self._armed_counts[identity.vehicle_id] == 0
                ):
                    message = f'No independent command and arming evidence for {identity.vehicle_id}'
                    raise RuntimeError(message)
            minimum_separation_m = self._truth.verify(self._plan)
            print(
                'Both fixed-sector routes completed with independent command, peer, and Gazebo '
                f'containment evidence. Minimum sampled separation was {minimum_separation_m:.2f} m.',
                flush=True,
            )
        finally:
            self._truth.close(artifacts / f'{scenario}-gazebo-enu.json')
            self._save_evidence(artifacts / f'{scenario}-dds.json')

    def _save_evidence(self, output: Path) -> None:
        """Persist per-controller command, arming, and final peer observations."""
        evidence = {
            vehicle_id: {
                'expected_system_id': identity.px4_system_id,
                'command_targets': self._target_systems[vehicle_id],
                'armed_sample_count': self._armed_counts[vehicle_id],
                'final_arming_state': self._px4_status[vehicle_id].arming_state,
                'peer_task_status': report.task_status,
                'peer_plan_sha256': report.flight_plan_id,
                'peer_sequence': report.sequence,
                'completed_waypoints': report.completed_waypoints,
                'application_px4_identity_verified': self._states[vehicle_id].px4_identity_verified,
                'application_status_valid': self._states[vehicle_id].status_valid,
                'application_landed': self._states[vehicle_id].landed,
                'application_armed': self._states[vehicle_id].armed,
                'peer_position_valid': report.position_valid,
                'peer_health_valid': report.health_valid,
                'peer_healthy': report.healthy,
            }
            for identity in self._manifest
            if (vehicle_id := identity.vehicle_id) in self._px4_status
            and vehicle_id in self._states
            and (report := self._peer_reports.get(vehicle_id)) is not None
        }
        output.write_text(json.dumps(evidence, indent=2) + '\n', encoding='utf-8')

def main() -> None:
    """Select one isolated simulation check and record its result in the runner log."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenario', choices=('generate', *_ROUTING_SCENARIOS))
    parser.add_argument('manifest', type=Path)
    parser.add_argument('artifacts', type=Path)
    parser.add_argument('--sector-plan', type=Path)
    parser.add_argument('--sector-sha256')
    arguments = parser.parse_args()
    if arguments.scenario == 'generate':
        generate_manifests(arguments.manifest, arguments.artifacts)
        return
    rclpy.init()
    manifest = load_fleet_manifest(arguments.manifest)
    if arguments.scenario.startswith('fixed-sectors'):
        if arguments.sector_plan is None or arguments.sector_sha256 is None:
            parser.error('fixed-sectors requires an approved sector plan and digest')
        plan = load_sector_plan(arguments.sector_plan, approved_sha256=arguments.sector_sha256)
        node = SectorFlightCheck(manifest, plan)
    else:
        node = FleetCheck(manifest)
    try:
        if isinstance(node, SectorFlightCheck):
            node.prove_sector_flight(
                arguments.artifacts, arguments.scenario,
            )
        elif arguments.scenario in {'matched', 'concurrent'}:
            node.prove_matched_routing(is_concurrent=arguments.scenario == 'concurrent')
        else:
            node.reject_crossed_links(arguments.scenario)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
