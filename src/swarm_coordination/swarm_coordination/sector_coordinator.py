# Copyright 2026 DroneSwarming maintainers.
"""Run one fixed-sector coordinator against an isolated simulated aircraft."""

from __future__ import annotations

import math
import os
from dataclasses import dataclass
from pathlib import Path
from time import monotonic_ns
from typing import TYPE_CHECKING

import rclpy
from action_msgs.msg import GoalStatus
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from swarm_geometry.geography import GeographicOrigin, enu_to_geographic, geographic_to_enu
from swarm_interfaces.action import ExecuteWaypointMission, Land
from swarm_interfaces.msg import GeographicPosition, PeerStatus, VehicleState

from swarm_coordination.ground_intent import GroundIntent, GroundIntentDirectory
from swarm_coordination.local_sortie import LocalEvidence, LocalSortie, TakeoffAdmission
from swarm_coordination.peer_observations import PeerBinding
from swarm_coordination.peer_status_node import parse_peer_bindings
from swarm_coordination.peer_transport import PeerStatusTransport
from swarm_coordination.sector_observations import SectorReport, SyntheticSectorReceiver, TaskStatus
from swarm_coordination.sector_plan import SectorPlanError

if TYPE_CHECKING:
    from rclpy.action.client import ClientGoalHandle
    from rclpy.parameter import Parameter
    from rclpy.task import Future

    from swarm_coordination.peer_transport import PeerReport

_ADMISSION_TIMEOUT_NS = 10_000_000_000
_STATE_TIMEOUT_NS = 1_000_000_000
_PEER_TIMEOUT_NS = 1_000_000_000
_POLL_PERIOD_SEC = 0.1
_NANOSECONDS_PER_SECOND = 1_000_000_000
_LANDING_CONFIRMATION_TOLERANCE_M = 2.0
_WAYPOINT_TOLERANCE_M = 0.5
_WIRE_STATUS = {
    TaskStatus.UNKNOWN: PeerStatus.UNKNOWN,
    TaskStatus.ACCEPTED: PeerStatus.ACCEPTED,
    TaskStatus.EXECUTING: PeerStatus.EXECUTING,
    TaskStatus.COMPLETED: PeerStatus.COMPLETED,
    TaskStatus.GROUNDED: PeerStatus.GROUNDED,
}
_WIRE_TASK = {wire: task for task, wire in _WIRE_STATUS.items()}


@dataclass(frozen=True, slots=True)
class _VehicleObservation:
    """Hold receiver-stamped position and independent local state validity."""

    position: GeographicOrigin | None
    position_enu_m: tuple[float, float, float] | None
    uncertainty_m: tuple[float, float, float] | None
    healthy: bool | None
    evidence: LocalEvidence


class SectorCoordinator(Node):
    """Read local ground intent and use only the local mission executor's public actions."""

    def __init__(
        self, *, namespace: str | None = None, parameter_overrides: list[Parameter] | None = None
    ) -> None:
        """Validate fixed identities and routes before opening local command admission."""
        super().__init__(
            'sector_coordinator', namespace=namespace, parameter_overrides=parameter_overrides
        )
        self._intent: GroundIntentDirectory | None = None
        try:
            self._configure()
        except Exception:
            self.close()
            raise

    def _configure(self) -> None:
        """Load immutable parameters and set up serialized ROS callbacks."""
        read_only = ParameterDescriptor(read_only=True)
        self._enabled = self.declare_parameter(
            'enable_simulated_commands', value=False, descriptor=read_only
        ).value
        if self._enabled and (
            os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or os.getenv('ROS_STATIC_PEERS')
        ):
            message = 'enabled coordinator requires localhost ROS discovery and no static peers'
            raise ValueError(message)

        aircraft_id = self.declare_parameter('aircraft_id', '', read_only).value
        boot_id = self.declare_parameter('boot_id', '', read_only).value
        path = self.declare_parameter('sector_plan_path', '', read_only).value
        self._plan_digest = self.declare_parameter('sector_plan_sha256', '', read_only).value
        intent_path = self.declare_parameter('ground_intent_directory', '', read_only).value
        configured_peers = self.declare_parameter('peer_bindings', '[]', read_only).value
        peers = parse_peer_bindings(configured_peers)
        local = PeerBinding(self.get_namespace(), aircraft_id, boot_id)
        self._sector = SyntheticSectorReceiver(
            Path(path),
            approved_sha256=self._plan_digest,
            local_aircraft_id=local.aircraft_id,
            namespaces_by_aircraft={
                binding.aircraft_id: binding.namespace for binding in (local, *peers)
            },
            timeout_ns=_PEER_TIMEOUT_NS,
        )
        self._assignment = self._sector.local_assignment()
        route = self._assignment.route
        if route is None:
            message = 'runtime requires commissioned version 2 native routes'
            raise SectorPlanError(message)
        self._route = route
        self._origin = self._sector.site_origin
        self._peers = {binding.aircraft_id: binding for binding in peers}
        self._fresh_peer_ids: set[str] = set()
        bound_at_ns = monotonic_ns()
        for peer in peers:
            if not self._sector.bind_verified_session(
                peer.aircraft_id, peer.namespace, peer.boot_id, bound_at_ns
            ):
                message = f'invalid commissioned peer binding for {peer.aircraft_id}'
                raise SectorPlanError(message)
        self._transport = PeerStatusTransport(
            self, local, peers, _PEER_TIMEOUT_NS, on_report=self._receive_peer_report
        )
        if self._enabled:
            if not intent_path or not Path(intent_path).is_absolute():
                message = 'enabled coordinator requires an absolute ground_intent_directory'
                raise ValueError(message)
            self._intent = GroundIntentDirectory(Path(intent_path))
        takeoff_admission = (
            self._intent.takeoff_admission()
            if self._intent is not None
            else TakeoffAdmission.UNREQUESTED
        )
        self._sortie = LocalSortie(
            len(route.waypoints_enu_m),
            confirmation_timeout_ns=_STATE_TIMEOUT_NS,
            admission_timeout_ns=_ADMISSION_TIMEOUT_NS,
            takeoff_admission=takeoff_admission,
            has_used_land=self._intent is not None and self._intent.dispatched(GroundIntent.LAND),
        )
        if takeoff_admission is TakeoffAdmission.UNRESOLVED:
            self._report_unknown_admission('No public mission admission observation was retained')
        self._state: _VehicleObservation | None = None
        self._last_source_stamp = -1
        self._state_frame = f'{local.namespace[1:]}/local_enu'
        self._native_goal = ExecuteWaypointMission.Goal(
            frame_id='wgs84',
            takeoff_altitude_m=route.takeoff_climb_m,
            waypoint_positions=[self._geographic_message(point) for point in route.waypoints_enu_m],
            position_tolerance_m=_WAYPOINT_TOLERANCE_M,
            land_after_waypoints=True,
            has_explicit_landing_position=True,
            landing_position=self._geographic_message(route.landing_enu_m),
        )
        self._mission = ActionClient(self, ExecuteWaypointMission, 'execute_waypoint_mission')
        self._land = ActionClient(self, Land, 'mission_execution/land')
        self.create_subscription(VehicleState, 'vehicle_state', self._receive_vehicle_state, 10)
        self.create_timer(
            _POLL_PERIOD_SEC, self._poll, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )

    def close(self) -> None:
        """Release the local authorization lock before destroying the ROS node."""
        if self._intent is not None:
            self._intent.close()
            self._intent = None
        self.destroy_node()

    def _receive_peer_report(self, report: PeerReport) -> None:
        """Latch verified mismatches without permitting peers to create local intent."""
        if report.task_status == PeerStatus.UNKNOWN:
            return
        sample = report.receipt.sample
        binding = self._peers[sample.aircraft_id]
        self._sector.observe(
            binding.topic,
            SectorReport(
                sample, report.flight_plan_id, report.task_id, _WIRE_TASK[report.task_status]
            ),
            report.receipt.received_at_ns,
        )

    def _receive_vehicle_state(self, state: VehicleState) -> None:
        """Accept a fresh local frame observation with explicit telemetry validity."""
        if state.header.frame_id != self._state_frame:
            return
        source_stamp = state.header.stamp.sec * _NANOSECONDS_PER_SECOND + state.header.stamp.nanosec
        if source_stamp <= self._last_source_stamp:
            return
        self._last_source_stamp = source_stamp
        if state.connection_epoch == 0 or not state.px4_identity_verified:
            self._state = None
            return

        point: GeographicOrigin | None = None
        point_enu_m: tuple[float, float, float] | None = None
        uncertainty_m: tuple[float, float, float] | None = None
        if state.global_position_valid:
            position = state.geographic_position
            try:
                candidate = GeographicOrigin(
                    position.latitude_deg, position.longitude_deg, position.altitude_amsl_m
                )
                point_enu_m = geographic_to_enu(candidate, self._origin)
                point = candidate
            except ValueError:
                pass
            horizontal = state.horizontal_position_uncertainty_m
            vertical = state.vertical_position_uncertainty_m
            if all(math.isfinite(value) and value >= 0.0 for value in (horizontal, vertical)):
                uncertainty_m = (horizontal, horizontal, vertical)

        health: bool | None = None
        is_grounded = False
        if state.status_valid and state.land_state_valid:
            health = (
                not state.failsafe
                and state.position_valid
                and point is not None
                and uncertainty_m is not None
                and all(
                    math.isfinite(value)
                    for value in (state.position.x, state.position.y, state.position.z)
                )
            )
            is_grounded = state.landed and not state.armed

        is_at_landing = False
        if point_enu_m is not None and uncertainty_m is not None:
            landing = self._route.landing_enu_m
            horizontal_distance = math.hypot(
                point_enu_m[0] - landing[0], point_enu_m[1] - landing[1]
            )
            is_at_landing = (
                health is True
                and horizontal_distance + uncertainty_m[0] <= _LANDING_CONFIRMATION_TOLERANCE_M
                and abs(point_enu_m[2] - landing[2]) + uncertainty_m[2]
                <= _LANDING_CONFIRMATION_TOLERANCE_M
            )
        self._state = _VehicleObservation(
            point,
            point_enu_m,
            uncertainty_m,
            health,
            LocalEvidence(state.connection_epoch, monotonic_ns(), is_grounded, is_at_landing),
        )

    def _poll(self) -> None:
        """Process local landing before launch and publish periodic observations."""
        now_ns = monotonic_ns()
        self._report_peer_freshness(now_ns)
        if self._sortie.expire_mission_admission(now_ns):
            self._report_unknown_admission('The public mission admission reply timed out')
        state = self._state
        if state is not None and now_ns - state.evidence.received_at_ns >= _STATE_TIMEOUT_NS:
            state = None
        if self._intent is not None:
            self._apply_ground_intent(self._intent, state)
        self._publish_state(state)

    def _report_unknown_admission(self, reason: str) -> None:
        """Identify a queued Land whose ordering still requires independent recovery."""
        self.get_logger().error(
            f'{reason}. Mission admission is unknown. '
            'Use the independent recovery path while local Land awaits admission evidence.'
        )

    def _report_peer_freshness(self, now_ns: int) -> None:
        """Record receiver-local expiry and rejoin transitions in the sortie log."""
        fresh = {
            aircraft_id
            for aircraft_id in self._peers
            if self._transport.latest(aircraft_id, now_ns) is not None
        }
        for aircraft_id in sorted(self._fresh_peer_ids - fresh):
            self.get_logger().warning(f'Peer observation expired for {aircraft_id}')
        for aircraft_id in sorted(fresh - self._fresh_peer_ids):
            self.get_logger().info(f'Peer observation is current for {aircraft_id}')
        self._fresh_peer_ids = fresh

    def _apply_ground_intent(
        self, intent: GroundIntentDirectory, state: _VehicleObservation | None
    ) -> None:
        """Apply only authorized local markers and persist admission before a ROS send."""
        if intent.requested(GroundIntent.LAND):
            if intent.dispatched(GroundIntent.LAND):
                intent.acknowledge(GroundIntent.LAND)
            else:
                self._sortie.request_land()
        if self._sortie.start_land(is_server_ready=self._land.server_is_ready()):
            if intent.claim(GroundIntent.LAND):
                try:
                    self._land.send_goal_async(Land.Goal()).add_done_callback(self._land_response)
                except RuntimeError as error:
                    self.get_logger().error(f'Local Land request outcome is unknown: {error}')
            intent.acknowledge(GroundIntent.LAND)
        if not intent.requested(GroundIntent.TAKEOFF):
            return
        now_ns = monotonic_ns()
        is_plan_compatible = all(
            (report := self._transport.latest(aircraft_id, now_ns)) is not None
            and report.task_status != PeerStatus.UNKNOWN
            for aircraft_id in self._peers
        )
        try:
            self._sector.local_assignment()
        except SectorPlanError as error:
            self.get_logger().warning(f'Local takeoff blocked: {error}')
            is_plan_compatible = False
        if self._sortie.start_takeoff(
            state.evidence.connection_epoch if state is not None else 0,
            now_ns,
            is_ready=self._is_ready_to_depart(state),
            is_plan_compatible=is_plan_compatible,
            is_server_ready=self._mission.server_is_ready(),
        ) and intent.claim(GroundIntent.TAKEOFF):
            try:
                self._mission.send_goal_async(
                    self._native_goal, feedback_callback=self._mission_feedback
                ).add_done_callback(self._mission_response)
            except RuntimeError as error:
                self.get_logger().error(f'Local mission request outcome is unknown: {error}')
        else:
            self.get_logger().warning('Local takeoff rejected')
        intent.acknowledge(GroundIntent.TAKEOFF)

    def _is_ready_to_depart(self, state: _VehicleObservation | None) -> bool:
        """Require the observed grounded climb and hold position to fit declared reserves."""
        if (
            state is None
            or state.healthy is not True
            or not state.evidence.is_grounded
            or state.position_enu_m is None
            or state.uncertainty_m is None
        ):
            return False
        east_m, north_m, up_m = state.position_enu_m
        takeoff = (east_m, north_m, up_m + self._route.takeoff_climb_m)
        departure, _, hold, _, _ = self._assignment.volumes
        return (
            departure.contains(state.position_enu_m, state.uncertainty_m)
            and departure.contains(takeoff, state.uncertainty_m)
            and hold.contains(takeoff, state.uncertainty_m)
        )

    def _mission_feedback(self, message: ExecuteWaypointMission.FeedbackMessage) -> None:
        """Retain progress verified by the public mission executor."""
        self._sortie.mission_feedback(message.feedback.completed_waypoints)

    def _mission_response(self, pending: Future[ClientGoalHandle]) -> None:
        """Order the mission goal admission ahead of any queued preemptive Land."""
        error = pending.exception()
        if error is not None:
            self.get_logger().error(f'Local mission admission outcome is unknown: {error}')
            return
        goal = pending.result()
        try:
            if self._intent is not None:
                self._intent.record_admission()
        except OSError as error:
            self._report_unknown_admission(
                f'Could not persist the public admission response ({error})'
            )
            return
        self._sortie.mission_response(is_accepted=goal.accepted)
        if goal.accepted:
            goal.get_result_async().add_done_callback(self._mission_result)
        else:
            self.get_logger().warning('Local mission executor rejected the native route')

    def _mission_result(self, pending: Future[ExecuteWaypointMission.Result]) -> None:
        """Require successful action status, result, and subsequently observed landing."""
        error = pending.exception()
        if error is not None:
            self.get_logger().error(f'Local mission result is unknown: {error}')
            self._sortie.mission_result(
                is_success=False, completed_waypoints=0, received_at_ns=monotonic_ns()
            )
            return
        result = pending.result()
        self._sortie.mission_result(
            is_success=(
                result.status == GoalStatus.STATUS_SUCCEEDED
                and result.result.success
                and not result.result.orbit_completed
            ),
            completed_waypoints=result.result.completed_waypoints,
            received_at_ns=monotonic_ns(),
        )

    def _land_response(self, pending: Future[ClientGoalHandle]) -> None:
        """Report local Land admission and observe its outcome without replaying it."""
        error = pending.exception()
        if error is not None:
            self.get_logger().error(f'Local Land admission outcome is unknown: {error}')
            return
        goal = pending.result()
        if goal.accepted:
            goal.get_result_async().add_done_callback(self._land_result)
        else:
            self.get_logger().error('Local mission executor rejected Land')

    def _land_result(self, pending: Future[Land.Result]) -> None:
        """Report an unsuccessful recovery without manufacturing physical evidence."""
        error = pending.exception()
        if error is not None:
            self.get_logger().error(f'Local Land result is unknown: {error}')
            return
        result = pending.result()
        if result.status != GoalStatus.STATUS_SUCCEEDED or not (
            result.result.success and result.result.landed
        ):
            self.get_logger().error(f'Local Land failed: {result.result.message}')

    def _publish_state(self, state: _VehicleObservation | None) -> None:
        """Publish fresh local facts and preserve unknown fields explicitly."""
        status = self._sortie.task_status(
            state.evidence if state is not None else None, monotonic_ns()
        )
        report = PeerStatus(task_status=_WIRE_STATUS[status])
        if status is not TaskStatus.UNKNOWN:
            report.flight_plan_id = self._plan_digest
            report.task_id = self._assignment.task_id
            progress = self._sortie.completed_waypoints
            if progress is not None and status in {TaskStatus.EXECUTING, TaskStatus.COMPLETED}:
                report.route_progress_valid = True
                report.completed_waypoints = progress
        if state is not None:
            if state.position is not None:
                report.position_valid = True
                report.geographic_position = GeographicPosition(
                    latitude_deg=state.position.latitude_deg,
                    longitude_deg=state.position.longitude_deg,
                    altitude_amsl_m=state.position.altitude_amsl_m,
                )
            if state.healthy is not None:
                report.health_valid = True
                report.healthy = state.healthy
        self._transport.publish(report)

    def _geographic_message(self, point: tuple[float, float, float]) -> GeographicPosition:
        """Convert a commissioned shared-ENU destination into WGS84 and AMSL."""
        position = enu_to_geographic(*point, self._origin)
        return GeographicPosition(
            latitude_deg=position.latitude_deg,
            longitude_deg=position.longitude_deg,
            altitude_amsl_m=position.altitude_amsl_m,
        )


def main() -> None:
    """Run serialized local coordination callbacks until ROS shutdown."""
    rclpy.init()
    node: SectorCoordinator | None = None
    try:
        node = SectorCoordinator()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        return
    except (OSError, ValueError) as error:
        message = f'sector coordinator: {error}'
        raise SystemExit(message) from error
    finally:
        if node is not None:
            node.close()
        rclpy.try_shutdown()
