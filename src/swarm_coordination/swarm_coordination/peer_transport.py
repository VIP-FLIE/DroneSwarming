"""Publish and receive fixed-session peer observations on the ROS graph."""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from functools import partial
from time import monotonic_ns
from typing import TYPE_CHECKING

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from swarm_interfaces.msg import PeerStatus

from swarm_coordination.peer_observations import (
    PeerBinding,
    PeerReceipt,
    PeerSequence,
    check_peer_sequence,
    is_peer_identifier,
    is_peer_receipt_fresh,
)

if TYPE_CHECKING:
    from collections.abc import Callable

    from rclpy.node import Node
    from swarm_interfaces.msg import GeographicPosition

PEER_STATUS_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)
_PLAN_DIGEST = re.compile(r'[0-9a-f]{64}')
_TASK_STATUSES = {
    PeerStatus.ACCEPTED,
    PeerStatus.EXECUTING,
    PeerStatus.COMPLETED,
    PeerStatus.GROUNDED,
}
_MAX_LATITUDE_DEG = 90.0
_MAX_LONGITUDE_DEG = 180.0


@dataclass(frozen=True, slots=True)
class PeerReport:
    """Carry an accepted peer observation and its receiver-local arrival."""

    receipt: PeerReceipt
    flight_plan_id: str
    task_id: str
    task_status: int
    geographic_position: tuple[float, float, float] | None
    healthy: bool | None
    completed_waypoints: int | None


def is_valid_geographic_position(point: GeographicPosition) -> bool:
    """Check the WGS84 degree ranges and finite AMSL altitude."""
    return (
        -_MAX_LATITUDE_DEG <= point.latitude_deg <= _MAX_LATITUDE_DEG
        and -_MAX_LONGITUDE_DEG <= point.longitude_deg <= _MAX_LONGITUDE_DEG
        and math.isfinite(point.altitude_amsl_m)
    )


def decode_peer_report(message: PeerStatus, receipt: PeerReceipt) -> PeerReport | None:
    """Validate task and geographic fields and copy the usable payload."""
    if message.task_status == PeerStatus.UNKNOWN:
        if message.task_id or message.flight_plan_id or message.route_progress_valid:
            return None
    elif (
        message.task_status not in _TASK_STATUSES
        or not _PLAN_DIGEST.fullmatch(message.flight_plan_id)
        or not is_peer_identifier(message.task_id)
    ):
        return None

    position = None
    if message.position_valid:
        point = message.geographic_position
        if not is_valid_geographic_position(point):
            return None
        position = (point.latitude_deg, point.longitude_deg, point.altitude_amsl_m)
    return PeerReport(
        receipt,
        message.flight_plan_id,
        message.task_id,
        message.task_status,
        position,
        message.healthy if message.health_valid else None,
        message.completed_waypoints if message.route_progress_valid else None,
    )


class PeerStatusTransport:
    """Own ROS endpoints and accepted reports for explicitly bound peer sessions."""

    def __init__(
        self,
        node: Node,
        local: PeerBinding,
        peers: tuple[PeerBinding, ...],
        timeout_ns: int,
        *,
        on_report: Callable[[PeerReport], None] | None = None,
    ) -> None:
        """Configure exact subscriptions and publish only within the local namespace."""
        bindings = (local, *peers)
        if (
            local.namespace != node.get_namespace()
            or len({binding.namespace for binding in bindings}) != len(bindings)
            or len({binding.aircraft_id for binding in bindings}) != len(bindings)
            or len({binding.boot_id for binding in bindings}) != len(bindings)
            or type(timeout_ns) is not int
            or timeout_ns <= 0
        ):
            message = 'peer transport requires a local namespace and distinct, valid bindings'
            raise ValueError(message)
        self._local = local
        self._timeout_ns = timeout_ns
        self._on_report = on_report
        self._reports: dict[str, PeerReport] = {}
        self._sequence = 0
        self._publisher = node.create_publisher(PeerStatus, 'peer_status', PEER_STATUS_QOS)
        for binding in peers:
            node.create_subscription(
                PeerStatus, binding.topic, partial(self._receive, binding), PEER_STATUS_QOS
            )

    def publish(self, message: PeerStatus) -> None:
        """Assign the local identity and next sequence to one outbound observation."""
        sample = PeerSequence(self._local.aircraft_id, self._local.boot_id, self._sequence)
        receipt = check_peer_sequence(self._local, None, self._local.topic, sample, monotonic_ns())
        if receipt is None or decode_peer_report(message, receipt) is None:
            error = 'invalid outbound peer observation or exhausted sequence range'
            raise ValueError(error)
        message.aircraft_id = sample.aircraft_id
        message.boot_id = sample.boot_id
        message.sequence = sample.sequence
        self._sequence += 1
        self._publisher.publish(message)

    def latest(self, aircraft_id: str, now_ns: int) -> PeerReport | None:
        """Return a current report or unknown for the configured aircraft."""
        report = self._reports.get(aircraft_id)
        if report is not None and is_peer_receipt_fresh(report.receipt, now_ns, self._timeout_ns):
            return report
        return None

    def _receive(self, binding: PeerBinding, message: PeerStatus) -> None:
        """Commit a new report only after validating its identity, order, and payload."""
        received_at_ns = monotonic_ns()
        previous = self._reports.get(binding.aircraft_id)
        sample = PeerSequence(message.aircraft_id, message.boot_id, message.sequence)
        receipt = check_peer_sequence(
            binding,
            previous.receipt if previous is not None else None,
            binding.topic,
            sample,
            received_at_ns,
        )
        if receipt is not None:
            report = decode_peer_report(message, receipt)
            if report is not None:
                self._reports[binding.aircraft_id] = report
                if self._on_report is not None:
                    self._on_report(report)
