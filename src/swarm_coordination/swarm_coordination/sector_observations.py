# Copyright 2026 DroneSwarming maintainers.
"""Track synthetic task observations without changing preassigned reservations."""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from enum import StrEnum
from typing import TYPE_CHECKING

from swarm_coordination.peer_observations import PeerObservationWindow, PeerSequence
from swarm_coordination.sector_plan import SectorPlanError, load_sector_plan

if TYPE_CHECKING:
    from collections.abc import Mapping
    from pathlib import Path

    from swarm_geometry.geography import GeographicOrigin

    from swarm_coordination.sector_plan import SectorAssignment

_ROS_NAMESPACE = re.compile(r'(/[A-Za-z_][A-Za-z0-9_]*)+')


class TaskStatus(StrEnum):
    """Describe the peer's reported synthetic task state."""

    UNKNOWN = 'unknown'
    ACCEPTED = 'accepted'
    EXECUTING = 'executing'
    COMPLETED = 'completed'
    GROUNDED = 'grounded'


@dataclass(frozen=True, slots=True)
class SectorReport:
    """Carry a peer's plan digest, task identity, and reported task status."""

    identity: PeerSequence
    plan_sha256: str
    task_id: str
    status: TaskStatus


@dataclass(slots=True)
class _PeerState:
    """Keep receiver-local binding, freshness, and unresolved plan evidence together."""

    namespace: str
    task_id: str
    boot_id: str | None = None
    last_event_at_ns: int = -1
    window: PeerObservationWindow | None = None
    status: TaskStatus | None = None
    mismatch: str | None = None
    retired_boots: set[str] = field(default_factory=set)


class SyntheticSectorReceiver:
    """Check simulated local assignment and receive reports from the configured peers."""

    def __init__(
        self,
        plan_path: Path,
        *,
        approved_sha256: str,
        local_aircraft_id: str,
        namespaces_by_aircraft: Mapping[str, str],
        timeout_ns: int,
    ) -> None:
        """Cross-check the complete plan and locally configured identity bindings."""
        self._plan = load_sector_plan(plan_path, approved_sha256=approved_sha256)
        assignments = {assignment.aircraft_id: assignment for assignment in self._plan.assignments}
        if assignments.keys() != namespaces_by_aircraft.keys():
            message = 'sector plan aircraft do not match the configured identity set'
            raise SectorPlanError(message)
        if local_aircraft_id not in assignments:
            message = f'no sector assignment for local aircraft {local_aircraft_id}'
            raise SectorPlanError(message)
        namespaces = tuple(namespaces_by_aircraft.values())
        if any(
            not isinstance(namespace, str) or not _ROS_NAMESPACE.fullmatch(namespace)
            for namespace in namespaces
        ) or len(namespaces) != len(set(namespaces)):
            message = 'aircraft must have distinct absolute namespaces'
            raise SectorPlanError(message)
        if not _is_local_timestamp(timeout_ns) or timeout_ns == 0:
            message = 'peer timeout must be a positive integer in nanoseconds'
            raise SectorPlanError(message)
        self._local_assignment = assignments[local_aircraft_id]
        self._timeout_ns = timeout_ns
        self._peers = {
            aircraft_id: _PeerState(namespaces_by_aircraft[aircraft_id], assignment.task_id)
            for aircraft_id, assignment in assignments.items()
            if aircraft_id != local_aircraft_id
        }

    @property
    def reservations(self) -> tuple[SectorAssignment, ...]:
        """Return every preassigned reservation for the duration of the simulated sortie."""
        return self._plan.assignments

    @property
    def site_origin(self) -> GeographicOrigin:
        """Return the fixed origin of every phase reserve."""
        return self._plan.site_origin

    def local_assignment(self) -> SectorAssignment:
        """Return the local assignment if compatible peer evidence has resolved any mismatch."""
        for aircraft_id, peer in self._peers.items():
            if peer.mismatch is not None:
                message = f'{aircraft_id}: {peer.mismatch}'
                raise SectorPlanError(message)
        return self._local_assignment

    def bind_verified_session(
        self, aircraft_id: str, namespace: str, boot_id: str, verified_at_ns: int
    ) -> bool:
        """Apply caller-verified local binding evidence without reviving a retired session."""
        peer = self._peers.get(aircraft_id)
        if (
            peer is None
            or namespace != peer.namespace
            or not isinstance(boot_id, str)
            or not boot_id
            or not _is_local_timestamp(verified_at_ns)
            or verified_at_ns < peer.last_event_at_ns
            or boot_id in peer.retired_boots
        ):
            return False
        if boot_id == peer.boot_id:
            peer.last_event_at_ns = verified_at_ns
            return True
        if verified_at_ns == peer.last_event_at_ns:
            return False
        window = PeerObservationWindow(namespace, aircraft_id, boot_id, self._timeout_ns)
        if peer.boot_id is not None:
            peer.retired_boots.add(peer.boot_id)
        peer.boot_id = boot_id
        peer.last_event_at_ns = verified_at_ns
        peer.window = window
        peer.status = None
        return True

    def observe(self, topic: str, report: SectorReport, received_at_ns: int) -> bool:
        """Accept an ordered report and record any conflicting plan or task identity."""
        peer = self._peers.get(report.identity.aircraft_id)
        if (
            peer is None
            or peer.window is None
            or not _is_local_timestamp(received_at_ns)
            or received_at_ns < peer.last_event_at_ns
            or not isinstance(report.status, TaskStatus)
            or not peer.window.observe(topic, report.identity, received_at_ns)
        ):
            return False
        peer.last_event_at_ns = received_at_ns
        if report.plan_sha256 != self._plan.sha256:
            peer.mismatch = 'peer plan digest mismatch'
        elif report.task_id != peer.task_id:
            peer.mismatch = 'peer task ID mismatch'
        else:
            peer.mismatch = None
        peer.status = report.status if peer.mismatch is None else None
        return True

    def peer_status(self, aircraft_id: str, now_ns: int) -> TaskStatus | None:
        """Return a fresh compatible observation or unknown."""
        peer = self._peers.get(aircraft_id)
        if (
            peer is None
            or peer.window is None
            or not _is_local_timestamp(now_ns)
            or peer.window.latest(now_ns) is None
        ):
            return None
        return peer.status


def _is_local_timestamp(value: int) -> bool:
    """Reject negative values and non-integer values on the receiver clock."""
    return type(value) is int and value >= 0
