# Copyright 2026 DroneSwarming maintainers.
"""Track one locally admitted native mission and its physical postconditions."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, StrEnum, auto


class TaskStatus(StrEnum):
    """Describe the sortie state available for peer observations."""

    UNKNOWN = 'unknown'
    ACCEPTED = 'accepted'
    EXECUTING = 'executing'
    COMPLETED = 'completed'
    GROUNDED = 'grounded'


class _MissionPhase(Enum):
    """Represent the lifecycle of the one-shot native mission request."""

    IDLE = auto()
    REQUEST_PENDING = auto()
    ADMISSION_UNKNOWN = auto()
    ACTIVE = auto()
    LANDING_CONFIRMATION = auto()
    TERMINAL = auto()
    COMPLETE = auto()


class TakeoffAdmission(Enum):
    """Distinguish durable dispatch and its correlated admission response."""

    UNREQUESTED = auto()
    UNRESOLVED = auto()
    OBSERVED = auto()


_STARTUP_PHASE = {
    TakeoffAdmission.UNREQUESTED: _MissionPhase.IDLE,
    TakeoffAdmission.UNRESOLVED: _MissionPhase.ADMISSION_UNKNOWN,
    TakeoffAdmission.OBSERVED: _MissionPhase.TERMINAL,
}


@dataclass(frozen=True, slots=True)
class LocalEvidence:
    """Hold fresh local physical evidence usable for a sortie transition."""

    connection_epoch: int
    received_at_ns: int
    is_grounded: bool
    is_at_landing: bool


class LocalSortie:
    """Authorize one local mission and prioritize independent local landing."""

    def __init__(
        self,
        expected_waypoints: int,
        *,
        confirmation_timeout_ns: int,
        admission_timeout_ns: int,
        takeoff_admission: TakeoffAdmission,
        has_used_land: bool,
    ) -> None:
        """Reconcile a restarted process as unknown without replaying prior commands."""
        self._expected_waypoints = expected_waypoints
        self._confirmation_timeout_ns = confirmation_timeout_ns
        self._admission_timeout_ns = admission_timeout_ns
        self._phase = _STARTUP_PHASE[takeoff_admission]
        self._land_requested = has_used_land
        self._land_dispatched = has_used_land
        self._connection_epoch = 0
        self._completed_waypoints: int | None = None
        self._finished_at_ns = 0
        self._requested_at_ns = 0

    @property
    def completed_waypoints(self) -> int | None:
        """Expose verified action progress for the current local session."""
        return self._completed_waypoints

    def request_land(self) -> None:
        """Prevent departure and give local landing priority over all task work."""
        self._land_requested = True
        if self._phase is _MissionPhase.LANDING_CONFIRMATION:
            self._phase = _MissionPhase.TERMINAL

    def start_land(self, *, is_server_ready: bool) -> bool:
        """Dispatch landing once after any in-flight mission admission is ordered."""
        if (
            not self._land_requested
            or self._land_dispatched
            or self._phase in {_MissionPhase.REQUEST_PENDING, _MissionPhase.ADMISSION_UNKNOWN}
            or not is_server_ready
        ):
            return False
        self._land_dispatched = True
        return True

    def start_takeoff(
        self,
        connection_epoch: int,
        requested_at_ns: int,
        *,
        is_ready: bool,
        is_plan_compatible: bool,
        is_server_ready: bool,
    ) -> bool:
        """Consume a local launch authorization only when its admission checks pass."""
        if (
            self._phase is not _MissionPhase.IDLE
            or self._land_requested
            or connection_epoch == 0
            or not is_ready
            or not is_plan_compatible
            or not is_server_ready
        ):
            return False
        self._connection_epoch = connection_epoch
        self._requested_at_ns = requested_at_ns
        self._phase = _MissionPhase.REQUEST_PENDING
        return True

    def expire_mission_admission(self, now_ns: int) -> bool:
        """Mark an overdue reply unknown and retain the public Land ordering barrier."""
        if (
            self._phase is _MissionPhase.REQUEST_PENDING
            and now_ns - self._requested_at_ns >= self._admission_timeout_ns
        ):
            self._phase = _MissionPhase.ADMISSION_UNKNOWN
            return True
        return False

    def mission_response(self, *, is_accepted: bool) -> None:
        """Resolve public mission admission while retaining any pending landing."""
        if self._phase in {_MissionPhase.REQUEST_PENDING, _MissionPhase.ADMISSION_UNKNOWN}:
            self._phase = _MissionPhase.ACTIVE if is_accepted else _MissionPhase.TERMINAL

    def mission_feedback(self, completed_waypoints: int) -> None:
        """Record only ordered, bounded native waypoint counts."""
        if self._phase is not _MissionPhase.ACTIVE or self._land_requested:
            return
        if (self._completed_waypoints or 0) <= completed_waypoints <= self._expected_waypoints:
            self._completed_waypoints = completed_waypoints

    def mission_result(
        self, *, is_success: bool, completed_waypoints: int, received_at_ns: int
    ) -> None:
        """Require verified route progress before awaiting an independent touchdown sample."""
        if self._phase is not _MissionPhase.ACTIVE:
            return
        if (
            not self._land_requested
            and is_success
            and completed_waypoints == self._expected_waypoints
        ):
            self._completed_waypoints = completed_waypoints
            self._finished_at_ns = received_at_ns
            self._phase = _MissionPhase.LANDING_CONFIRMATION
        else:
            self._phase = _MissionPhase.TERMINAL

    def task_status(self, evidence: LocalEvidence | None, now_ns: int) -> TaskStatus:
        """Advance completion on fresh, same-epoch physical evidence after the result."""
        self._confirm_physical_landing(evidence, now_ns)
        if evidence is None:
            return TaskStatus.UNKNOWN
        if self._phase is _MissionPhase.COMPLETE:
            return (
                TaskStatus.COMPLETED
                if evidence.connection_epoch == self._connection_epoch
                else TaskStatus.UNKNOWN
            )
        if self._phase in {_MissionPhase.REQUEST_PENDING, _MissionPhase.ADMISSION_UNKNOWN}:
            return (
                TaskStatus.ACCEPTED
                if self._phase is _MissionPhase.REQUEST_PENDING
                else TaskStatus.UNKNOWN
            )
        if self._land_requested:
            return TaskStatus.GROUNDED if evidence.is_grounded else TaskStatus.UNKNOWN
        if self._phase in {_MissionPhase.ACTIVE, _MissionPhase.LANDING_CONFIRMATION}:
            return (
                TaskStatus.EXECUTING
                if evidence.connection_epoch == self._connection_epoch
                else TaskStatus.UNKNOWN
            )
        return TaskStatus.GROUNDED if evidence.is_grounded else TaskStatus.UNKNOWN

    def _confirm_physical_landing(self, evidence: LocalEvidence | None, now_ns: int) -> None:
        """Require a new same-epoch landing observation within the confirmation window."""
        if self._phase is not _MissionPhase.LANDING_CONFIRMATION:
            return
        if now_ns - self._finished_at_ns >= self._confirmation_timeout_ns:
            self._phase = _MissionPhase.TERMINAL
        elif evidence is not None:
            if evidence.connection_epoch != self._connection_epoch:
                self._phase = _MissionPhase.TERMINAL
            elif (
                evidence.received_at_ns > self._finished_at_ns
                and evidence.is_grounded
                and evidence.is_at_landing
            ):
                self._phase = _MissionPhase.COMPLETE
