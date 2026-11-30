"""Track ordered peer observations against a fixed local session binding."""

from dataclasses import dataclass

_MAX_SEQUENCE = (1 << 64) - 1


@dataclass(frozen=True, slots=True)
class PeerSequence:
    """Identify a sample by aircraft, boot session, and monotonic sequence."""

    aircraft_id: str
    boot_id: str
    sequence: int


class PeerObservationWindow:
    """Accept increasing samples for one source and expire them on the receiver clock."""

    def __init__(self, namespace: str, aircraft_id: str, boot_id: str, timeout_ns: int) -> None:
        """Bind a manifest namespace and aircraft ID to one locally verified boot ID."""
        has_absolute_namespace = namespace.startswith('/') and not namespace.endswith('/')
        if not has_absolute_namespace or not aircraft_id or not boot_id:
            message = 'an absolute namespace, aircraft ID, and boot ID are required'
            raise ValueError(message)
        if isinstance(timeout_ns, bool) or not isinstance(timeout_ns, int) or timeout_ns <= 0:
            message = 'peer timeout must be a positive integer in nanoseconds'
            raise ValueError(message)
        self._topic = f'{namespace}/peer_status'
        self._aircraft_id = aircraft_id
        self._boot_id = boot_id
        self._timeout_ns = timeout_ns
        self._last_sample: PeerSequence | None = None
        self._received_at_ns = 0

    def observe(self, topic: str, sample: PeerSequence, received_at_ns: int) -> bool:
        """Accept a matching sample once and remember its local monotonic arrival."""
        if (
            topic != self._topic
            or sample.aircraft_id != self._aircraft_id
            or sample.boot_id != self._boot_id
            or isinstance(sample.sequence, bool)
            or not isinstance(sample.sequence, int)
            or not 0 <= sample.sequence <= _MAX_SEQUENCE
            or received_at_ns < self._received_at_ns
            or (self._last_sample is not None and sample.sequence <= self._last_sample.sequence)
        ):
            return False
        self._last_sample = sample
        self._received_at_ns = received_at_ns
        return True

    def latest(self, now_ns: int) -> PeerSequence | None:
        """Return an accepted sample while its age is below the configured timeout."""
        if 0 <= now_ns - self._received_at_ns < self._timeout_ns:
            return self._last_sample
        return None
