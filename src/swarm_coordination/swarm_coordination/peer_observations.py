"""Track ordered peer observations against a fixed local session binding."""

import re
from dataclasses import dataclass

_MAX_SEQUENCE = (1 << 64) - 1
_MAX_IDENTIFIER_LENGTH = 64
_IDENTIFIER = re.compile(r'[A-Za-z0-9_.-]+')
_NAMESPACE = re.compile(r'(/[A-Za-z_][A-Za-z0-9_]*)+')


def is_peer_identifier(value: str) -> bool:
    """Check the bounded identifier syntax used in peer status messages."""
    return (
        isinstance(value, str)
        and len(value) <= _MAX_IDENTIFIER_LENGTH
        and _IDENTIFIER.fullmatch(value) is not None
    )


@dataclass(frozen=True, slots=True)
class PeerBinding:
    """Bind a commissioned aircraft and boot session to its exact status topic."""

    namespace: str
    aircraft_id: str
    boot_id: str

    def __post_init__(self) -> None:
        """Reject invalid or unbounded commissioned identity fields."""
        if (
            not _NAMESPACE.fullmatch(self.namespace)
            or not is_peer_identifier(self.aircraft_id)
            or not is_peer_identifier(self.boot_id)
        ):
            message = 'invalid peer namespace, aircraft ID, or boot ID'
            raise ValueError(message)

    @property
    def topic(self) -> str:
        """Return the absolute status topic assigned to the peer."""
        return f'{self.namespace}/peer_status'


@dataclass(frozen=True, slots=True)
class PeerSequence:
    """Identify a sample by aircraft, boot session, and monotonic sequence."""

    aircraft_id: str
    boot_id: str
    sequence: int


@dataclass(frozen=True, slots=True)
class PeerReceipt:
    """Carry an accepted sequence with its arrival on the receiver clock."""

    sample: PeerSequence
    received_at_ns: int


def check_peer_sequence(
    binding: PeerBinding,
    previous: PeerReceipt | None,
    topic: str,
    sample: PeerSequence,
    received_at_ns: int,
) -> PeerReceipt | None:
    """Propose a receipt for a matching, increasing sample received in local order."""
    if (
        topic != binding.topic
        or sample.aircraft_id != binding.aircraft_id
        or sample.boot_id != binding.boot_id
        or type(sample.sequence) is not int
        or not 0 <= sample.sequence <= _MAX_SEQUENCE
        or type(received_at_ns) is not int
        or received_at_ns < 0
        or (
            previous is not None
            and (
                sample.sequence <= previous.sample.sequence
                or received_at_ns < previous.received_at_ns
            )
        )
    ):
        return None
    return PeerReceipt(sample, received_at_ns)


def is_peer_receipt_fresh(receipt: PeerReceipt, now_ns: int, timeout_ns: int) -> bool:
    """Use only the receiver clock to determine whether the observation has expired."""
    return type(now_ns) is int and 0 <= now_ns - receipt.received_at_ns < timeout_ns


class PeerObservationWindow:
    """Accept increasing samples for one source and expire them on the receiver clock."""

    def __init__(self, namespace: str, aircraft_id: str, boot_id: str, timeout_ns: int) -> None:
        """Bind a manifest namespace and aircraft ID to one locally verified boot ID."""
        if isinstance(timeout_ns, bool) or not isinstance(timeout_ns, int) or timeout_ns <= 0:
            message = 'peer timeout must be a positive integer in nanoseconds'
            raise ValueError(message)
        self._binding = PeerBinding(namespace, aircraft_id, boot_id)
        self._timeout_ns = timeout_ns
        self._receipt: PeerReceipt | None = None

    def observe(self, topic: str, sample: PeerSequence, received_at_ns: int) -> bool:
        """Accept a matching sample once and remember its local monotonic arrival."""
        receipt = check_peer_sequence(self._binding, self._receipt, topic, sample, received_at_ns)
        if receipt is None:
            return False
        self._receipt = receipt
        return True

    def latest(self, now_ns: int) -> PeerSequence | None:
        """Return an accepted sample while its age is below the configured timeout."""
        if self._receipt is not None and is_peer_receipt_fresh(
            self._receipt, now_ns, self._timeout_ns
        ):
            return self._receipt.sample
        return None
