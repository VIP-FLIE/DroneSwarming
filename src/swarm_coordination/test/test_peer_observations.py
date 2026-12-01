"""Exercise the transport's peer order and expiry rules without ROS."""

import unittest

from swarm_coordination.peer_observations import (
    PeerBinding,
    PeerReceipt,
    PeerSequence,
    check_peer_sequence,
    is_peer_receipt_fresh,
)

TIMEOUT_NS = 100
ALPHA = PeerBinding('/fleet_sim/alpha', 'uav_alpha', 'alpha-boot')
BRAVO = PeerBinding('/fleet_sim/bravo', 'uav_bravo', 'bravo-boot')


class PeerObservationsTest(unittest.TestCase):
    """Verify namespace, boot session, and receiver-local sample expiry."""

    def test_topic_identity_and_session_are_all_required(self) -> None:
        """Reject a report that disagrees with any part of the binding."""
        sample = PeerSequence(ALPHA.aircraft_id, ALPHA.boot_id, 1)
        self.assertIsNone(check_peer_sequence(ALPHA, None, BRAVO.topic, sample, 1))
        self.assertIsNone(check_peer_sequence(BRAVO, None, BRAVO.topic, sample, 2))
        self.assertEqual(
            check_peer_sequence(ALPHA, None, ALPHA.topic, sample, 3), PeerReceipt(sample, 3)
        )

    def test_duplicates_and_old_samples_do_not_extend_freshness(self) -> None:
        """Keep the original receipt until a newer sequence arrives."""
        sample = PeerSequence(ALPHA.aircraft_id, ALPHA.boot_id, 3)
        receipt = PeerReceipt(sample, 1_000)
        older_sample = PeerSequence(ALPHA.aircraft_id, ALPHA.boot_id, 2)
        self.assertIsNone(check_peer_sequence(ALPHA, receipt, ALPHA.topic, sample, 1_099))
        self.assertIsNone(check_peer_sequence(ALPHA, receipt, ALPHA.topic, older_sample, 1_099))
        self.assertTrue(is_peer_receipt_fresh(receipt, 1_099, TIMEOUT_NS))
        self.assertFalse(is_peer_receipt_fresh(receipt, 1_100, TIMEOUT_NS))
        self.assertIsNone(check_peer_sequence(ALPHA, receipt, ALPHA.topic, sample, 1_101))

        newer_sample = PeerSequence(ALPHA.aircraft_id, ALPHA.boot_id, 4)
        self.assertEqual(
            check_peer_sequence(ALPHA, receipt, ALPHA.topic, newer_sample, 1_102),
            PeerReceipt(newer_sample, 1_102),
        )

    def test_expiry_does_not_admit_a_new_boot(self) -> None:
        """Require a separate commissioned binding before accepting a new boot."""
        sample = PeerSequence(ALPHA.aircraft_id, ALPHA.boot_id, 7)
        receipt = PeerReceipt(sample, 1)
        rebound = PeerBinding(ALPHA.namespace, ALPHA.aircraft_id, 'alpha-reboot')
        rebooted = PeerSequence(rebound.aircraft_id, rebound.boot_id, 0)
        self.assertFalse(is_peer_receipt_fresh(receipt, 101, TIMEOUT_NS))
        self.assertIsNone(check_peer_sequence(ALPHA, receipt, ALPHA.topic, rebooted, 101))
        self.assertIsNone(check_peer_sequence(rebound, None, rebound.topic, sample, 102))
        self.assertEqual(
            check_peer_sequence(rebound, None, rebound.topic, rebooted, 103),
            PeerReceipt(rebooted, 103),
        )

    def test_rejects_invalid_counter_and_backwards_arrival(self) -> None:
        """Keep the previous sample when a replacement has an invalid counter or arrival."""
        receipt = PeerReceipt(PeerSequence(ALPHA.aircraft_id, ALPHA.boot_id, 0), 100)
        for sequence in (True, -1, 1 << 64):
            with self.subTest(sequence=sequence):
                invalid = PeerSequence(ALPHA.aircraft_id, ALPHA.boot_id, sequence)
                self.assertIsNone(check_peer_sequence(ALPHA, receipt, ALPHA.topic, invalid, 110))
        newer_sample = PeerSequence(ALPHA.aircraft_id, ALPHA.boot_id, 1)
        self.assertIsNone(check_peer_sequence(ALPHA, receipt, ALPHA.topic, newer_sample, 99))
        self.assertFalse(is_peer_receipt_fresh(receipt, 99, TIMEOUT_NS))


if __name__ == '__main__':
    unittest.main()
