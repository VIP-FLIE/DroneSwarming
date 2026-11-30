"""Exercise peer order and expiry with socket-free synthetic observations."""

import unittest

from swarm_coordination.peer_observations import PeerObservationWindow, PeerSequence

TIMEOUT_NS = 100
ALPHA_NAMESPACE = '/fleet_sim/alpha'
ALPHA_TOPIC = f'{ALPHA_NAMESPACE}/peer_status'
BRAVO_NAMESPACE = '/fleet_sim/bravo'
BRAVO_TOPIC = f'{BRAVO_NAMESPACE}/peer_status'


class PeerObservationsTest(unittest.TestCase):
    """Verify namespace, boot session, and receiver-local sample expiry."""

    def test_topic_identity_and_session_are_all_required(self) -> None:
        """Reject crossed local routes and mismatched sample identities."""
        alpha = PeerObservationWindow(ALPHA_NAMESPACE, 'uav_alpha', 'alpha-boot', TIMEOUT_NS)
        bravo = PeerObservationWindow(BRAVO_NAMESPACE, 'uav_bravo', 'bravo-boot', TIMEOUT_NS)
        alpha_sample = PeerSequence('uav_alpha', 'alpha-boot', 1)
        bravo_sample = PeerSequence('uav_bravo', 'bravo-boot', 1)

        self.assertFalse(alpha.observe(BRAVO_TOPIC, alpha_sample, received_at_ns=1))
        self.assertFalse(alpha.observe(ALPHA_TOPIC, bravo_sample, received_at_ns=2))
        self.assertFalse(
            alpha.observe(ALPHA_TOPIC, PeerSequence('uav_alpha', 'other-boot', 1), received_at_ns=3)
        )
        self.assertIsNone(alpha.latest(now_ns=3))
        self.assertTrue(alpha.observe(ALPHA_TOPIC, alpha_sample, received_at_ns=4))
        self.assertTrue(bravo.observe(BRAVO_TOPIC, bravo_sample, received_at_ns=5))
        self.assertEqual(alpha.latest(now_ns=5), alpha_sample)
        self.assertEqual(bravo.latest(now_ns=5), bravo_sample)

    def test_duplicates_and_old_samples_do_not_extend_freshness(self) -> None:
        """Keep the receive-time deadline when an earlier or repeated sample arrives."""
        alpha = PeerObservationWindow(ALPHA_NAMESPACE, 'uav_alpha', 'alpha-boot', TIMEOUT_NS)
        sample = PeerSequence('uav_alpha', 'alpha-boot', 3)
        older_sample = PeerSequence('uav_alpha', 'alpha-boot', 2)
        self.assertTrue(alpha.observe(ALPHA_TOPIC, sample, received_at_ns=1_000))
        self.assertFalse(alpha.observe(ALPHA_TOPIC, sample, received_at_ns=1_098))
        self.assertFalse(alpha.observe(ALPHA_TOPIC, older_sample, received_at_ns=1_099))
        self.assertEqual(alpha.latest(now_ns=1_099), sample)
        self.assertIsNone(alpha.latest(now_ns=1_100))
        self.assertFalse(alpha.observe(ALPHA_TOPIC, sample, received_at_ns=1_101))
        self.assertIsNone(alpha.latest(now_ns=1_101))

        newer_sample = PeerSequence('uav_alpha', 'alpha-boot', 4)
        self.assertTrue(alpha.observe(ALPHA_TOPIC, newer_sample, received_at_ns=1_102))
        self.assertEqual(alpha.latest(now_ns=1_102), newer_sample)

    def test_expiry_does_not_admit_a_new_boot(self) -> None:
        """Require a separate local binding before accepting a new session."""
        alpha = PeerObservationWindow(ALPHA_NAMESPACE, 'uav_alpha', 'alpha-boot', TIMEOUT_NS)
        old_sample = PeerSequence('uav_alpha', 'alpha-boot', 7)
        self.assertTrue(alpha.observe(ALPHA_TOPIC, old_sample, received_at_ns=1))
        rebooted_sample = PeerSequence('uav_alpha', 'alpha-reboot', 0)
        self.assertFalse(alpha.observe(ALPHA_TOPIC, rebooted_sample, received_at_ns=101))
        self.assertIsNone(alpha.latest(now_ns=101))

        rebound_alpha = PeerObservationWindow(
            ALPHA_NAMESPACE, 'uav_alpha', 'alpha-reboot', TIMEOUT_NS
        )
        self.assertFalse(rebound_alpha.observe(ALPHA_TOPIC, old_sample, received_at_ns=102))
        self.assertTrue(rebound_alpha.observe(ALPHA_TOPIC, rebooted_sample, received_at_ns=103))
        self.assertEqual(rebound_alpha.latest(now_ns=103), rebooted_sample)

    def test_rejects_invalid_counter_and_backwards_arrival(self) -> None:
        """Keep the previous sample when its replacement has an invalid counter or arrival."""
        alpha = PeerObservationWindow(ALPHA_NAMESPACE, 'uav_alpha', 'alpha-boot', TIMEOUT_NS)
        sample = PeerSequence('uav_alpha', 'alpha-boot', 0)
        self.assertTrue(alpha.observe(ALPHA_TOPIC, sample, received_at_ns=100))
        for sequence in (True, -1, 1 << 64):
            with self.subTest(sequence=sequence):
                invalid = PeerSequence('uav_alpha', 'alpha-boot', sequence)
                self.assertFalse(alpha.observe(ALPHA_TOPIC, invalid, received_at_ns=110))
        newer_sample = PeerSequence('uav_alpha', 'alpha-boot', 1)
        self.assertFalse(alpha.observe(ALPHA_TOPIC, newer_sample, received_at_ns=99))
        self.assertEqual(alpha.latest(now_ns=110), sample)


if __name__ == '__main__':
    unittest.main()
