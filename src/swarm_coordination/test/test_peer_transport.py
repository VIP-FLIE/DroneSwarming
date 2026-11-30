"""Exercise peer observation delivery and rejection on a local DDS domain."""

import time
import unittest

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from swarm_interfaces.msg import GeographicPosition, PeerStatus, VehicleState

from swarm_coordination.peer_observations import PeerBinding
from swarm_coordination.peer_status_node import observe_local_vehicle, parse_peer_bindings
from swarm_coordination.peer_transport import PEER_STATUS_QOS, PeerReport, PeerStatusTransport

ALPHA = PeerBinding('/peer_test/alpha', 'uav_alpha', 'alpha_boot')
BRAVO = PeerBinding('/peer_test/bravo', 'uav_bravo', 'bravo_boot')
TIMEOUT_NS = 600_000_000


class PeerTransportTest(unittest.TestCase):
    """Check transport delivery, payload validity, ordering, and expiry."""

    def test_two_peers_reject_invalid_observations_and_expire(self) -> None:
        """Pass reports directly between peers and ignore wrong identity or stale samples."""
        rclpy.init()
        executor = SingleThreadedExecutor()
        alpha_node = Node('alpha', namespace=ALPHA.namespace)
        bravo_node = Node('bravo', namespace=BRAVO.namespace)
        executor.add_node(alpha_node)
        executor.add_node(bravo_node)
        try:
            received: list[PeerReport] = []
            alpha = PeerStatusTransport(
                alpha_node, ALPHA, (BRAVO,), TIMEOUT_NS, on_report=received.append
            )
            bravo = PeerStatusTransport(bravo_node, BRAVO, (ALPHA,), TIMEOUT_NS)
            invalid_source = bravo_node.create_publisher(PeerStatus, BRAVO.topic, PEER_STATUS_QOS)
            deadline = time.monotonic() + 6.0
            while time.monotonic() < deadline:
                alpha.publish(PeerStatus())
                bravo.publish(PeerStatus(health_valid=True, healthy=True))
                executor.spin_once(timeout_sec=0.05)
                executor.spin_once(timeout_sec=0.05)
                seen_bravo = alpha.latest(BRAVO.aircraft_id, time.monotonic_ns())
                if seen_bravo and bravo.latest(ALPHA.aircraft_id, time.monotonic_ns()):
                    break
            else:
                self.fail('Both peers did not observe each other')
            self.assertTrue(seen_bravo.healthy)
            self.assertEqual(received[-1], seen_bravo)
            accepted_count = len(received)

            invalid_reports = (
                PeerStatus(aircraft_id=ALPHA.aircraft_id, boot_id=BRAVO.boot_id, sequence=200),
                PeerStatus(aircraft_id=BRAVO.aircraft_id, boot_id='unbound_boot', sequence=201),
                PeerStatus(
                    aircraft_id=BRAVO.aircraft_id,
                    boot_id=BRAVO.boot_id,
                    sequence=202,
                    position_valid=True,
                    geographic_position=GeographicPosition(latitude_deg=91.0),
                ),
                PeerStatus(
                    aircraft_id=BRAVO.aircraft_id,
                    boot_id=BRAVO.boot_id,
                    sequence=seen_bravo.receipt.sample.sequence,
                ),
            )
            for invalid in invalid_reports:
                invalid_source.publish(invalid)
                executor.spin_once(timeout_sec=0.05)
            expiry_ns = seen_bravo.receipt.received_at_ns + TIMEOUT_NS
            self.assertIsNone(alpha.latest(BRAVO.aircraft_id, expiry_ns))
            self.assertEqual(alpha.latest(BRAVO.aircraft_id, expiry_ns - 1), seen_bravo)
            self.assertEqual(len(received), accepted_count)
        finally:
            executor.shutdown()
            alpha_node.destroy_node()
            bravo_node.destroy_node()
            rclpy.shutdown()

    def test_local_telemetry_withdraws_validity_at_expiry(self) -> None:
        """Use independent validity flags and clear them when local telemetry ages out."""
        state = VehicleState(status_valid=True, failsafe=False, global_position_valid=True)
        current = observe_local_vehicle(state, 42)
        self.assertTrue(current.health_valid)
        self.assertTrue(current.healthy)
        self.assertTrue(current.position_valid)
        self.assertEqual(current.task_status, PeerStatus.UNKNOWN)
        expired = observe_local_vehicle(state, 1_000_000_000)
        self.assertFalse(expired.health_valid)
        self.assertFalse(expired.position_valid)

    def test_startup_bindings_reject_unqualified_values(self) -> None:
        """Reject malformed boot IDs and incomplete peer binding rows."""
        self.assertEqual(parse_peer_bindings('[["/bravo","uav_bravo","boot_1"]]'), (
            PeerBinding('/bravo', 'uav_bravo', 'boot_1'),
        ))
        for invalid in ('{}', '[["/bravo","uav_bravo"]]', '[["/bravo","uav_bravo",""]]'):
            with self.subTest(configuration=invalid), self.assertRaises((TypeError, ValueError)):
                parse_peer_bindings(invalid)


if __name__ == '__main__':
    unittest.main()
