"""Publish local vehicle observations and receive configured peer reports."""

from __future__ import annotations

import json
from time import monotonic_ns

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from swarm_interfaces.msg import PeerStatus, VehicleState

from swarm_coordination.peer_observations import PeerBinding
from swarm_coordination.peer_transport import (
    PEER_STATUS_QOS,
    PeerStatusTransport,
    is_valid_geographic_position,
)

_PUBLISH_PERIOD_SEC = 0.25
_LOCAL_STATE_TIMEOUT_NS = 1_000_000_000
_PEER_STATUS_TIMEOUT_NS = 1_000_000_000


def parse_peer_bindings(configuration: str) -> tuple[PeerBinding, ...]:
    """Decode the startup list of exact peer session bindings."""
    bindings: object = json.loads(configuration)
    if not isinstance(bindings, list):
        message = 'peer_bindings must be a JSON list of namespace, aircraft and boot IDs'
        raise TypeError(message)
    peers: list[PeerBinding] = []
    for binding in bindings:
        match binding:
            case [str(namespace), str(aircraft_id), str(boot_id)]:
                peers.append(PeerBinding(namespace, aircraft_id, boot_id))
            case _:
                message = 'each peer binding must have three strings'
                raise ValueError(message)
    return tuple(peers)


def observe_local_vehicle(state: VehicleState | None, age_ns: int) -> PeerStatus:
    """Produce a periodic observation from current local telemetry."""
    message = PeerStatus()
    if state is not None and 0 <= age_ns < _LOCAL_STATE_TIMEOUT_NS:
        position = state.geographic_position
        if state.global_position_valid and is_valid_geographic_position(position):
            message.position_valid = True
            message.geographic_position = position
        message.health_valid = state.status_valid
        message.healthy = state.status_valid and not state.failsafe
    return message


class PeerStatusNode(Node):
    """Own the local observation publisher and its configured peer subscriptions."""

    def __init__(self) -> None:
        """Configure startup identity and listen to the local vehicle telemetry stream."""
        super().__init__('peer_status')
        startup_only = ParameterDescriptor(read_only=True)
        aircraft_id = self.declare_parameter('aircraft_id', '', startup_only).get_parameter_value()
        boot_id = self.declare_parameter('boot_id', '', startup_only).get_parameter_value()
        peers = self.declare_parameter('peer_bindings', '[]', startup_only).get_parameter_value()
        local = PeerBinding(self.get_namespace(), aircraft_id.string_value, boot_id.string_value)
        self._peers = parse_peer_bindings(peers.string_value)
        self._transport = PeerStatusTransport(self, local, self._peers, _PEER_STATUS_TIMEOUT_NS)
        self._local_state: VehicleState | None = None
        self._received_at_ns = 0
        self._fresh_peers: set[str] = set()
        self.create_subscription(VehicleState, 'vehicle_state', self._update_state, PEER_STATUS_QOS)
        self.create_timer(_PUBLISH_PERIOD_SEC, self._publish_status)

    def _update_state(self, state: VehicleState) -> None:
        """Remember local telemetry together with its monotonic arrival time."""
        self._local_state = state
        self._received_at_ns = monotonic_ns()

    def _publish_status(self) -> None:
        """Publish the latest local state and report changes in peer freshness."""
        now_ns = monotonic_ns()
        self._transport.publish(
            observe_local_vehicle(self._local_state, now_ns - self._received_at_ns)
        )
        fresh = {
            peer.aircraft_id
            for peer in self._peers
            if self._transport.latest(peer.aircraft_id, now_ns) is not None
        }
        for aircraft_id in sorted(fresh - self._fresh_peers):
            self.get_logger().info(f'Peer observation is current for {aircraft_id}')
        for aircraft_id in sorted(self._fresh_peers - fresh):
            self.get_logger().warning(f'Peer observation expired for {aircraft_id}')
        self._fresh_peers = fresh


def main() -> None:
    """Run one receiver and publisher with a single ROS callback owner."""
    rclpy.init()
    node = PeerStatusNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
