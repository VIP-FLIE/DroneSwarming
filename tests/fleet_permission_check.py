"""Verify least-privilege fleet ROS permissions with isolated mock participants."""

from __future__ import annotations

import argparse
import os
import subprocess
import tempfile
from pathlib import Path
from time import monotonic
from typing import TYPE_CHECKING

from px4_msgs.msg import VehicleCommand, VehicleStatus
from rclpy.action import ActionClient, ActionServer
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from swarm_interfaces.action import Land
from swarm_interfaces.msg import PeerStatus

if TYPE_CHECKING:
    from rclpy.action.server import ServerGoalHandle

_PUBLIC_LAND = '/fleet_sim/alpha/mission_execution/land'
_PRIVATE_COMMAND = '/fleet_sim_px4/alpha/fmu/in/vehicle_command'
_PEER_STATUS = '/fleet_sim/bravo/peer_status'
_PX4_STATUS = '/fleet_sim_px4/alpha/fmu/out/vehicle_status_v1'
_PROBE_ENCLAVE = '/fleet_agent_probe'
_ALPHA_SYSTEM_ID = 2


def complete_mock_landing(handle: ServerGoalHandle[Land.Goal, Land.Result, Land.Feedback]) -> Land.Result:
    """Complete a local mock action to verify operator permissions."""
    handle.succeed()
    return Land.Result(success=True, landed=True)


def observed_agent_system(*, secure: bool, timeout_sec: float) -> int | None:
    """Read controller status using a fresh ROS participant with the selected security mode."""
    os.environ['ROS_SECURITY_ENABLE'] = 'true' if secure else 'false'
    context = Context()
    context.init(args=['--ros-args', '--enclave', _PROBE_ENCLAVE] if secure else [])
    node = Node('fleet_agent_assessor', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    systems: list[int] = []
    try:
        node.create_subscription(
            VehicleStatus,
            _PX4_STATUS,
            lambda status: systems.append(status.system_id),
            qos_profile_sensor_data,
        )
        deadline = monotonic() + timeout_sec
        while monotonic() < deadline and not systems:
            executor.spin_once(timeout_sec=0.1)
        return systems[0] if systems else None
    finally:
        executor.shutdown()
        node.destroy_node()
        context.shutdown()


def qualify_agent_visibility() -> None:
    """Compare actual XRCE status visibility before, during, and after DDS enforcement."""
    before = observed_agent_system(secure=False, timeout_sec=45.0)
    print(f'Unsecured ROS observer before enforcement saw system {before}', flush=True)
    if before != _ALPHA_SYSTEM_ID:
        message = 'Expected PX4 status through the active XRCE agent'
        raise RuntimeError(message)
    with tempfile.TemporaryDirectory(prefix='fleet-agent-security-') as directory:
        subprocess.run(['ros2', 'security', 'create_keystore', directory], check=True)
        subprocess.run(['ros2', 'security', 'create_enclave', directory, _PROBE_ENCLAVE], check=True)
        os.environ.update(ROS_SECURITY_KEYSTORE=directory, ROS_SECURITY_STRATEGY='Enforce')
        secured = observed_agent_system(secure=True, timeout_sec=5.0)
        print(f'Enforcing ROS observer with unconfigured agent saw system {secured}', flush=True)
        if secured is not None:
            message = 'Secured observer received status from the unconfigured XRCE agent'
            raise RuntimeError(message)
        after = observed_agent_system(secure=False, timeout_sec=4.0)
    print(f'Unsecured ROS observer after enforcement saw system {after}', flush=True)
    if after != _ALPHA_SYSTEM_ID:
        message = 'Expected the unsecured control observation after enforcement'
        raise RuntimeError(message)


def qualify_permissions() -> None:
    """Run the enrolled mock operator, controller, and peer within an isolated ROS domain."""
    actors = ('controller', 'operator', 'peer')
    policy_path = Path(__file__).with_name('fleet_security_policy.xml')
    with tempfile.TemporaryDirectory(prefix='fleet-security-') as directory:
        subprocess.run(['ros2', 'security', 'create_keystore', directory], check=True)
        for actor in actors:
            enclave = f'/fleet_probe/{actor}'
            subprocess.run(['ros2', 'security', 'create_enclave', directory, enclave], check=True)
            subprocess.run(
                ['ros2', 'security', 'create_permission', directory, enclave, str(policy_path)],
                check=True,
            )
        os.environ.update(
            ROS_SECURITY_KEYSTORE=directory, ROS_SECURITY_ENABLE='true', ROS_SECURITY_STRATEGY='Enforce'
        )
        contexts: list[Context] = []
        executors: list[SingleThreadedExecutor] = []
        nodes: list[Node] = []
        try:
            for actor in actors:
                context = Context()
                context.init(args=['--ros-args', '--enclave', f'/fleet_probe/{actor}'])
                contexts.append(context)
                node = Node(actor, context=context, enable_rosout=False, start_parameter_services=False)
                nodes.append(node)
                executor = SingleThreadedExecutor(context=context)
                executor.add_node(node)
                executors.append(executor)
            controller, operator, peer = nodes
            try:
                peer.create_publisher(VehicleCommand, _PRIVATE_COMMAND, 1)
            except rclpy_implementation.RCLError:
                print('Peer publisher creation was denied for the raw PX4 command topic', flush=True)
            else:
                message = 'Peer enclave created a publisher on a controller-local topic'
                raise RuntimeError(message)
            server = ActionServer(controller, Land, _PUBLIC_LAND, complete_mock_landing)
            client = ActionClient(operator, Land, _PUBLIC_LAND)
            publisher = controller.create_publisher(PeerStatus, _PEER_STATUS, 1)
            statuses: list[PeerStatus] = []
            peer.create_subscription(PeerStatus, _PEER_STATUS, statuses.append, 1)
            deadline = monotonic() + 15.0
            result = None
            admission = None
            try:
                while monotonic() < deadline:
                    publisher.publish(PeerStatus(aircraft_id='uav_bravo', boot_id='mock_boot'))
                    if admission is None and client.server_is_ready():
                        admission = client.send_goal_async(Land.Goal())
                    if result is None and admission is not None and admission.done():
                        result = admission.result().get_result_async()
                    if statuses and result is not None and result.done() and result.result().result.landed:
                        print('Authorized peer traffic and mock operator Land were delivered', flush=True)
                        return
                    for executor in executors:
                        executor.spin_once(timeout_sec=0.03)
                message = 'Authorized status or operator Land did not reach its destination'
                raise RuntimeError(message)
            finally:
                client.destroy()
                server.destroy()
        finally:
            for executor in executors:
                executor.shutdown()
            for node in nodes:
                node.destroy_node()
            for context in contexts:
                context.shutdown()


def main() -> None:
    """Select a security probe within its dedicated isolated ROS domain."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('mock', 'agent'))
    mode = parser.parse_args().mode
    domain = '43' if mode == 'mock' else '42'
    if (
        not Path('/.dockerenv').is_file()
        or {interface.name for interface in Path('/sys/class/net').iterdir()} != {'lo'}
        or os.environ.get('ROS_DOMAIN_ID') != domain
    ):
        raise SystemExit(f'Use the networkless test container and ROS domain {domain}')
    if mode == 'mock':
        qualify_permissions()
    else:
        qualify_agent_visibility()


if __name__ == '__main__':
    main()
