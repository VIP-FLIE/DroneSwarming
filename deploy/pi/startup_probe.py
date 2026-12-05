"""Inspect the isolated Pi runtime and observe its normal launch over ROS."""

import os
import re
import shutil
import subprocess
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_packages_with_prefixes
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from swarm_interfaces.msg import VehicleState

METADATA = Path('/usr/share/drone-swarming/build')
RUNTIME_PREFIXES = (
    Path('/opt/ros/jazzy'),
    Path('/opt/drone/px4/install'),
    Path('/opt/drone/app/install'),
)
APPLICATION_NODES = {'mission_execution', 'mission_planner', 'vehicle_control'}
APPLICATION_PACKAGES = APPLICATION_NODES | {
    'drone_bringup',
    'px4_msgs',
    'swarm_geometry',
    'swarm_interfaces',
}
FORBIDDEN_PACKAGE = re.compile(r'mavsdk|mavlink|gazebo|qgroundcontrol|xrce-dds-agent', re.I)
PX4_MESSAGE_PREFIX = Path('/opt/drone/px4/install/px4_msgs')
PX4_DDS_SCHEMA_FILE = re.compile(
    r'(?:Mavlink(?:Log|Tunnel)|_?mavlink_(?:log|tunnel)(?:__\w+|_s|\.cpython-\d+)?)'
    r'\.(?:c|cpp|h|hpp|idl|json|msg|py|pyc)'
)
FORBIDDEN_EXECUTABLES = (
    'cmake',
    'colcon',
    'g++',
    'gcc',
    'gazebo',
    'git',
    'gz',
    'mavsdk_server',
    'MicroXRCEAgent',
    'px4',
    'QGroundControl',
)
STARTUP_TIMEOUT_SEC = 30.0
PARAMETER_TIMEOUT_SEC = 5.0
OBSERVATION_SEC = 3.0


def audit_install() -> None:
    """Require the approved runtime closure and resolvable application ELF dependencies."""
    installed_packages = subprocess.check_output(
        ['dpkg-query', '-W', r'-f=${binary:Package}\t${Version}\n'],
        text=True,
    )
    if installed_packages != (METADATA / 'runtime-packages.tsv').read_text():
        raise RuntimeError('Installed packages differ from the image runtime manifest')
    if FORBIDDEN_PACKAGE.search(installed_packages) or 'python3-pytest\t' in installed_packages:
        raise RuntimeError('Excluded packages occur in the runtime manifest')
    subprocess.run(
        ['sha256sum', '--check', '--status', str(METADATA / 'ros-files.sha256')],
        check=True,
    )
    excluded_tools = [name for name in FORBIDDEN_EXECUTABLES if shutil.which(name)]
    if excluded_tools:
        raise RuntimeError(f'Excluded tools are installed: {excluded_tools}')

    packages = get_packages_with_prefixes()
    missing_packages = APPLICATION_PACKAGES - packages.keys()
    if missing_packages or {'flight_test', 'swarm_coordination'} & packages.keys():
        raise RuntimeError(f'Unexpected ROS overlay packages. Missing packages: {missing_packages}')

    checked_files = 0
    for prefix in RUNTIME_PREFIXES:
        for path in prefix.rglob('*'):
            # The pinned px4_msgs overlay includes generated DDS types for these uORB schemas.
            if FORBIDDEN_PACKAGE.search(path.name) and not (
                path.is_relative_to(PX4_MESSAGE_PREFIX) and PX4_DDS_SCHEMA_FILE.fullmatch(path.name)
            ):
                raise RuntimeError(f'Excluded file in the runtime image: {path}')
            if path.is_symlink() or not path.is_file():
                continue
            with path.open('rb') as candidate:
                if candidate.read(4) != b'\x7fELF':
                    continue
            library_resolution = subprocess.check_output(['ldd', str(path)], text=True)
            if 'not found' in library_resolution or FORBIDDEN_PACKAGE.search(library_resolution):
                raise RuntimeError(f'Unexpected libraries for {path}\n{library_resolution}')
            checked_files += 1
    if not checked_files:
        raise RuntimeError('No runtime ELF files were inspected')
    print(f'Verified {checked_files} runtime ELF files and the package and file manifests')


def require_parameters(
    node: Node,
    remote_node: str,
    expected: dict[str, bool | int | str],
) -> None:
    """Compare read-only parameter replies with the container launch inputs."""
    client = AsyncParameterClient(node, remote_node)
    if not client.wait_for_services(timeout_sec=PARAMETER_TIMEOUT_SEC):
        raise RuntimeError(f'Missing parameter services on {remote_node}')
    reply = client.get_parameters(list(expected))
    rclpy.spin_until_future_complete(node, reply, timeout_sec=PARAMETER_TIMEOUT_SEC)
    result = reply.result() if reply.done() else None
    if result is None or len(result.values) != len(expected):
        raise RuntimeError(f'Incomplete parameter response from {remote_node}')
    for (name, value), actual in zip(expected.items(), result.values, strict=True):
        if parameter_value_to_python(actual) != value:
            raise RuntimeError(f'Unexpected {name} on {remote_node}. Expected {value!r}')


def observe_startup(node: Node) -> None:
    """Verify namespace, launch inputs, and absence of flight output without telemetry."""
    namespace = '/pi_smoke'
    px4_prefix = namespace + '/fmu'
    states: list[VehicleState] = []
    actuation_topics: set[str] = set()

    def record_actuation(
        message: OffboardControlMode | TrajectorySetpoint | VehicleCommand,
    ) -> None:
        """Record a flight-output message type for the verdict."""
        actuation_topics.add(type(message).__name__)

    stream_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    command_qos = QoSProfile(
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    node.create_subscription(VehicleState, namespace + '/vehicle_state', states.append, 10)
    node.create_subscription(
        OffboardControlMode,
        px4_prefix + '/in/offboard_control_mode',
        record_actuation,
        stream_qos,
    )
    node.create_subscription(
        TrajectorySetpoint,
        px4_prefix + '/in/trajectory_setpoint',
        record_actuation,
        stream_qos,
    )
    node.create_subscription(
        VehicleCommand,
        px4_prefix + '/in/vehicle_command',
        record_actuation,
        command_qos,
    )

    expected_nodes = sorted(
        [(name, namespace) for name in APPLICATION_NODES]
        + [(node.get_name(), node.get_namespace())]
    )
    startup_deadline = time.monotonic() + STARTUP_TIMEOUT_SEC
    observed_nodes = sorted(node.get_node_names_and_namespaces())
    while observed_nodes != expected_nodes and time.monotonic() < startup_deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        observed_nodes = sorted(node.get_node_names_and_namespaces())
    if observed_nodes != expected_nodes:
        raise RuntimeError(f'Unexpected ROS graph: {observed_nodes}')

    require_parameters(
        node,
        namespace + '/vehicle_control',
        {'enable_flight_commands': False, 'px4_topic_prefix': px4_prefix, 'px4_system_id': 7},
    )
    require_parameters(node, namespace + '/mission_execution', {'vehicle_id': 'uav_1'})
    observation_deadline = time.monotonic() + OBSERVATION_SEC
    while time.monotonic() < observation_deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if sorted(node.get_node_names_and_namespaces()) != expected_nodes:
        raise RuntimeError('Application node graph changed during observation')
    if not states:
        raise RuntimeError('No vehicle_state samples arrived')
    if actuation_topics or any(
        state.setpoint_publication_count or state.armed or state.offboard or state.position_valid
        for state in states
    ):
        raise RuntimeError(f'Unexpected flight output or telemetry: {sorted(actuation_topics)}')
    print(f'Observed three idle nodes and {len(states)} passive vehicle_state samples')
    print(f'Flight output messages observed over {OBSERVATION_SEC:g} s: 0')


def main() -> None:
    """Run the isolated ROS observation and audit as the image runtime user."""
    if os.getuid() == 0:
        raise RuntimeError('The startup probe requires the non-root runtime user')
    rclpy.init()
    node = Node('pi_startup_probe')
    try:
        observe_startup(node)
        audit_install()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
