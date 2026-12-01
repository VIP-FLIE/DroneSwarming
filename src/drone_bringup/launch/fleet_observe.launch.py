"""Launch namespaced application stacks from a flight-disabled fleet manifest."""

import json
from pathlib import Path
from uuid import uuid4

from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from drone_bringup.fleet_manifest import load_fleet_manifest


def _include_aircraft(context: LaunchContext) -> list[GroupAction]:
    """Validate every aircraft before including any of the child launches."""
    manifest = load_fleet_manifest(Path(LaunchConfiguration('manifest').perform(context)))
    enable_sitl_flight = LaunchConfiguration('enable_sitl_flight_commands').perform(context)
    if enable_sitl_flight == 'true' and (
        not Path('/.dockerenv').is_file()
        or {interface.name for interface in Path('/sys/class/net').iterdir()} != {'lo'}
    ):
        message = 'fleet flight commands require the networkless Docker SITL harness'
        raise RuntimeError(message)
    child_launch = str(Path(__file__).with_name('single_vehicle.launch.py'))
    boot_ids = {identity.vehicle_id: uuid4().hex for identity in manifest}
    return [
        GroupAction(
            [
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(child_launch),
                    launch_arguments=identity.launch_arguments(
                        enable_flight_commands=enable_sitl_flight == 'true'
                    ).items(),
                ),
                Node(
                    package='swarm_coordination',
                    executable='peer_status_node',
                    namespace=identity.namespace,
                    parameters=[
                        {
                            'aircraft_id': ParameterValue(identity.vehicle_id, value_type=str),
                            'boot_id': ParameterValue(
                                boot_ids[identity.vehicle_id], value_type=str
                            ),
                            'peer_bindings': ParameterValue(
                                json.dumps(
                                    [
                                        [peer.namespace, peer.vehicle_id, boot_ids[peer.vehicle_id]]
                                        for peer in manifest
                                        if peer != identity
                                    ]
                                ),
                                value_type=str,
                            ),
                        },
                    ],
                ),
            ],
        )
        for identity in manifest
    ]


def generate_launch_description() -> LaunchDescription:
    """Limit discovery to localhost and load the manifest-backed simulated fleet."""
    example_path = Path(__file__).parent.parent / 'config' / 'simulated_fleet.json'
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'manifest', default_value=str(example_path), description='Version 1 fleet JSON'
            ),
            DeclareLaunchArgument(
                'enable_sitl_flight_commands',
                default_value='false',
                choices=['false', 'true'],
                description='Enable native flight commands in the networkless Docker SITL harness',
            ),
            SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
            SetEnvironmentVariable('ROS_STATIC_PEERS', ''),
            OpaqueFunction(function=_include_aircraft),
        ],
    )
