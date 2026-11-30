"""Launch fixed-sector coordination for isolated two-aircraft simulation."""

from __future__ import annotations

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
from swarm_coordination.ground_intent import GroundIntentDirectory
from swarm_coordination.sector_plan import load_sector_plan


def _include_aircraft(context: LaunchContext) -> list[GroupAction]:
    """Validate commissioning input before launching any aircraft nodes."""
    manifest = load_fleet_manifest(Path(LaunchConfiguration('manifest').perform(context)))
    plan_path = Path(LaunchConfiguration('sector_plan').perform(context)).resolve(strict=True)
    approved_sha256 = LaunchConfiguration('sector_plan_sha256').perform(context)
    plan = load_sector_plan(plan_path, approved_sha256=approved_sha256)
    aircraft_ids = {identity.vehicle_id for identity in manifest}
    if aircraft_ids != {assignment.aircraft_id for assignment in plan.assignments} or any(
        assignment.route is None for assignment in plan.assignments
    ):
        message = 'fixed-sector simulation needs a version 2 native route for every identity'
        raise ValueError(message)

    enable = LaunchConfiguration('enable_simulated_commands').perform(context) == 'true'
    root = Path(LaunchConfiguration('ground_intent_root').perform(context))
    if enable and not root.is_absolute():
        message = 'enabled simulation requires an absolute ground_intent_root'
        raise ValueError(message)
    if enable:
        for identity in manifest:
            intent = GroundIntentDirectory(root / identity.vehicle_id)
            intent.close()

    child_launch = str(Path(__file__).with_name('single_vehicle.launch.py'))
    boot_ids = {identity.vehicle_id: uuid4().hex for identity in manifest}
    groups: list[GroupAction] = []
    for identity in manifest:
        launch_arguments = identity.launch_arguments()
        launch_arguments['enable_flight_commands'] = str(enable).lower()
        bindings = [
            [peer.namespace, peer.vehicle_id, boot_ids[peer.vehicle_id]]
            for peer in manifest
            if peer != identity
        ]
        groups.append(
            GroupAction(
                [
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(child_launch),
                        launch_arguments=launch_arguments.items(),
                    ),
                    Node(
                        package='swarm_coordination',
                        executable='sector_coordinator',
                        exec_name=f'sector_coordinator_{identity.vehicle_id}',
                        namespace=identity.namespace,
                        parameters=[
                            {
                                'aircraft_id': ParameterValue(identity.vehicle_id, value_type=str),
                                'boot_id': ParameterValue(
                                    boot_ids[identity.vehicle_id], value_type=str
                                ),
                                'peer_bindings': ParameterValue(
                                    json.dumps(bindings), value_type=str
                                ),
                                'sector_plan_path': str(plan_path),
                                'sector_plan_sha256': ParameterValue(
                                    approved_sha256, value_type=str
                                ),
                                'ground_intent_directory': str(root / identity.vehicle_id),
                                'enable_simulated_commands': enable,
                            },
                        ],
                    ),
                ],
            )
        )
    return groups


def generate_launch_description() -> LaunchDescription:
    """Set loopback discovery and preserve disabled commands by default."""
    example_manifest = Path(__file__).parent.parent / 'config' / 'simulated_fleet.json'
    return LaunchDescription(
        [
            DeclareLaunchArgument('manifest', default_value=str(example_manifest)),
            DeclareLaunchArgument('sector_plan'),
            DeclareLaunchArgument('sector_plan_sha256'),
            DeclareLaunchArgument('ground_intent_root', default_value=''),
            DeclareLaunchArgument(
                'enable_simulated_commands', default_value='false', choices=['false', 'true']
            ),
            SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
            SetEnvironmentVariable('ROS_STATIC_PEERS', ''),
            OpaqueFunction(function=_include_aircraft),
        ]
    )
