"""Launch description for a single PX4-connected vehicle."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Define vehicle and mission nodes with launch-time parameters."""
    namespace = LaunchConfiguration('namespace')
    px4_topic_prefix = LaunchConfiguration('px4_topic_prefix')
    log_level = LaunchConfiguration('log_level')
    vehicle_id = ParameterValue(LaunchConfiguration('vehicle_id'), value_type=str)
    site_profile = ParameterValue(LaunchConfiguration('site_profile'), value_type=str)

    plan_limits: dict[str, str] = {
        'maximum_plan_altitude_m': '30.0',
        'maximum_plan_distance_m': '100.0',
    }
    control_settings: dict[str, str] = {
        'setpoint_rate_hz': '20.0',
        'telemetry_timeout_sec': '1.0',
        'command_ack_timeout_sec': '2.0',
        'transition_timeout_sec': '5.0',
    }
    execution_timeouts: dict[str, str] = {
        'starting_position_timeout_sec': '10.0',
        'action_server_timeout_sec': '10.0',
        'child_result_timeout_sec': '90.0',
    }

    launch_arguments = [
        DeclareLaunchArgument(
            'namespace', default_value='', description='Application ROS namespace'
        ),
        DeclareLaunchArgument(
            'vehicle_id',
            default_value='',
            description='Plan assignment ID; empty derives it from the namespace',
        ),
        DeclareLaunchArgument('site_profile', default_value='vip_windy_solo_v1'),
        *(DeclareLaunchArgument(name, default_value=value) for name, value in plan_limits.items()),
        DeclareLaunchArgument(
            'px4_topic_prefix', default_value='/fmu', description='PX4 DDS topic prefix'
        ),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='Runtime ROS log threshold for all application nodes',
        ),
        DeclareLaunchArgument(
            'px4_system_id',
            default_value='1',
            description='PX4 system ID used for DDS commands and status',
        ),
        DeclareLaunchArgument(
            'enable_flight_commands',
            default_value='false',
            description='Explicitly enable vehicle-control flight actions',
        ),
        *(
            DeclareLaunchArgument(name, default_value=value)
            for name, value in (control_settings | execution_timeouts).items()
        ),
    ]

    vehicle_control = Node(
        package='vehicle_control',
        executable='vehicle_control_node',
        name='vehicle_control',
        namespace=namespace,
        output='screen',
        arguments=['--ros-args', '--log-level', log_level],
        parameters=[
            {
                'px4_topic_prefix': px4_topic_prefix,
                'vehicle_id': vehicle_id,
                'site_profile': site_profile,
                'px4_system_id': ParameterValue(
                    LaunchConfiguration('px4_system_id'), value_type=int
                ),
                'enable_flight_commands': ParameterValue(
                    LaunchConfiguration('enable_flight_commands'), value_type=bool
                ),
                **{
                    name: ParameterValue(LaunchConfiguration(name), value_type=float)
                    for name in control_settings
                },
            }
        ],
    )

    mission_planner = Node(
        package='mission_planner',
        executable='mission_planner_node',
        name='mission_planner',
        namespace=namespace,
        output='screen',
        arguments=['--ros-args', '--log-level', log_level],
        parameters=[{'site_profile': site_profile}],
    )

    mission_execution = Node(
        package='mission_execution',
        executable='mission_execution_node',
        name='mission_execution',
        namespace=namespace,
        output='screen',
        arguments=['--ros-args', '--log-level', log_level],
        parameters=[
            {
                'telemetry_timeout_sec': ParameterValue(
                    LaunchConfiguration('telemetry_timeout_sec'), value_type=float
                ),
                'vehicle_id': vehicle_id,
                'site_profile': site_profile,
                **{
                    name: ParameterValue(LaunchConfiguration(name), value_type=float)
                    for name in (*plan_limits, *execution_timeouts)
                },
            }
        ],
    )

    return LaunchDescription(
        [*launch_arguments, vehicle_control, mission_planner, mission_execution]
    )
