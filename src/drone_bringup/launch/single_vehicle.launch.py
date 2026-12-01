"""Launch description for a single PX4-connected vehicle."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _typed_parameters(
    value_type: type[bool] | type[float] | type[int] | type[str], *names: str
) -> dict[str, ParameterValue]:
    """Bind each named launch argument to its ROS parameter type."""
    return {
        name: ParameterValue(LaunchConfiguration(name), value_type=value_type) for name in names
    }


def generate_launch_description() -> LaunchDescription:
    """Define vehicle and mission nodes with launch-time parameters."""
    namespace = LaunchConfiguration('namespace')
    px4_topic_prefix = LaunchConfiguration('px4_topic_prefix')
    log_level = LaunchConfiguration('log_level')

    flight_settings = {
        **_typed_parameters(
            bool,
            'enable_flight_commands',
            'require_explicit_landing',
            'require_verified_px4_identity',
        ),
        **_typed_parameters(str, 'flight_capability_profile', 'local_supervisor_socket'),
        **_typed_parameters(float, 'native_takeoff_altitude_m', 'telemetry_timeout_sec'),
    }
    orbit_limits = _typed_parameters(
        float, 'max_orbit_radius_m', 'max_orbit_speed_mps', 'max_orbit_center_distance_m'
    )
    route_limits = _typed_parameters(float, 'maximum_plan_altitude_m', 'maximum_plan_distance_m')

    launch_arguments = [
        DeclareLaunchArgument(
            'namespace', default_value='', description='Application ROS namespace'
        ),
        DeclareLaunchArgument(
            'vehicle_id',
            default_value='',
            description='Plan assignment ID; empty derives it from the namespace',
        ),
        DeclareLaunchArgument('maximum_plan_altitude_m', default_value='30.0'),
        DeclareLaunchArgument('maximum_plan_distance_m', default_value='100.0'),
        DeclareLaunchArgument(
            'px4_topic_prefix', default_value='/fmu', description='PX4 DDS topic prefix'
        ),
        DeclareLaunchArgument(
            'px4_command_transport',
            default_value='topic',
            choices=['topic', 'service'],
            description='Startup-only PX4 command transport',
        ),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='Runtime ROS log threshold for all application nodes',
        ),
        DeclareLaunchArgument(
            'px4_system_id', default_value='1', description='PX4 MAVLink system ID'
        ),
        DeclareLaunchArgument(
            'enable_flight_commands',
            default_value='false',
            description='Explicitly enable public and internal flight actions',
        ),
        DeclareLaunchArgument(
            'flight_capability_profile',
            default_value='native',
            choices=['native', 'offboard_simulation'],
            description='Native mission and landing, or experimental simulation operations',
        ),
        DeclareLaunchArgument(
            'require_explicit_landing',
            default_value='false',
            description='Require a fixed recovery position for stored waypoint missions',
        ),
        DeclareLaunchArgument(
            'require_verified_px4_identity',
            default_value='false',
            description='Require matching PX4 DDS and MAVLink controller identities',
        ),
        DeclareLaunchArgument(
            'local_supervisor_socket',
            default_value='',
            description='Private local socket required by the enabled Offboard simulation profile',
        ),
        DeclareLaunchArgument(
            'native_takeoff_altitude_m',
            default_value='0.0',
            description='Commissioned native takeoff height matching PX4 MIS_TAKEOFF_ALT',
        ),
        DeclareLaunchArgument('mission_connection_url', default_value='udpin://0.0.0.0:14540'),
        DeclareLaunchArgument('setpoint_rate_hz', default_value='20.0'),
        DeclareLaunchArgument('telemetry_timeout_sec', default_value='1.0'),
        DeclareLaunchArgument('default_navigation_timeout_sec', default_value='30.0'),
        DeclareLaunchArgument('default_position_tolerance_m', default_value='0.5'),
        DeclareLaunchArgument('max_orbit_radius_m', default_value='20.0'),
        DeclareLaunchArgument('max_orbit_speed_mps', default_value='3.0'),
        DeclareLaunchArgument('max_orbit_center_distance_m', default_value='100.0'),
        DeclareLaunchArgument('command_ack_timeout_sec', default_value='2.0'),
        DeclareLaunchArgument('transition_timeout_sec', default_value='5.0'),
        DeclareLaunchArgument('takeoff_timeout_sec', default_value='30.0'),
        DeclareLaunchArgument('starting_position_timeout_sec', default_value='10.0'),
        DeclareLaunchArgument('action_server_timeout_sec', default_value='10.0'),
        DeclareLaunchArgument('child_result_timeout_sec', default_value='90.0'),
        DeclareLaunchArgument('default_waypoint_timeout_sec', default_value='30.0'),
        DeclareLaunchArgument('maximum_mission_duration_sec', default_value='3600.0'),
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
                'mission_connection_url': LaunchConfiguration('mission_connection_url'),
                'px4_topic_prefix': px4_topic_prefix,
                **_typed_parameters(str, 'px4_command_transport'),
                **_typed_parameters(int, 'px4_system_id'),
                **flight_settings,
                **route_limits,
                **orbit_limits,
                **_typed_parameters(
                    float,
                    'setpoint_rate_hz',
                    'default_navigation_timeout_sec',
                    'default_position_tolerance_m',
                    'command_ack_timeout_sec',
                    'transition_timeout_sec',
                    'takeoff_timeout_sec',
                ),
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
        parameters=[
            {
                'maximum_altitude_m': route_limits['maximum_plan_altitude_m'],
                'maximum_horizontal_distance_m': route_limits['maximum_plan_distance_m'],
                **orbit_limits,
            }
        ],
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
                **flight_settings,
                **orbit_limits,
                'vehicle_id': LaunchConfiguration('vehicle_id'),
                **route_limits,
                **_typed_parameters(
                    float,
                    'starting_position_timeout_sec',
                    'action_server_timeout_sec',
                    'child_result_timeout_sec',
                    'default_waypoint_timeout_sec',
                    'maximum_mission_duration_sec',
                ),
            }
        ],
    )

    return LaunchDescription(
        [*launch_arguments, vehicle_control, mission_planner, mission_execution]
    )
