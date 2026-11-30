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

    flight_settings = {
        'enable_flight_commands': ParameterValue(
            LaunchConfiguration('enable_flight_commands'), value_type=bool
        ),
        'flight_capability_profile': ParameterValue(
            LaunchConfiguration('flight_capability_profile'), value_type=str
        ),
        'native_takeoff_altitude_m': ParameterValue(
            LaunchConfiguration('native_takeoff_altitude_m'), value_type=float
        ),
        'require_explicit_landing': ParameterValue(
            LaunchConfiguration('require_explicit_landing'), value_type=bool
        ),
        'require_verified_px4_identity': ParameterValue(
            LaunchConfiguration('require_verified_px4_identity'), value_type=bool
        ),
        'local_supervisor_socket': ParameterValue(
            LaunchConfiguration('local_supervisor_socket'), value_type=str
        ),
    }
    orbit_limits = {
        parameter: ParameterValue(LaunchConfiguration(parameter), value_type=float)
        for parameter in (
            'max_orbit_radius_m',
            'max_orbit_speed_mps',
            'max_orbit_center_distance_m',
        )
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
                'px4_command_transport': ParameterValue(
                    LaunchConfiguration('px4_command_transport'), value_type=str
                ),
                'px4_system_id': ParameterValue(
                    LaunchConfiguration('px4_system_id'), value_type=int
                ),
                **flight_settings,
                'setpoint_rate_hz': ParameterValue(
                    LaunchConfiguration('setpoint_rate_hz'), value_type=float
                ),
                'telemetry_timeout_sec': ParameterValue(
                    LaunchConfiguration('telemetry_timeout_sec'), value_type=float
                ),
                'default_navigation_timeout_sec': ParameterValue(
                    LaunchConfiguration('default_navigation_timeout_sec'), value_type=float
                ),
                'default_position_tolerance_m': ParameterValue(
                    LaunchConfiguration('default_position_tolerance_m'), value_type=float
                ),
                **orbit_limits,
                'command_ack_timeout_sec': ParameterValue(
                    LaunchConfiguration('command_ack_timeout_sec'), value_type=float
                ),
                'transition_timeout_sec': ParameterValue(
                    LaunchConfiguration('transition_timeout_sec'), value_type=float
                ),
                'takeoff_timeout_sec': ParameterValue(
                    LaunchConfiguration('takeoff_timeout_sec'), value_type=float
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
                'maximum_altitude_m': ParameterValue(
                    LaunchConfiguration('maximum_plan_altitude_m'), value_type=float
                ),
                'maximum_horizontal_distance_m': ParameterValue(
                    LaunchConfiguration('maximum_plan_distance_m'), value_type=float
                ),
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
                'telemetry_timeout_sec': ParameterValue(
                    LaunchConfiguration('telemetry_timeout_sec'), value_type=float
                ),
                'vehicle_id': LaunchConfiguration('vehicle_id'),
                'maximum_plan_altitude_m': ParameterValue(
                    LaunchConfiguration('maximum_plan_altitude_m'), value_type=float
                ),
                'maximum_plan_distance_m': ParameterValue(
                    LaunchConfiguration('maximum_plan_distance_m'), value_type=float
                ),
                'starting_position_timeout_sec': ParameterValue(
                    LaunchConfiguration('starting_position_timeout_sec'), value_type=float
                ),
                'action_server_timeout_sec': ParameterValue(
                    LaunchConfiguration('action_server_timeout_sec'), value_type=float
                ),
                'child_result_timeout_sec': ParameterValue(
                    LaunchConfiguration('child_result_timeout_sec'), value_type=float
                ),
                'default_waypoint_timeout_sec': ParameterValue(
                    LaunchConfiguration('default_waypoint_timeout_sec'), value_type=float
                ),
                'maximum_mission_duration_sec': ParameterValue(
                    LaunchConfiguration('maximum_mission_duration_sec'), value_type=float
                ),
            }
        ],
    )

    return LaunchDescription(
        [*launch_arguments, vehicle_control, mission_planner, mission_execution]
    )
