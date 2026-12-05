# drone_bringup

`single_vehicle.launch.py` starts `vehicle_control`, `mission_execution`, and `mission_planner` in an optional application namespace. It does not start PX4, Gazebo, or a DDS agent and does not start a mission. The PX4 topic prefix is configured independently. The `log_level` launch argument sets the runtime ROS log threshold for all three nodes and defaults to `info`.

The application namespace prefixes `mission_execution/execute_flight_plan`, `mission_execution/land`, `mission_planner/plan_flight`, and the internal `vehicle_control/{takeoff,navigate_to,hold_geographic,land}` actions. For example, `namespace:=uav_1` gives the file action `/uav_1/mission_execution/execute_flight_plan`.

ROS 2 writes node log files to `ROS_LOG_DIR` when the environment variable is set. `scripts/sim-shell` points it at the current host-backed run directory. Set `log_level:=debug` to emit debug messages when the C++ build includes them.

The build-time `DRONE_LOG_MIN_SEVERITY` setting compiles out lower severity C++ macros. `DEBUG` includes all severities. `NONE` compiles out all `RCLCPP_*` log macros. Change this value in `.env` and rebuild the simulation image to apply a different minimum. A runtime `log_level` cannot restore messages removed during compilation. Set the option directly for a workspace build with `colcon build --symlink-install --cmake-args -DDRONE_LOG_MIN_SEVERITY=NONE`.

Flight actions are disabled by default. Set `enable_flight_commands:=true` only for an explicitly controlled simulation or hardware session after confirming PX4 telemetry, the system ID, and the operator's recovery path.

`vehicle_id` binds the sole GeoJSON assignment and defaults to the namespace-derived ID, or `uav_1` at root. Set it explicitly to retain the assignment ID across namespace changes. `site_profile` defaults to the installed `vip_windy_solo_v1` profile. `maximum_plan_altitude_m` and `maximum_plan_distance_m` default to 30 and 100 meters and set executor limits. The site profile supplies the geographic envelope. [GeoJSON guide](../mission_planner/README.md)
