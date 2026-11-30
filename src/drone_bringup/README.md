# drone_bringup

`single_vehicle.launch.py` starts `vehicle_control`, `mission_execution`, and `mission_planner` in an optional application namespace. It does not start PX4, Gazebo, or a DDS agent and does not start a mission. The PX4 topic prefix is configured independently. The `log_level` launch argument sets the runtime ROS log threshold for all three nodes and defaults to `info`.

The launch exposes `mission_execution/execute_flight_plan`, the planning-only `mission_planner/plan_flight` service, `execute_waypoint_mission` and `mission_execution/{takeoff,navigate_to,follow_trajectory,orbit_point,land}` to callers. Internal execution endpoints are `vehicle_control/{takeoff,navigate_to,follow_trajectory,orbit_point,land,fly_mission}`. The namespace prefixes both sets. For `namespace:=uav_1`, public navigation is `/uav_1/mission_execution/navigate_to` and its child endpoint is `/uav_1/vehicle_control/navigate_to`. The node names and endpoint paths require no launch remappings.

ROS 2 writes node log files to `ROS_LOG_DIR` when the environment variable is set. `scripts/sim-shell` points it at the current host-backed run directory. Set `log_level:=debug` to emit debug messages when the C++ build includes them.

The build-time `DRONE_LOG_MIN_SEVERITY` setting compiles out lower severity C++ macros. `DEBUG` includes all severities. `NONE` compiles out all `RCLCPP_*` log macros. Change this value in `.env` and rebuild the simulation image to apply a different minimum. A runtime `log_level` cannot restore messages removed during compilation. Set the option directly for a workspace build with `colcon build --symlink-install --cmake-args -DDRONE_LOG_MIN_SEVERITY=NONE`.

Both flight action nodes receive startup-only `enable_flight_commands`, `flight_capability_profile`, and `local_supervisor_socket` settings. Flight actions default to disabled. The default profile, `native`, allows uploaded missions and native Land when enabled. A positive `native_takeoff_altitude_m` adds standalone PX4 Takeoff at the commissioned height. The startup value defaults to zero. Its positive value must match the live PX4 `MIS_TAKEOFF_ALT` and requested action height. `offboard_simulation` adds experimental standalone takeoff, navigation, trajectory, and orbit for controlled simulation. Set `enable_flight_commands:=true` only for an explicitly controlled simulation or hardware session after confirming PX4 telemetry, the system ID, and the operator's recovery path.

The orbit action limits can be configured with the `max_orbit_radius_m`, `max_orbit_speed_mps`, and `max_orbit_center_distance_m` launch arguments. Their defaults are 20 m, 3 m/s, and 100 m.

`vehicle_id` selects the explicit fleet assignment and defaults to the namespace-derived ID, or `uav_1` at root. `maximum_plan_altitude_m` and `maximum_plan_distance_m` default to 30 and 100 meters and configure both planner and executor. See the [JSON guide](../mission_planner/README.md).

`mission_connection_url` configures the MAVLink mission connection and defaults to `udpin://0.0.0.0:14540`. Each vehicle requires its own connection endpoint and a matching `px4_system_id`; application namespaces do not configure MAVLink routing. Flight-disabled launches do not bind a MAVLink socket. See the [connection procedure](../../docs/architecture/PX4-ONBOARD-MISSIONS.md).

`single_vehicle.launch.py` accepts the startup-only `px4_command_transport` argument. The default
is `topic`. The `service` selection uses `<px4_topic_prefix>/vehicle_command` for PX4 commands.
[PX4 command transports](../vehicle_control/README.md#px4-command-acknowledgments)

## Fleet observation launch

Use a dedicated ROS domain in an isolated simulation environment. `fleet_observe.launch.py` loads
the [two-aircraft example](config/simulated_fleet.json) by default. Pass `manifest:=/absolute/path.json`
to use a different version 1 manifest.

```bash
ROS_DOMAIN_ID=80 ros2 launch drone_bringup fleet_observe.launch.py
```

The launch validates all records before starting an application stack per aircraft. It sets ROS
discovery to `LOCALHOST` and clears static peers. Each stack uses `enable_flight_commands=false`.
The `native` capability profile selects the flight capability set independently of this gate.
Both mission nodes require a [fixed landing destination](../../docs/architecture/JSON-FLIGHT-PLANS.md).
Each aircraft has a local [peer observation publisher](../swarm_coordination/README.md) with a
fresh boot ID for the launch. PX4, Gazebo, and XRCE-DDS agents have separate lifecycles.
Fleet launch settings require both controller links to match the configured identity.
The published `px4_identity_verified` flag is true when this gate has current evidence.

| Aircraft field | Version 1 validation |
| --- | --- |
| `airframe_id` | Unique commissioning identifier. ASCII letters, digits, dots, hyphens, and underscores. Starts with a letter or digit. |
| `vehicle_id` | Unique application assignment ID in ROS identifier syntax, up to 64 characters. |
| `namespace` | Unique absolute ROS namespace with one or more ordinary name segments. |
| `px4_topic_prefix` | Unique absolute PX4 DDS prefix in the same path syntax. |
| `xrce_client_key` | Unique integer from 1 through 2147483647. Commissioning metadata. |
| `px4_system_id` | Unique integer from 1 through 255. |
| `mission_connection_url` | Unique local IPv4 address and port in `udpin://IPv4:port` form. The address must be loopback. The port must be from 1 through 65535. |
| `flight_capability_profile` | `native`. |

The manifest binds launch-time settings. Physical controller identity, cross-link checks, and verified
peer access require the [fleet qualification procedure](../../docs/implementation/10-fleet-identity-and-peer-transport.md#acceptance-tests).
Use `single_vehicle.launch.py` for the single-aircraft procedure.

`scripts/test-workspace fleet-sitl` starts and verifies two PX4 instances in the networkless image.
It explicitly enables native flight commands in that environment. Each aircraft retains its own
PX4 [root filesystem and ULog directory](../../docs/simulation/HOW-IT-WORKS.md#fleet-sitl).
Use the [Pi configuration template](config/pi_aircraft.env.example) and the
[commissioning procedure](../../docs/setup/pi-desktop-sim.md#fleet-commissioning) for onboard bindings.


For experimental Offboard trials in isolated SITL, create a private runtime directory in the same OS and container as both nodes.

```bash
supervision_dir="$(mktemp -d)"
ros2 launch drone_bringup single_vehicle.launch.py \
  enable_flight_commands:=true \
  flight_capability_profile:=offboard_simulation \
  "local_supervisor_socket:=$supervision_dir/vehicle.sock"
```

Run both nodes as the same effective UID. The vehicle controller creates a mode-0600 socket and a lock file in the mode-0700 directory. Use a separate path for each vehicle. The native profile runs without a supervisor socket. Remove the temporary directory after both nodes exit.


## Fixed-sector search simulation

`fleet_search_simulation.launch.py` validates a manifest and an approved version 2 sector plan.
It starts the native application and fixed-sector coordinator in each aircraft namespace. Flight
commands default to disabled. The [isolated runtime guide](../swarm_coordination/README.md#isolated-runtime)
defines the example, authorized local controls, and completion evidence.
