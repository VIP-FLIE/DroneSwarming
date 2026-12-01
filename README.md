# DroneSwarming

ROS 2 control software for PX4 search-and-rescue drones. The project targets Ubuntu 24.04, ROS 2 Jazzy, PX4 v1.17.0, and matching `px4_msgs` v1.17.0. Use the Docker environment for SITL and Gazebo. Use the [native Raspberry Pi guide](docs/setup/HITL-PI-SETUP.md) to build the same application packages on a 64-bit Ubuntu 24.04 companion computer.

Apple Silicon Macs use the [Mac GUI simulation setup](docs/setup/MACOS.md), which displays the full container Gazebo GUI in a browser with the same pinned simulation stack and project resources.

Read [Contributing](CONTRIBUTING.md) for branch rules, coding standards, LLM use, and release checks.

## Architecture

| Package | Responsibility |
| --- | --- |
| [swarm_interfaces](src/swarm_interfaces/README.md) | Application messages, actions, and planning service. Execution positions use `local_enu`. |
| [swarm_geometry](src/swarm_geometry/README.md) | Shared C++ and Python geographic projection and metric calculations. |
| [mission_planner](src/mission_planner/README.md) | Decodes versioned JSON fleet assignments and translates relative or GPS paths into per-vehicle instructions. |
| [vehicle_control](src/vehicle_control/README.md) | PX4 adapter, state publication, frame conversion, and execution of internal vehicle operations. |
| [mission_execution](src/mission_execution/README.md) | Sole application command authority. Admits intent, checks state, serializes operations, preempts for landing, and executes waypoint missions. |
| [flight_test](src/flight_test/README.md) | Sends all flight-test intent through mission execution and records read-only vehicle telemetry. |
| [swarm_coordination](src/swarm_coordination/README.md) | Synthetic fixed-sector reservation checks and receiver-local peer observations. |
| [drone_bringup](src/drone_bringup/README.md) | Launches the application nodes with separate application namespace and PX4 topic-prefix settings. |

PX4 retains low-level flight control, preflight checks, and failsafes. `vehicle_control` uploads waypoint routes through MAVLink and monitors PX4 Mission mode. Standalone takeoff, navigation, timed trajectories, and finite-orbit handoffs retain Offboard control. `mission_execution` uses ROS 2 actions and does not depend on PX4 messages.

Callers use `/execute_waypoint_mission` or `/mission_execution/{takeoff,navigate_to,follow_trajectory,orbit_point,land}`. Only mission execution calls `/vehicle_control/<operation>`. An explicit `/mission_execution/land` request interrupts an active route and waits for child termination before landing. JSON file callers use `/mission_execution/execute_flight_plan`. The executor calls the planning-only service and executes its translated instructions. The [JSON schema guide](src/mission_planner/README.md) documents fleet assignments, relative coordinates, GPS/AMSL coordinates, and file submission. Swarm flight coordination and operator arbitration remain open. The supported drones use GPS/GNSS without vision or obstacle sensing.

Position actions leave yaw uncontrolled unless the caller requests `NavigateTo.look_at_target`, `FollowTrajectory.control_yaw`, or `OrbitPoint.face_center`. `vehicle_control` checks yaw telemetry and target error for requested yaw control. PX4 receives an unspecified yaw setpoint for ordinary Offboard position commands.

Compiled missions use fixed WGS84 latitude/longitude and AMSL altitude. Planning and debugging use meters. Relative ENU and forward/left/up commands resolve once into geographic destinations. Estimator-local telemetry, trajectories, and orbit execution use ENU coordinates with X east, Y north, and Z up. Telemetry uses `<aircraft namespace>/local_enu` or `local_enu` in the root namespace. The [coordinate guide](docs/architecture/COORDINATES.md) defines the frames, GPS navigation commands, sensing limits, and research basis. PX4 v1.17 local positions and trajectory setpoints use NED, so `vehicle_control` maps `(east, north, up)` to `(north, east, down)`. The PX4 topic prefix is the full path through `fmu`; `/fmu` addresses the default single-vehicle topics and `/uav_1/fmu` addresses a namespaced PX4 instance.

## Container setup and build

From a native terminal at the repository root, enter the project container:

```bash
./scripts/sim-shell
```

The script starts the simulation service, builds its image if it is missing, and opens a shell with ROS 2, PX4 messages, and the workspace sourced. To rebuild after Dockerfile or container dependency changes, run `./scripts/sim up --build -d simulation`.

Build the workspace from the container shell:

```bash
cd /workspace
colcon build --symlink-install
source /workspace/install/setup.bash
```

Each newly created tmux session runs `colcon build --symlink-install` before opening its panes.

With no command argument, `scripts/sim-shell` opens an interactive shell. With a command, it runs the command inside the sourced container and keeps the process attached to the native terminal. For example, `./scripts/sim-shell ros2 topic list` runs `ros2 topic list` in the container.

Run the unit tests and ROS launch-file lint checks:

```bash
colcon test
colcon test-result --verbose
```

The project Dockerfile builds PX4 and matching `px4_msgs` from v1.17.0. The [Pi build guide](docs/setup/HITL-PI-SETUP.md#build-the-deployment-workspace) gives separate deployment and qualification builds. `drone_bringup` does not start PX4 or a simulator.

## Optional: launch the application without flight commands

Use this when inspecting ROS topics without sending flight commands. Do not run it before or during the flight procedure below; that procedure starts its own application process with flight commands enabled.

```bash
./scripts/sim-shell ros2 launch drone_bringup single_vehicle.launch.py enable_flight_commands:=false
```

The single-vehicle simulation uses the default PX4 topic prefix `/fmu`. Use a different `px4_topic_prefix` only when PX4 is configured to publish under that prefix. The application namespace, PX4 topic prefix, and MAVLink connection are independent settings. Uploaded missions require a valid fused WGS84/AMSL estimate and a MAVLink link to the same `px4_system_id`. The default `mission_connection_url:=udpin://0.0.0.0:14540` listens to the first SITL vehicle. Give each vehicle a separate endpoint. See the [onboard mission migration](docs/architecture/PX4-ONBOARD-MISSIONS.md) for connection setup and changed cancellation behavior.

## Simulation flight procedure

Complete the [Linux setup](docs/setup/LINUX.md), build the workspace, and install [QGroundControl](docs/setup/LINUX.md#install-qgroundcontrol) on the host. Start QGroundControl and leave it open. With its default UDP auto-connect enabled, it listens for PX4 on UDP port 14550. If no vehicle appears, check QGroundControl's [UDP auto-connect setting](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/settings_view/comm_links.html). Confirm the simulated vehicle appears and its telemetry updates before starting the flight-enabled application.

Start the tmux simulation session from a host terminal:

```bash
./scripts/tmux-session start
```

The session starts the XRCE-DDS Agent and PX4 SITL with Gazebo Harmonic. It opens a sourced container shell for the application in pane 2 and a sourced ROS 2 CLI shell in pane 3. Confirm that the simulated vehicle and telemetry appear in QGroundControl before starting the flight-enabled application.
PX4 uses the flat `vip_windy` world and project-owned `vip_x500` model by default. The world has a textured grid, a cloudy sky, and 5 m/s wind with no aerial obstacles. Set `PX4_GZ_WORLD` or `PX4_GZ_MODEL` before launch to choose another world or PX4-supported model; see [Gazebo worlds](worlds/README.md).
Run `./scripts/tmux-session` to build the workspace and open sourced container Bash shells in all
four panes. Start the Agent and PX4 manually with `./scripts/xrce-agent` and `./scripts/px4-sitl` in
their respective panes. Pane 3 accepts ROS 2 CLI commands and `./scripts/test-flights` commands.

In pane 2, start the application with the native profile enabled for SITL:

```bash
ros2 launch drone_bringup single_vehicle.launch.py enable_flight_commands:=true flight_capability_profile:=native
```

In pane 3, check one vehicle-state message and confirm the mission action is available, then send the mission:

```bash
ros2 topic echo --once /vehicle_state
ros2 action list
ros2 topic info /fmu/in/vehicle_command --verbose
ros2 topic info /fmu/out/vehicle_command_ack --verbose
ros2 action send_goal /execute_waypoint_mission \
  swarm_interfaces/action/ExecuteWaypointMission \
  "{frame_id: relative_enu, takeoff_altitude_m: 3.0, waypoint_offsets: [{x: 3.0, y: 0.0, z: 3.0}, {x: 3.0, y: 3.0, z: 3.0}, {x: 0.0, y: 3.0, z: 3.0}, {x: 0.0, y: 0.0, z: 3.0}], position_tolerance_m: 0.5, waypoint_timeout_sec: 30.0, land_after_waypoints: true}" \
  --feedback
```

The default command and acknowledgment topics use the configured `px4_topic_prefix`. The isolated
headless runner can exercise the opt-in service transport and record discovery of `/fmu/vehicle_command`.

```bash
./scripts/test-workspace sitl --case FT-01 --command-transport service
```

The native profile supports uploaded routes and native landing. Experimental standalone maneuvers require the [supervised Offboard simulation profile](src/drone_bringup/README.md). The mission climbs 3 m, flies a 3 m square at 3 m relative to the position captured at mission start, then lands through an uploaded PX4 mission. Every waypoint offset uses the same captured geographic start. The mission executor sends fixed geographic destinations to `vehicle_control`, which encodes them directly into mission items. PX4 owns takeoff, waypoint progression, and landing; the Pi publishes no Offboard setpoint stream for this route.

Use the public Land action for an explicit simulation landing request.

```bash
ros2 action send_goal /uav_1/mission_execution/land swarm_interfaces/action/Land \
  "{timeout_sec: 30.0}" --feedback
```

`LAND_LANDED_DISARMED` confirms touchdown and disarm. `LAND_NOT_SENT` or `LAND_UNCONFIRMED` requires checking PX4 state and using the independent recovery procedure if required. [Flight readiness and recovery](docs/testing/SINGLE-DRONE-READINESS.md)

Press `Ctrl-b`, then `d` to detach from tmux. Run `tmux attach-session -t drone-swarming` to return to the session.

## JSON flight plans

With the controlled simulation and flight-enabled application running, submit a version 2 fleet file:

```bash
ros2 run mission_planner submit_flight_plan \
  /workspace/src/mission_planner/examples/relative-fleet.json
```

The root executor selects `uav_1`, flies its relative square, and lands. Use `--namespace /uav_2` to submit the same file to a second configured vehicle. Fleet files contain explicit per-vehicle assignments; delivery, synchronized starts, and collision avoidance are outside the implemented planner. See the [schema and examples](src/mission_planner/README.md).

## Run logs

Each simulation run uses `run-logs/<UTC timestamp>/` on the host. The simulation container mounts this directory at `/workspace/run-logs`, so `scripts/sim down` and container recreation preserve the files.

The run directory contains `run-info.txt`, host terminal transcripts in `console/`, ROS log files in `ros/`, PX4 ULog files in `px4/log/`, and per-case flight test artifacts in `flight-tests/`. The `scripts/tmux-session` panes share one run ID. `scripts/sim-shell` creates a new run ID when `DRONE_RUN_ID` is unset.

To use one run ID across separate host terminals, create it once and copy the printed export command into each terminal:

```bash
export DRONE_RUN_ID="$(./scripts/new-run)"
printf 'export DRONE_RUN_ID=%q\n' "$DRONE_RUN_ID"
```

Run `./scripts/xrce-agent`, `./scripts/px4-sitl`, and `./scripts/sim-shell` with the same exported value. Remove a run directory manually to reclaim host disk space.

`ros2 launch drone_bringup single_vehicle.launch.py` defaults to runtime log threshold `info`. Use `log_level:=debug` to enable runtime debug messages when the build includes them. Set `DRONE_LOG_MIN_SEVERITY` in `.env` and rebuild the image with `./scripts/sim build simulation` to change the compile-time minimum. Valid values are `DEBUG`, `INFO`, `WARN`, `ERROR`, `FATAL`, and `NONE`.

## Scope and verification

The synthetic coordination checks validate preassigned reservations and preserve them through peer loss
and rejoin. Peer discovery and flight admission require runtime integration.
[Synthetic coordination](src/swarm_coordination/README.md#synthetic-fixed-sectors)

Perception, collision avoidance, automatic fleet allocation, and payload operations are unimplemented.
[Coordinate migration validation](docs/testing/README.md#coordinate-migration-validation)

The v1.17 Offboard topic and timestamp behavior follows the [PX4 v1.17 ROS 2 Offboard example](https://docs.px4.io/v1.17/en/ros2/offboard_control). The PX4 DDS configuration is pinned to [PX4-Autopilot v1.17.0](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/uxrce_dds_client/dds_topics.yaml). In the running v1.17 SITL graph, PX4 exposes versioned position, status, and battery topics with a `_v1` suffix. ROS package and action APIs target [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/).

## Project guides

- [Architecture, ROS concepts, and coordinate frames](docs/architecture/README.md)
- [GPS missions, forward commands, and shared ENU coordinates](docs/architecture/COORDINATES.md)
- [JSON planning and execution flow](docs/architecture/JSON-FLIGHT-PLANS.md)
- [Onboard missions and cancellation](docs/architecture/PX4-ONBOARD-MISSIONS.md)
- [JSON schema and file submission](src/mission_planner/README.md)
- [Native Raspberry Pi setup](docs/setup/HITL-PI-SETUP.md)
- [Desktop simulation with ROS on the Pi](docs/setup/pi-desktop-sim.md)
- [Linux and Docker setup](docs/setup/LINUX.md)
- [Apple Silicon GUI simulation](docs/setup/MACOS.md)
- [Simulation architecture](docs/simulation/HOW-IT-WORKS.md)
- [Individual flight tests](docs/testing/README.md)
- [Single-drone readiness and hardware qualification plan](docs/testing/SINGLE-DRONE-READINESS.md)
- [Flight safety and decentralized swarm implementation plans](docs/implementation/README.md)
- [Gazebo world resources](worlds/README.md)
- [Neovim LSP setup](docs/development/NEOVIM.md)
- [tmux simulation session](docs/development/TMUX.md)
- [VS Code LSP setup](docs/development/VS-CODE.md)
- [Zed LSP setup](docs/development/ZED.md)
- [Contributing and repository rules](CONTRIBUTING.md)
- [Repository skills](skills/README.md)
- [Glossary](docs/reference/GLOSSARY.md)
