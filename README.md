# DroneSwarming

ROS 2 control software for PX4 search-and-rescue drones. The project targets Ubuntu 24.04, ROS 2 Jazzy, PX4 v1.17.0, and matching `px4_msgs` v1.17.0. Use the Docker environment for SITL and Gazebo. Use the [native Raspberry Pi guide](docs/setup/HITL-PI-SETUP.md) to build the same application packages on a 64-bit Ubuntu 24.04 companion computer.

> **Do not push directly to `main`.** For regular releases, create feature branches from `dev`, validate the changes, and open pull requests into `dev`. Promote `dev` to `main` through a release pull request after required validation and approval by at least two team members. `main` must build, run the documented SITL mission without a vehicle crash, and remain ready for project demos. The [GPS rebuild](docs/implementation/GPS-SWARM-REBUILD.md) has its own local integration base. Read the [Repository Rules](docs/REPOSITORY_RULES.md) and [Contributing](CONTRIBUTING.md) before changing the repository.

## Architecture

One application instance launches the planner, executor, and controller for one PX4 vehicle. Geographic missions use ROS 2 actions and PX4 DDS Offboard.

| Package | Responsibility |
| --- | --- |
| `swarm_interfaces` | Application messages, actions, and planning service. Geographic targets use WGS84 and explicit AMSL altitude. |
| `swarm_geometry` | Geographic projection and the installed solo site profile. |
| `mission_planner` | Validates the complete GeoJSON route and returns typed geographic steps. |
| `vehicle_control` | PX4 adapter, state publication, frame conversion, and execution of internal vehicle operations. |
| `mission_execution` | Sole application command authority. Admits intent, checks state, serializes operations, preempts for landing, and executes waypoint missions. |
| `flight_test` | Sends all flight-test intent through mission execution and records read-only vehicle telemetry. |
| `swarm_coordination` | Empty scaffold for future peer health and task coordination. |
| `drone_bringup` | Launches the application nodes with separate application namespace and PX4 topic-prefix settings. |

PX4 retains low-level flight control, preflight checks, and failsafes. `vehicle_control` sends position setpoints in Offboard mode. `mission_execution` uses ROS 2 actions and does not depend on PX4 messages.

Callers use `/execute_waypoint_mission` or `/mission_execution/{takeoff,navigate_to,follow_trajectory,orbit_point,land}`. Only mission execution calls `/vehicle_control/<operation>`. An explicit `/mission_execution/land` request interrupts an active route and waits for child termination before landing. GeoJSON file callers use `/mission_execution/execute_flight_plan` under the vehicle namespace. The executor calls the planning service, validates its geographic steps, and dispatches each step after the previous action confirms completion. [File contract](src/mission_planner/README.md) Swarm coordination, operator arbitration, and perception inputs remain planned.

Position actions leave yaw uncontrolled unless the caller requests `NavigateTo.look_at_target`, `FollowTrajectory.control_yaw`, or `OrbitPoint.face_center`. `vehicle_control` checks yaw telemetry and target error for requested yaw control. PX4 receives an unspecified yaw setpoint for ordinary Offboard position commands.

The application frame is `local_enu`: X is east, Y is north, and Z is up, in meters from PX4's local-position origin. PX4 v1.17 local positions and trajectory setpoints use NED, so `vehicle_control` maps `(east, north, up)` to `(north, east, down)`. The PX4 topic prefix is the full path through `fmu`; `/fmu` addresses the default single-vehicle topics and `/uav_1/fmu` addresses a namespaced PX4 instance.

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

The project Dockerfile builds PX4 and matching `px4_msgs` from v1.17.0. `drone_bringup` does not start PX4 or a simulator.

## Passive application startup

Launch the application with flight commands disabled to inspect ROS interfaces. The launch requires zero simulator processes and zero telemetry inputs.

```bash
./scripts/sim-shell ros2 launch drone_bringup single_vehicle.launch.py enable_flight_commands:=false
```

The single-vehicle simulation uses the default PX4 topic prefix `/fmu`. Use a different `px4_topic_prefix` only when PX4 is configured to publish under that prefix. The application namespace and PX4 topic prefix are independent settings.

## Solo GeoJSON mission

The executable example uses the `vip_windy_solo_v1` site profile and vehicle ID `uav_1`. It climbs to 3 m AMSL over the pad, reaches the north waypoint, holds for five seconds after settling, returns above the pad, and requests guarded landing. The two-vehicle example is a schema fixture. The solo execution path rejects it before dispatch. [Shared fixtures](tests/fixtures/gps_mission)

The [DDS-only SITL qualification procedure](docs/implementation/GPS-SWARM-QUALIFICATION.md) defines the simulator, pose, transport, and readiness checks. Flight-enabled launch requires the isolated SITL setup with the commissioned pad and PX4 preflight conditions satisfied.

```bash
ros2 launch drone_bringup single_vehicle.launch.py \
  namespace:=uav_1 vehicle_id:=uav_1 site_profile:=vip_windy_solo_v1 \
  enable_flight_commands:=true
```

Submit the file from the same built workspace after readiness is confirmed.

```bash
ros2 run mission_planner submit_flight_plan \
  /workspace/tests/fixtures/gps_mission/solo.geojson --namespace /uav_1
```

The namespace addresses the ROS endpoints. The configured vehicle ID binds the file assignment, and the PX4 topic prefix and system ID address the controller independently.

## Run logs

Each simulation run uses `run-logs/<UTC timestamp>/` on the host. The simulation container mounts this directory at `/workspace/run-logs`, so `scripts/sim down` and container recreation preserve the files.

The run directory contains `run-info.txt`, host terminal transcripts in `console/`, ROS log files in `ros/`, PX4 ULog files in `px4/log/`, and per-case flight test artifacts in `flight-tests/`. The `scripts/tmux-session` panes share one run ID. `scripts/sim-shell` creates a new run ID when `DRONE_RUN_ID` is unset.

To use one run ID across separate host terminals, create it once and copy the printed export command into each terminal:

```bash
export DRONE_RUN_ID="$(./scripts/new-run)"
printf 'export DRONE_RUN_ID=%q\n' "$DRONE_RUN_ID"
```

Use the same exported value in each simulator and ROS CLI shell. Remove a run directory manually to reclaim host disk space.

`ros2 launch drone_bringup single_vehicle.launch.py` defaults to runtime log threshold `info`. Use `log_level:=debug` to enable runtime debug messages when the build includes them. Set `DRONE_LOG_MIN_SEVERITY` in `.env` and rebuild the image with `./scripts/sim build simulation` to change the compile-time minimum. Valid values are `DEBUG`, `INFO`, `WARN`, `ERROR`, `FATAL`, and `NONE`.

## Scope and verification

`swarm_coordination` defines no peer discovery, allocation, failure detection, or flight behavior. Perception, collision avoidance, multi-drone task allocation, and payload operations are outside the initial vertical slice.

The v1.17 Offboard topic and timestamp behavior follows the [PX4 v1.17 ROS 2 Offboard example](https://docs.px4.io/v1.17/en/ros2/offboard_control). The PX4 DDS configuration is pinned to [PX4-Autopilot v1.17.0](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/uxrce_dds_client/dds_topics.yaml). In the running v1.17 SITL graph, PX4 exposes versioned position, status, and battery topics with a `_v1` suffix. ROS package and action APIs target [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/).

## Project guides

- [GPS solo rebuild and agent handoffs](docs/implementation/GPS-SWARM-REBUILD.md)
- [Solo rebuild integration and qualification record](docs/implementation/GPS-SOLO-INTEGRATION.md)
- [Raspberry Pi runtime image](docs/setup/PI-DOCKER-DEPLOYMENT.md)
- [Codebase tour: ROS 2 and PX4](docs/architecture/CODEBASE-TOUR.md)
- [Native Raspberry Pi setup](docs/setup/HITL-PI-SETUP.md)
- [Architecture diagrams](docs/architecture/README.md)
- [Linux and Docker setup](docs/setup/LINUX.md)
- [Simulation architecture](docs/simulation/HOW-IT-WORKS.md)
- [Simulation fidelity](docs/simulation/SIMULATION-FIDELITY.md)
- [Individual flight tests](docs/testing/README.md)
- [Gazebo world resources](worlds/README.md)
- [Swarm development stages](docs/swarm/SWARM.md)
- [Neovim LSP setup](docs/development/NEOVIM.md)
- [tmux simulation session](docs/development/TMUX.md)
- [VS Code LSP setup](docs/development/VS-CODE.md)
- [Zed LSP setup](docs/development/ZED.md)
- [Repository rules](docs/REPOSITORY_RULES.md)
- [Repository coding rules](CONTRIBUTING.md)
- [Glossary](docs/reference/GLOSSARY.md)
