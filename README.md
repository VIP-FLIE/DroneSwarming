# DroneSwarming

ROS 2 control software for PX4 search-and-rescue drones. The project targets Ubuntu 24.04, ROS 2 Jazzy, PX4 v1.17.0, and matching `px4_msgs` v1.17.0. Use the Docker environment for SITL and Gazebo. Use the [native Raspberry Pi guide](docs/setup/HITL-PI-SETUP.md) to build the same application packages on a 64-bit Ubuntu 24.04 companion computer.

## Start here

For the no-GUI happy path, start the development container from the repository root.

```bash
docker compose up -d development
docker compose exec development bash
```

The [solo GPS usage guide](docs/usage/SOLO-GPS.md) covers the workspace build, passive launch, GeoJSON editing and validation, namespace and DDS settings, and how to choose a test command.

| Workflow | Guide |
| --- | --- |
| Desktop Gazebo and tmux | [Linux setup](docs/setup/LINUX.md) and [tmux panes](docs/development/TMUX.md) |
| Software-in-the-loop and synthetic DDS tests | [Qualification runner](docs/testing/GPS-SOLO-RUNNER.md) |
| Raspberry Pi with desktop simulation | [Pi companion and desktop SITL](docs/setup/pi-desktop-sim.md) |
| Pixhawk 6X running PX4 v1.17.0 with simulated sensors | [Pi HITL and Ethernet setup](docs/setup/HITL-PI-SETUP.md#commission-a-true-hitl-bench) |
| Raspberry Pi container | [Native arm64 image, startup and torture tests](docs/setup/PI-DOCKER-DEPLOYMENT.md) |
| Physical flight | [Commissioning and qualification](docs/setup/PHYSICAL-FLIGHT.md) |

## Solo GeoJSON mission

The [reference route](tests/fixtures/gps_mission/solo.geojson) uses `uav_1` and the `vip_windy_solo_v1` simulated site. Its five steps are takeoff, outbound navigation, settled hold, return, and guarded landing. The [dual fixture](tests/fixtures/gps_mission/dual.geojson) is valid for offline schema checks and fails execution with no actuation. [Author and submit a plan](docs/usage/SOLO-GPS.md#read-and-adapt-a-mission-file)

The installed file client completed the route against the synthetic DDS peer. Stock DDS-only PX4 SITL passed passive startup and assignment rejection. Physical motion in SITL remains blocked by the GCS-dependent stock preflight check. [Verification record](docs/implementation/GPS-SOLO-INTEGRATION.md)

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

- File clients submit to `/mission_execution/execute_flight_plan` under the application namespace. The executor validates and sequences geographic actions. [File contract](src/mission_planner/README.md)
- Standalone clients use `/execute_waypoint_mission` or `/mission_execution/{takeoff,navigate_to,follow_trajectory,orbit_point,land}`. The executor owns the internal `vehicle_control/*` actions. [Action contracts](src/mission_execution/README.md)
- Local actions and telemetry use ENU in meters. The PX4 adapter maps east, north, up to north, east, down. The PX4 topic prefix and application namespace are independent. [Architecture](docs/architecture/README.md)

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
