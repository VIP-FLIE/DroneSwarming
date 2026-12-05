# Test workflows

Run these commands from the repository root on a host with Docker Engine and the Docker Compose plugin. Build the pinned development image once if the local tag is missing.

```bash
docker compose build development
```

| Check | Command | Evidence |
| --- | --- | --- |
| Workspace build and package tests | `./scripts/test-workspace packages` | Clean build, colcon test logs, and verbose test results |
| Synthetic DDS route and rejection cases | `./scripts/test-torture --case normal_file_cli --case dual_rejected` | Real application nodes, synthetic PX4 traffic, ordered action results, and zero-actuation checks |
| Headless PX4 and Gazebo | `./scripts/test-workspace sitl passive` | Real firmware telemetry, DDS traffic, independent Gazebo model poses, and clean shutdown |
| Standalone ROS actions in a running SITL session | `./scripts/test-flights --case FT-00` from the sourced simulation container | Local position, action outcomes, and landing state for one legacy case |

`test-workspace` creates a fresh overlay and prints the host artifact directory under `run-logs/`. The `packages` tier takes no additional arguments. Check `build.log`, `test.log`, `test-result.log`, and the command exit status. Use the [headless qualification guide](GPS-SOLO-RUNNER.md) for case discovery, replay flags, preflight checks, and evidence files. The [solo GPS guide](../usage/SOLO-GPS.md) covers mission file authoring and submission.

## Standalone actions in interactive SITL

The `flight_test` package exercises the existing standalone interfaces in an already running simulator. It uses absolute ROS action names and subscribes to `/vehicle_state`. Use one application instance at the root namespace for these cases. Use the headless runner for geographic file qualification.

Open the desktop simulation session from a host terminal with the [interactive Linux setup](../setup/LINUX.md). The `start` argument starts the DDS agent and PX4 automatically. [tmux pane controls](../development/TMUX.md)

```bash
./scripts/tmux-session start
```

Confirm the simulator shows one X500, PX4 is landed and disarmed, its preflight checks pass, and the session has an operator recovery path. From the **Application Launch** pane, start the root-namespace application with flight commands enabled for this controlled SITL session.

```bash
ros2 launch drone_bringup single_vehicle.launch.py \
  vehicle_id:=uav_1 px4_system_id:=1 px4_topic_prefix:=/fmu enable_flight_commands:=true
```

From the **ROS 2 CLI** pane, check application telemetry and run one case.

```bash
ros2 topic echo /vehicle_state --once
./scripts/test-flights --case FT-00
```

The wrapper accepts `--case FT-00` through `--case FT-06`. It builds through `flight_test` if the package is missing or cannot import. Once the package is installed, use the ROS CLI to show its argument help or choose a new artifact directory.

```bash
ros2 run flight_test flight_test_case --help
ros2 run flight_test flight_test_case --case FT-00
```

| Case | Standalone sequence |
| --- | --- |
| FT-00 | Take off, hover, land |
| FT-01 | Fly the typed launch-relative square, land |
| FT-02 | Follow an outbound and return trajectory, land |
| FT-03 | Cancel an orbit, hold, complete an orbit, land |
| FT-04 | Fly position trajectories along search lanes, land |
| FT-05 | Fly altitude steps, land |
| FT-06 | Cancel local navigation, hold, land |

FT-01 calls `/execute_waypoint_mission`. The other cases use the standalone `/mission_execution/` action endpoints. The headless runner's `FT-06` scenario exercises cancellation during a geographic mission submitted from a file. The two FT-06 commands use different routes and action endpoints.

Each standalone case reports an exit status and records `case-report.md`, `case-result.json`, `action-events.json`, `action-feedback.jsonl`, `vehicle-state.csv`, and trajectory setpoints when applicable. The default destination is `run-logs/<run-id>/flight-tests/FT-XX-<timestamp>-<suffix>/`. The installed ROS command accepts `--artifact-dir` for an explicit new directory. The wrapper adds a console transcript and a status file under `run-logs/<run-id>/console/`.

Wait for landed, disarmed, and outside-Offboard telemetry before starting another case. If a case fails while airborne, use the session's planned recovery procedure and confirm touchdown and disarm before resetting. The standalone command leaves the simulator running. Stop the session and restart it when a fresh PX4 instance or world is required. [Individual flight test criteria](../../src/flight_test/README.md)

## Previous validation records

These records cover older interfaces and launch paths. Use the [solo integration record](../implementation/GPS-SOLO-INTEGRATION.md) for current outcomes.

- [Command architecture validation](COMMAND-ARCHITECTURE-VALIDATION.md)
- [JSON planner validation](JSON-PLANNER-VALIDATION.md)
