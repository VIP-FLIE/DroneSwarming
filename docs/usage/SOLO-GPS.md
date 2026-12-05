# Run and inspect a solo GPS mission

## Start Docker and inspect a passive app

From a host terminal at the repository root, start the no-GUI development service and enter its shell.

```bash
docker compose up -d development
docker compose exec development bash
```

Build and launch in that shell. [Linux prerequisites](../setup/LINUX.md)

```bash
cd /workspace
source /opt/ros/jazzy/setup.bash
source /opt/px4_ros2/install/setup.bash
colcon build --symlink-install
source /workspace/install/setup.bash

app_ns=/solo_demo
ros2 launch drone_bringup single_vehicle.launch.py \
  namespace:="$app_ns" vehicle_id:=uav_1 enable_flight_commands:=false
```

Leave the launch in the foreground. Open the second terminal and enter the same Compose service.

```bash
docker compose exec development bash
```

Source the built workspace and use the same namespace when inspecting it.

```bash
source /workspace/install/setup.bash
app_ns=/solo_demo
ros2 node list
ros2 action list -t
ros2 topic echo --once "$app_ns/vehicle_state"
```

- Nodes are `mission_planner`, `mission_execution`, and `vehicle_control` under `/solo_demo`.
- The file endpoint is `/solo_demo/mission_execution/execute_flight_plan`.
- With no controller telemetry, position is invalid and `setpoint_publication_count` is zero.
- Use Ctrl-C to stop the launch. Run `docker compose stop development` on the host to stop the service.

## Build your own launch and file commands

```bash
ros2 launch drone_bringup single_vehicle.launch.py --show-args
```

The form is `ros2 launch PACKAGE FILE name:=value`. Put overrides after the launch filename.

| Setting | What to use |
| --- | --- |
| `namespace` | The ROS address of these three nodes. With `/solo_demo`, add `/solo_demo` before the relative action and topic names. |
| `vehicle_id` | The stable assignment ID from the GeoJSON feature properties. The tracked solo file uses `uav_1`, so keep that ID when changing its ROS namespace. |
| `site_profile` | `vip_windy_solo_v1`, the installed simulation profile referenced by the file. |
| `px4_topic_prefix` | The full root of the connected controller's topics through `fmu`. The standard single-instance PX4 graph uses `/fmu`. |
| `px4_system_id` | The ID reported by the intended PX4 controller. The stock solo scenario uses `1`. |
| `enable_flight_commands` | Use `false` for inspection. Flight-enabled testing requires the commissioned simulation prerequisites below. |

```bash
ros2 run mission_planner validate_flight_plan --help
ros2 run mission_planner submit_flight_plan --help
ros2 run mission_planner convert_flight_plan --help
```

The form is `ros2 run PACKAGE EXECUTABLE [arguments]`. Put the file path and executable options after its name.

| Executable | How to construct the arguments |
| --- | --- |
| `validate_flight_plan` | Supply the GeoJSON filename as the positional argument. The validator checks file syntax and route structure offline. |
| `submit_flight_plan` | Supply the GeoJSON filename and add `--namespace /solo_demo` to reach the matching executor. An omitted namespace addresses the root application. |
| `convert_flight_plan` | Supply the legacy filename, `--context` followed by the context JSON, and `--mission-id` followed by the new ID. Redirect standard output to a new GeoJSON file. |

Paths are resolved in the container shell running the command. The `development` service mounts the repository at `/workspace`. The desktop `simulation` service mounts the shared GPS fixtures and `run-logs` at their corresponding paths under `/workspace`.

## Read and adapt a mission file

Copy the [reference route](../../tests/fixtures/gps_mission/solo.geojson) and validate the copy.

```bash
fixtures=/workspace/tests/fixtures/gps_mission
read -r -p 'New GeoJSON path [/tmp/practice-route.geojson]: ' plan
plan=${plan:-/tmp/practice-route.geojson}
cp -i -- "$fixtures/solo.geojson" "$plan"
ros2 run mission_planner validate_flight_plan "$plan"
ros2 run mission_planner validate_flight_plan "$fixtures/dual.geojson"
```

Start by changing `drone_swarming.mission_id` to a new identifier such as `practice_route`. To shorten this route, change the latitude of both `solo_north` and `solo_hold` from `47.39801` to `47.398`, keeping their longitude and altitude equal. Validate the copy again.

- Keep one assignment and unique feature IDs. Set a contiguous `sequence` starting at 1. Sequence controls the visit order.
- Write each Point as `[longitude, latitude]`. Put height in the feature's `altitude_amsl_m` property and use the installed site's datum.
- Start with one `takeoff` at the pad, include a `goto`, and end with one `land` at the pad elevation. Keep the final airborne target above the landing area. For a `hold`, repeat the preceding fixed target and set `duration_sec`.
- Set a `timeout_sec` for each step. The sum of step budgets must fit `drone_swarming.mission_timeout_sec`. The online planner also checks travel time, site bounds, and the actual starting state.

The dual fixture is valid for offline schema checks. The execution service returns `MULTI_VEHICLE_UNSUPPORTED` for it with zero dispatched flight stages. [Schema and legacy conversion](../../src/mission_planner/README.md)

## Run simulation checks

Use the host terminal at the repository root for these commands. The headless runner uses the same project image and a disposable loopback-only container. It builds the current checkout and writes a new evidence directory. [Build the image](../setup/LINUX.md#build-the-image)

```bash
./scripts/test-workspace sitl passive
./scripts/test-workspace sitl dual
./scripts/test-workspace sitl GPS-10 sih
./scripts/test-torture --case normal_file_cli
```

- `test-workspace sitl` takes a case name and a `calm`, `windy`, or `sih` profile. Passive and dual exercise real PX4 DDS with zero actuation. The `sih` profile runs the PX4 quadrotor simulator without Gazebo or a flight controller.
- `test-torture` accepts `--list` and repeatable `--case` options. `normal_file_cli` observes five completed steps and guarded landing against the synthetic peer.

[Runner commands and verdicts](../testing/GPS-SOLO-RUNNER.md)

The stock DDS-only x500 profile currently blocks active flight at preflight because `NAV_DLL_ACT=2` requires a GCS connection.

An active run requires a commissioned simulation profile, a confirmed pad datum, fresh landed and disarmed telemetry, and PX4 preflight readiness. Use a separate, flight-enabled launch in that qualified simulation environment. The same namespace must appear in the launch settings and the file client command.

```bash
read -r -p 'Application namespace [/solo_demo]: ' app_ns
read -r -p 'GeoJSON path [/workspace/tests/fixtures/gps_mission/solo.geojson]: ' plan
ros2 run mission_planner submit_flight_plan \
  "${plan:-/workspace/tests/fixtures/gps_mission/solo.geojson}" --namespace "${app_ns:-/solo_demo}"
```

Read the run ID, completed-step count and result codes from the final client line. The solo success result reports `completed=5` and `outcome=0`. During an active submission, Ctrl-C requests action cancellation and waits for the terminal result. [Integrated evidence and preflight result](../implementation/GPS-SOLO-INTEGRATION.md)

## Choose a desktop or hardware workflow

The [tmux guide](../development/TMUX.md) shows how to start four sourced shells, choose the desktop startup mode, and run the app and CLI in separate panes. The reproducible DDS-only qualification uses the headless runner above.

[Desktop SITL with a Pi companion](../setup/pi-desktop-sim.md) · [Pi hardware-in-the-loop](../setup/HITL-PI-SETUP.md) · [Physical-flight commissioning](../setup/PHYSICAL-FLIGHT.md) · [Pi runtime image](../setup/PI-DOCKER-DEPLOYMENT.md)
