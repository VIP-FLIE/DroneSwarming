# Run individual flight tests

The [blind node torture suite](../../tests/blind_torture/README.md) runs planner, executor, and vehicle-control processes headlessly with synthetic ROS peers in an isolated container. It requires no PX4 or Gazebo process and records malformed-input, concurrency, cancellation, telemetry, and resource-budget results.

The [torture-test findings and proposed fixes](torture-findings/README.md) record observed failure
modes, source locations, root causes, and verification plans for each issue.

Each flight test sends ROS actions through `mission_execution` to `vehicle_control` in the normal PX4 SITL session. The flight
command runs one case and records its telemetry, action results, and assertions. The existing
simulation session runs Gazebo, PX4, the XRCE-DDS Agent, and the application. QGroundControl runs
on the host.

FT-01 executes an uploaded PX4 mission and requires the MAVLink link on UDP 14540 and a valid global reference. Other cases use experimental standalone Offboard operations under the [supervised Offboard simulation profile](../../src/drone_bringup/README.md). The same executor renews confirmed holds between test steps. See [onboard missions](../architecture/PX4-ONBOARD-MISSIONS.md) for setup and cancellation behavior.

## Isolated verification tiers

[Implementation and qualification report](IMPLEMENTATION-VALIDATION.md)

Build the pinned image and run the package tests from the checkout.

```bash
docker compose build development
./scripts/test-workspace packages
```

The package tier rebuilds a source snapshot in a fresh container. The launch tests use the ROS 2
Jazzy domain allocator and localhost discovery. Build logs, package test logs and xUnit reports
are written to `run-logs/packages-test-<timestamp>-<suffix>/`.

Run the [blind](../../tests/blind_torture/README.md) and
[seeing](../../tests/seeing_torture/README.md) synthetic tiers with no PX4 or Gazebo process.

```bash
./scripts/test-workspace blind
./scripts/test-seeing-torture --case positive_control --case supported_load --trace-rmw
```

`--case flood` replays the unpaced bursts, including measured reply gaps. The
[load validation record](OVERLOAD-VALIDATION.md) records the paced and unpaced results.

Run the native square mission with real PX4 and Gazebo in a private, networkless container.

```bash
./scripts/test-workspace sitl
```

The headless tier uses 4 CPUs, up to 5 GiB of memory, Gazebo software rendering, and a loopback
MAVLink ground-station heartbeat. The default FT-01 case uses the `native` flight capability profile.
Select an experimental case with `./scripts/test-workspace sitl --case FT-00`. Cases FT-00 and FT-02
through FT-07 use `offboard_simulation`. PX4 uses its normal arming checks and failsafes. The tier captures application and
simulator logs, a targeted `/vehicle_state` rosbag2 recording, action results, and PX4 ULogs under
`run-logs/sitl-test-<timestamp>-<suffix>/`. The package, synthetic, and headless tiers use separate
containers. Hardware qualification requires the evidence in the [readiness review](SINGLE-DRONE-READINESS.md).

`./scripts/check-doc-links` verifies repository-relative documentation targets and headings. It
counts references under ignored `run-logs/` and the generated diagram directory separately.

### PX4 recovery scenarios

Run each case in the same isolated headless tier.

```bash
./scripts/test-workspace sitl --case RECOVERY-01
./scripts/test-workspace sitl --case RECOVERY-02
./scripts/test-workspace sitl --case RECOVERY-03
./scripts/test-workspace sitl --case RECOVERY-04
./scripts/test-workspace sitl --case RECOVERY-05
./scripts/test-workspace sitl --case RECOVERY-06
```

| Case | Injected fault | Required PX4 and application observations |
| --- | --- | --- |
| RECOVERY-01 | Pause the application process group in airborne Mission, then terminate and restart it. Keep the XRCE agent and simulated ground station running. | Mission remains active during the pause. Independent MAVLink Hold settles. The restarted application observes Hold without setpoints and rejects a new ROS flight goal. Independent MAVLink Land ends in ground detection and disarm. |
| RECOVERY-02 | Terminate the XRCE agent in airborne Mission. Keep the application and simulated ground station running. | The application invalidates PX4 status. MAVLink independently observes continued Mission, observes Hold after issuing the mode request, and confirms Land, ground detection, and disarm. |
| RECOVERY-03 | Terminate the application and stop the simulated ground-station heartbeat in airborne Mission. | With the data-link-loss profile below, PX4 enters armed Land with a failsafe active, then reports ground detection and disarm. |
| RECOVERY-04 | Use simulated battery drain with a 34 s discharge interval and a 0% minimum. | PX4 records a critical battery warning, switches to failsafe Land, detects ground, and disarms. |
| RECOVERY-05 | Introduce a 22 m horizontal fence after PX4 accepts the mission and is airborne. | PX4 reads back the fence, records a fence breach, selects failsafe Land, detects ground, and disarms. |
| RECOVERY-06 | Stop the simulated MAVLink manual control input in airborne Mission while still transmitting ground-station heartbeats. | PX4 records manual-control loss, selects failsafe Land, detects ground, and disarms. |

The recovery scenarios use the `native` profile and a 6 m relative takeoff for the uploaded
waypoint mission. A loopback MAVLink peer observes PX4 system 1 and supplies a simulated ground
station while enabled. RECOVERY-03 sets `COM_DL_LOSS_T=5` seconds and `NAV_DLL_ACT=3` (Land) for that
simulation. RECOVERY-04 sets `SIM_BAT_DRAIN=34`, `SIM_BAT_MIN_PCT=0`, and `COM_LOW_BAT_ACT=2`
(Land). RECOVERY-05 uses `GF_ACTION=5` (Land) and sets `GF_MAX_HOR_DIST=22` m after arming.
RECOVERY-06 uses `COM_RC_IN_MODE=1`, `COM_RCL_EXCEPT=0`, and `NAV_RCL_ACT=3` (Land).
Readback also records the actual failsafe and disarm delays, Offboard loss action, manual control
selection, and cruise and landing speeds. PX4 preflight checks remain enabled.

The runner bounds horizontal distance from the starting position to 75 m and the Hold window to
2 m of horizontal drift after settling below 0.5 m/s. It records fault and command times,
position, mode and landed observations from MAVLink, parameter readback, process logs, and a
verdict. The headless tier also archives the application-state bag and PX4 ULog. RECOVERY-03
through RECOVERY-06 require the ULog to confirm the specific firmware fault and its subsequent
armed failsafe Land mode. Keep these simulation thresholds separate from the aircraft flight card.

### Native mission identity and start denials

```bash
./scripts/test-workspace sitl --case NATIVE-01
./scripts/test-workspace sitl --case NATIVE-02
```

NATIVE-01 exercises the standard PX4 mission service through an isolated ground-station endpoint.
It requests a same-count route replacement in airborne Mission and records the firmware acknowledgment,
stored IDs, and independent physical recovery. It uploads identical stored content on the ground and
observes an idle companion restart with flight commands enabled.

NATIVE-02 runs with `MIS_TKO_LAND_REQ=3` and `COM_ARMABLE=0`. It exercises a missing landing item,
a valid stored route with arming disabled, and a competing upload while the ground-station transfer remains
open. The vehicle must remain disarmed and out of Mission.

The runner generates a MAVLink 2 dialect from the pinned firmware's bundled XML to capture plan IDs. It
retains `mission-progress.json`, `independent-px4.jsonl`, application logs, the state bag, and PX4 ULog.
Both cases run with PX4 checks active in the networkless simulation container.

### Diagnostic builds

Run teardown and numeric-conversion investigations in separate disposable workspaces. Use
`-DCMAKE_CXX_FLAGS="-g -fno-omit-frame-pointer -fsanitize=address"` for AddressSanitizer.
Use `-DCMAKE_CXX_FLAGS="-g -fno-omit-frame-pointer -fsanitize=undefined,float-cast-overflow -fno-sanitize-recover=all"`
for UBSan. The project image's GCC accepts the conversion sanitizer as a separate option.
Set `ASAN_OPTIONS=abort_on_error=1:symbolize=1` or
`UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1` for the corresponding test process. Save
each process's stderr and status beside its build and package test logs.

The November 30 image controls used separate binaries. An intentional out-of-range stack array
read returned status 134 and a symbolized AddressSanitizer report. An intentional `1e300`
floating-point-to-integer conversion returned status 1 and a symbolized UBSan report. The
control results establish instrumentation availability. Distribution overlays and onboard
deployments use the standard build settings.

## Start the simulation

Start QGroundControl on the host with UDP auto-connect enabled. Start the normal simulation
session:

```bash
./scripts/tmux-session
```

Creating the session builds every workspace package, including `flight_test`, before opening the
four sourced container shells.

In pane 0, start the XRCE-DDS Agent:

```bash
./scripts/xrce-agent
```

In pane 1, start PX4 SITL with Gazebo:

```bash
./scripts/px4-sitl
```

Confirm that Gazebo shows the X500 and QGroundControl shows the vehicle with updating telemetry and passing PX4 preflight checks. In the application pane, launch the flight-enabled application:

```bash
ros2 launch drone_bringup single_vehicle.launch.py enable_flight_commands:=true flight_capability_profile:=native
```

Use the native example for FT-01. For experimental standalone cases in isolated SITL, use the bringup instructions for private socket setup. Check the `vehicle_control` startup diagnostics for the effective profile and master switch.

## Run one flight

From the sourced container shell in pane 3, run one case:

```bash
./scripts/test-flights --case FT-01
```

The script uses `DRONE_RUN_ID` from the container shell. If `flight_test` is absent from the
container's ROS install or cannot import its dependencies, the script builds the package and its
dependencies from the mounted source before running the case. The script leaves the simulation
and QGroundControl running after the flight.

The full workspace build installs `flight_test`. The ROS command also runs one case:

```bash
ros2 run flight_test flight_test_case --case FT-01
```

Both commands use `DRONE_RUN_DIR` supplied by `scripts/sim-shell` and create a new
`flight-tests/FT-01-<UTC timestamp>-<suffix>/` directory for every invocation.

| Case | Flight sequence |
| --- | --- |
| FT-00 | Take off, hold position, land |
| FT-01 | Execute the four-waypoint square mission and land |
| FT-02 | Visit an outbound point, hold it, turn, return, land |
| FT-03 | Cancel an orbit, hold, complete an orbit, land |
| FT-04 | Fly search lanes and land |
| FT-05 | Fly altitude steps and land |
| FT-06 | Cancel navigation, hold position, land |
| FT-07 | Fly forward, return to a fixed GPS target, move north, land |

FT-01 uses `/execute_waypoint_mission`. The other operations use
`/mission_execution/{takeoff,navigate_to,follow_trajectory,orbit_point,land}` with their existing
action types. Cancellation and recovery landing use the same mission-execution boundary.
The runner subscribes directly to `/vehicle_state` for read-only measurements. It has no
vehicle-control command clients.

The routine smoke flights are FT-00, FT-01, and FT-06. The stress flights are FT-02 through FT-05.
Run each case with its own command. A failed case reports a nonzero exit status and attempts to
land when the vehicle is airborne.

FT-02 commands a heading change through `FollowTrajectory.control_yaw`. FT-03 requests
center-facing yaw through `OrbitPoint.face_center`. Both cases wait up to 15 seconds after takeoff
for valid yaw telemetry before sending the heading command. FT-04 and FT-05 command position
trajectories with yaw control disabled. A case attempts to land if a required yaw estimate remains
invalid.

Headless FT-04 records Gazebo Transport `/world/vip_windy/stats` in
`console/gazebo-world-stats.log` as CSV. Use the first and last native samples within the
`follow_trajectory` feedback interval to divide the change in Gazebo simulation time by the
change in Gazebo real time. The monotonic receive column aligns the native samples with
`action-feedback.jsonl`.

FT-02 passes when the trajectory action succeeds, the vehicle visits the outbound and return
positions in order within 0.75 meters, stays within 1.5 meters of the three-dimensional path,
remains below 5 meters per second horizontal speed, and lands. The speed ceiling detects gross
overspeed relative to the 12-meter, 4-second outbound position schedule. Stopping time and
deceleration are not pass or fail criteria. The case records horizontal landing offset from its
starting position. `Land` has no target position, so this offset is diagnostic.

FT-03 records observed radial and heading errors. The orbit action enforces its requested yaw
tolerance and requires plausible travel between advancing estimator samples followed by settled
Offboard hold. Separate synthetic cases exercise an ordered revolution and a 45-degree position
jump with zero reported velocity. [Seeing headless fault scenarios](../../tests/seeing_torture/README.md)

FT-05 records climb and descent settling durations and checks that the commanded altitudes were
reached in order.

After editing flight control or ROS interfaces, stop the application, rebuild the affected
packages, source the install, and restart the application before the next case:

```bash
colcon build --symlink-install --packages-up-to flight_test vehicle_control mission_execution drone_bringup
source /workspace/install/setup.bash
```

## Reset before the next flight

Wait for the case to report landed and disarmed. If it remains airborne, land it through
QGroundControl before resetting. From a host terminal, close the simulation tmux session and
start a new one:

```bash
tmux kill-session -t drone-swarming
./scripts/sim stop
./scripts/tmux-session
```

QGroundControl stays open. Stopping the simulation container ends its PX4 and Gazebo processes.
The new session creates a new run ID. Start the Agent and PX4 in panes 0 and 1, launch the
flight-enabled application in pane 2, confirm QGroundControl has reconnected, then run the next
case. The flight-test command does not reset or restart the simulation.

## Read the result

The run is stored under `run-logs/<run-id>/`:

The simulation container bind mounts this directory from the host. New flight result directories
have mode `0755` so the host user can read their files.

- `flight-tests/FT-XX-<UTC timestamp>-<suffix>/case-report.md` records the case result and
  assertions.
- `flight-tests/FT-XX-<UTC timestamp>-<suffix>/case-result.json` records the action outcomes,
  measurements, and recovery status.
- `flight-tests/FT-XX-<UTC timestamp>-<suffix>/action-events.json` records complete action
  results, including measured position and yaw errors when the action provides them.
- `flight-tests/FT-XX-<UTC timestamp>-<suffix>/action-feedback.jsonl` records timestamped
  action feedback, including trajectory tracking error and orbit radial and yaw error.
- `flight-tests/FT-XX-<UTC timestamp>-<suffix>/vehicle-state.csv` records position, velocity,
  yaw, armed state, Offboard state, and landed state.
- `flight-tests/FT-XX-<UTC timestamp>-<suffix>/commanded-trajectory.csv` records trajectory
  setpoints when the case uses them.
- `console/` stores terminal output. `scripts/test-flights` saves a flight console log and exit
  status file.
- `ros/` stores ROS node logs. `px4/log/` stores PX4 ULogs.

The `vehicle_control` node logs rejected goal values and telemetry freshness. Failed action
results include measured progress, PX4 state, and applicable tolerances.

PX4 may reject arming when a preflight check fails. Check the PX4 console log and QGroundControl's
vehicle status. QGroundControl uses host UDP port `14550`; the flight command does not reserve
that port.

## Run package tests

Run the ROS package tests in the simulation container:

```bash
./scripts/sim-shell bash -lc 'colcon test --packages-up-to flight_test vehicle_control mission_execution drone_bringup && colcon test-result --verbose'
```

FT-03 orbits a virtual `local_enu` point. The default `vip_windy` world has no building fixture or
contact monitor. The case does not report building clearance or collision safety.

## Earlier onboard-backend validation

Validation on November 18, 2026 used PX4 v1.17.0, the project `vip_x500` model, and the default `vip_windy` world with 5 m/s wind. Preflight checks, failsafes, and flight-test tolerances remained enabled. The Docker image built with strict compiler diagnostics. Both the development workspace and an isolated container from the finished image passed 126 tests with zero errors, failures, or skips.

| Flight check | Result |
| --- | --- |
| FT-00 hover and landing | Passed |
| FT-01 uploaded square | Passed |
| FT-02 timed position and yaw | Passed |
| FT-03 finite orbit | Failed when heading validity dropped; recovery landing completed |
| FT-04 timed search lanes | Failed the ordered target-visit check; recovery landing completed |
| FT-05 altitude steps | Passed |
| FT-06 navigation cancellation | Failed the hold-drift check; recovery landing completed |
| JSON six-waypoint lawnmower | Passed |
| JSON circle | Passed uploaded takeoff, Hold-to-Offboard orbit handoff, and landing |
| Native mission interruption | Passed cancellation to Hold, zero application mission setpoints, navigation handoff, and landing preemption |
| Vehicle-control process termination | PX4 completed the stored route, landed, and disarmed |

FT-03 recorded 126 invalid heading-for-control samples during the failing orbit interval. FT-04's closest distance to its third ordered target was 0.87 meters. FT-06 measured 3.027 meters of hold drift against a 0.750-meter limit. These were the unresolved results before the coordinate migration. Current results and remaining limitations are recorded in [coordinate migration validation](COORDINATE-MIGRATION.md).

The process-loss check terminated only vehicle control with SIGKILL. Independent PX4 telemetry measured a 0.143-meter minimum horizontal waypoint error before landing. QGroundControl and the DDS agent remained running. This check does not cover complete companion-computer power loss.

Local evidence is stored under `run-logs/20261118T221233Z/`, including flight reports, ULogs, `onboard-process-loss.json`, validation scripts, and workspace/image test logs. Run artifacts are ignored by Git and are not included in a fresh clone.

Physical Raspberry Pi builds, HITL, hardware flight, multi-vehicle PX4 routing, complete Pi power loss, and native ROI heading behavior remain unvalidated. ROS pause/resume, airborne mission replacement, and perception-driven rejoin are unimplemented.

FT-07 takes off, flies 3 meters forward at the captured heading, returns to an exact GPS/AMSL target captured after takeoff, moves 2 meters north, and lands. Each observed endpoint must be within 0.75 meters. Run it with `./scripts/test-flights --case FT-07`. Geographic coordinates, frame revision, and local meter measurements are recorded in the telemetry CSV.

FT-06 now checks that navigation cancellation returns after a settled hold, including horizontal speed at most 0.3 m/s. The action has a 12-second hold-confirmation deadline; the test waits up to 15 seconds for its canceled result. The 0.75-meter drift limit is unchanged.

## Coordinate migration validation

The [migration validation record](COORDINATE-MIGRATION.md) records package tests, isolated PX4 flights, native JSON routes, clean-image checks, and remaining limits for the geographic coordinate contracts.
