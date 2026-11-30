# Individual flight tests

The [flight test guide](../../docs/testing/README.md) gives the setup, run, reset, and log
inspection commands. Each case sends command actions exclusively to `mission_execution` in an already running PX4 SITL
simulation. The package does not start, stop, or reset PX4, Gazebo, or the application.

Run one case from pane 3 of `scripts/tmux-session` or `scripts/tmux-session start`:

```bash
./scripts/test-flights --case FT-00
```

The script builds `flight_test` and its dependencies inside the simulation container if the
package is missing or cannot import. Once it is installed, the ROS command also runs one case:

```bash
ros2 run flight_test flight_test_case --case FT-00
```

Each invocation writes a separate directory under the active run's `flight-tests/` directory.
The runner records `vehicle-state.csv`, `commanded-trajectory.csv`, `action-events.json`,
`assertions.json`, `case-result.json`, and `case-report.md`. The `DRONE_RUN_DIR` environment
variable selects the active run. A caller may provide `--artifact-dir` to the ROS command to
create one explicitly named directory.

Select one configured aircraft by ROS namespace:

```bash
./scripts/test-flights --case FT-01 --namespace /uav_1
```

The namespace scopes the telemetry subscription and all action clients. The runner records it in
the case results and places named aircraft cases under `flight-tests/aircraft/<namespace>/`.
Each aircraft has its own case lock within the simulation run.

| Case | Flight sequence |
| --- | --- |
| FT-00 | Take off, hover, land |
| FT-01 | Fly the launch-relative square mission, land |
| FT-02 | Visit an outbound point, hold it, turn, return, land |
| FT-03 | Cancel an orbit, hold, complete an orbit, land |
| FT-04 | Fly search lanes, land |
| FT-05 | Fly altitude steps, land |
| FT-06 | Cancel navigation, hold, land |
| FT-07 | Fly forward, return to a fixed GPS target, move north, land |

Every operation below follows `flight_test -> mission_execution -> vehicle_control`. FT-01 uses
`execute_waypoint_mission`; its takeoff, waypoints, and landing execute through one uploaded `FlyMission` child, without an Offboard stream. FT-00 uses
`mission_execution/takeoff` and `mission_execution/land`. FT-02, FT-04, and FT-05 add
`mission_execution/follow_trajectory`. FT-03 adds `mission_execution/orbit_point`, including its
cancellation and confirmed hold recovery. FT-06 adds `mission_execution/navigate_to`, including
cancellation and the continuing hold/setpoint checks. Every recovery landing uses
`mission_execution/land`, which can interrupt an unfinished request.

The runner's direct `VehicleState` subscription records read-only telemetry for metrics and
assertions. Position, yaw, validity flags, timestamps, and setpoint counts remain unchanged.
Measured state may inform the next test intent; that intent still enters mission execution.
The runner creates no clients for `vehicle_control/*`.

The runner waits for fresh estimator telemetry, a known connection epoch, valid landed and disarmed observations, and the required action servers in the selected namespace before sending the first goal. The estimator frame is `local_enu` at the root and `<namespace>/local_enu` for a named aircraft. Each case checks its own measured outcomes and ends landed, disarmed, and
outside Offboard. Explicit landing and FT-01 wait up to 15 seconds after the action result for
the independent state topic to confirm all three conditions. A failed case attempts a landing action if the vehicle is airborne or remains in
Offboard. The next case can use the same running simulation; its takeoff action starts a new
one-second setpoint prestream and requests Offboard when needed.

FT-02 and FT-03 wait for valid yaw after takeoff before requesting yaw control. The wait ends after
15 seconds if PX4 does not report yaw validity. FT-04 and FT-05 command position trajectories
without yaw control. Flight results are written to the host-mounted run directory with
host-readable directory permissions.

FT-02 checks a 1.5-meter corridor around the outbound and return path, visits to both endpoints
in order within 0.75 meters, and a 5-meter-per-second observed horizontal speed ceiling. The
`FollowTrajectory` action checks its final position and requested yaw tolerance. The runner records
the horizontal landing offset from the starting position. It does not require a specific stopping
time or deceleration profile.

FT-03 records radial and heading error distributions. The `OrbitPoint` action enforces its orbit
progress and requested center-facing yaw tolerance. FT-05 records climb and descent settling
durations without requiring a fixed settling time.

FT-03 uses a virtual `local_enu` orbit center. The default `vip_windy` world has no building fixture or
contact monitor. The case makes no building-clearance or collision-safety claim.

Telemetry CSV output records geographic validity, latitude, longitude, AMSL altitude, uncertainty, connection epoch, local and heading revisions, PX4 sample timestamp, battery validity, and explicit mode and touchdown validity alongside local ENU measurements. A connection or frame change ends a case that uses local measurements. Relative mission input compiles into geographic targets. Standalone trajectory cases retain local ENU coordinates.

FT-07 takes off, flies 3 meters forward at the captured heading, returns to an exact GPS/AMSL target captured after takeoff, moves 2 meters north, and lands. Each observed endpoint must be within 0.75 meters. Run it with `./scripts/test-flights --case FT-07`. Geographic coordinates, frame revision, and local meter measurements are recorded in the telemetry CSV.


## Headless native-mission verification

Run `./scripts/test-workspace sitl` at the host checkout after building the project image. The
isolated container runs FT-01 with the native capability profile, headless Gazebo, PX4, the XRCE
agent and a loopback GCS heartbeat. It captures `/vehicle_state` in rosbag2 alongside the existing
flight-case reports and PX4 ULogs. The per-case console files record the runner command, ROS
domain, middleware, overlay path, executable hash and exit status. [Test tiers](../../docs/testing/README.md#isolated-verification-tiers)
