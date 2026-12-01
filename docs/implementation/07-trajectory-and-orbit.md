# Optional trajectory and orbit operations

## Issue and evidence

`FollowTrajectory` succeeds when elapsed time reaches the final point and position and requested yaw settle
there. It can miss an intermediate point. A November 13 synthetic case recorded this behavior and the
historical FT-04 SITL run missed the third ordered target by 0.88 m against a 0.75 m criterion. Trajectory
cancellation records a hold target and returns before observing settlement. `OrbitProgress` accumulates
angles without measurement time or displacement plausibility. The teleport probe's result timed out, so the
retained run does not establish a false completed revolution. Orbit recovery can also request Offboard after
the original authority has changed.
[Trajectory visit finding](../testing/torture-findings/03-timed-trajectory-skips-targets.md) ·
[Cancellation finding](../testing/torture-findings/06-trajectory-cancellation-hold.md) ·
[Orbit progress finding](../testing/torture-findings/17-orbit-estimator-progress.md) ·
[Orbit takeover finding](../testing/torture-findings/10-orbit-recovery-after-takeover.md)

## Implementation

1. Keep these capabilities outside the initial native-only profile. Adopt uploaded PX4 waypoints for survey
   routes with required visits and no synchronization constraint. Define the separate use case that requires
   a timed trajectory before enabling it. Preserve application actions and the capability checks in 02.
2. Decide and document whether input points are timed reference samples, required checkpoints, or both.
   Express required checkpoint tolerances and timing allowances explicitly. Track monotonic measured
   progress from ordered telemetry. Compare actual tracking error and ordered visits against declared
   limits, and retain scheduled progress separately in feedback. Bound recovery after excessive deviation or
   missed checkpoints. Final success requires the full measured contract and the current authority and
   settle checks. Euclidean proximity alone does not establish tracking quality or continued control.
3. Evaluate the matching PX4 ROS 2 Interface Library for one local maneuver in SITL. Start with registered
   modes, mode ownership, and the typed position or multicopter Go-to setpoint available in the pinned
   branch. Compare PX4 smoothing and tracking with the current piecewise-linear position setpoints. Pose an
   exact timing requirement before choosing a smoother. Use measured speed, acceleration, tracking error,
   setpoint gaps, and takeover behavior as selection criteria. Stay inside `vehicle_control` and retain the
   running native baseline during evaluation. Verify dependency availability and runtime cost on arm64
   before adopting it. [PX4 control interface](https://docs.px4.io/v1.17/en/ros2/px4_ros2_control_interface)
   · [Release branch](https://github.com/Auterion/px4-ros2-interface-lib/tree/release/1.17)
4. Keep native PX4 Orbit for circular motion. Use the timestamped ordered samples and epoch from 01.
   Evaluate samples in the valid radius and altitude band. Publish measured progress in the requested
   direction. Bound arc or displacement using elapsed sample time, the commissioned speed envelope and
   measured estimator uncertainty. Handle long gaps, jitter at the wrap boundary, loss of heading when
   required, and frame resets without crediting unverified arcs. Confirm measured completion and the
   authorized hold from 02 before reporting success.
   [PX4 Orbit mode](https://docs.px4.io/v1.17/en/flight_modes_mc/orbit)
5. Reuse one settled-hold postcondition when the local API promises hold after cancellation. Measure
   position and horizontal and vertical speed with advancing valid samples through the settle interval. Keep
   the action in cancellation handling while the aircraft is braking. An externally selected mode, lost
   supervisor, invalid frame, or expired settle budget returns the matching handoff state through 06. Never
   reacquire a mode for an operation that lost authority.

## Acceptance tests

| Test | Required assertion |
| --- | --- |
| Trajectory starts and ends at the same point while the aircraft stays still | A missed required intermediate visit prevents success. A valid trajectory visits all required checkpoints in order |
| FT-04 on the pinned simulator with predeclared tolerances | Report visits, cross-track error, maximum speed, acceleration, elapsed time, real-time factor, and any changed limits. Recovery landing does not convert a missed route into a pass |
| Position resets, telemetry gaps, fast simulated angular jumps, duplicate samples, wrapped angles and valid orbit | No unsupported progress from gaps, jumps, or old samples. Include a valid independently measured orbit and give timeout probes enough time for bounded hold recovery |
| Cancel while moving, cancel during handoff, pilot takeover, failsafe during Orbit, and stopped executor | Verify actual handoff and physical settle independently from ROS results. No command restores an externally selected mode |
| Optional capabilities disabled | All public and internal requests are rejected without flight side effects. The native waypoint route still passes |

## Orbit progress checkpoint

The simulation profile requires advancing PX4 estimator timestamps for revolution tracking in one
connection epoch and frame revision. Gaps over 250 ms, missing timestamps, and positions outside the
orbit band break continuity. In-band steps exceeding the configured speed ceiling times elapsed sample
time plus 0.10 meters, or exceeding 90 degrees, fail the action before crediting angular travel.

The position allowance is provisional. Measured estimator uncertainty, velocity consistency, pinned
PX4 SITL ground truth, and physical release remain qualification work. At `c9cd3a2`, FT-03 completed
a measured orbit in the pinned simulator after a separately canceled orbit. The canceled hold drift
was 0.239 m, measured signed angular progress on the completed orbit was 6.350 rad, and radial
error was 0.349 m at the 95th percentile. The case landed and disarmed.
Evidence is under `run-logs/qualification/frame-and-orbit-c9cd3a2/`.

## Timed trajectory checkpoint

The simulation action treats every input point as a timed reference and a required checkpoint. It
credits at most one checkpoint from each advancing estimator sample. The measured position must be
within the action's position tolerance from 0.5 seconds before to 1.5 seconds after the scheduled
time. The schedule starts after PX4 grants Offboard authority. The outer action timeout still
includes the authority handoff.

The trajectory fails after a missed checkpoint, a gap above 250 ms between estimator samples, or
tracking error above 2 m for 0.5 seconds. A missed checkpoint or sustained tracking error attempts
a measured recovery hold only within existing Offboard authority. Final success requires all
checkpoints and 0.5 seconds of advancing samples within the position, velocity and requested
yaw tolerances. Cancellation uses the same measured hold criteria as navigation. Feedback shows
scheduled elapsed time and the measured checkpoint count.

FT-04 uses the existing 0.75 m endpoint and 1.5 m cross-track assertions. The 2 m/s, 2 second dwell
schedule at `16d83cc` triggered the measured 2 m tracking-error limit on the first leg. The
controller confirmed Offboard recovery hold, and the runner landed afterward. The earlier 3 m/s,
1 second dwell result remains in the test history. The bounded 1 m/s schedule keeps the same
geometry, error assertions and 2 second endpoint dwells. FT-04 records elapsed time, measured speed
and sampled acceleration.

FT-02 retains its 12 m out-and-back route, 1.5 m path corridor, 0.5 m action tolerance and 0.2 rad
yaw tolerance. The 3 m/s reference at `58dee8d` exceeded the same 2 m sustained tracking guard.
The controller confirmed a recovery hold, and the test runner landed. The revised simulation
fixture uses a 0.8 m/s reference, time to stop before the turn, and a timed half-turn before returning.

At clean `2d0a7fc`, FT-04 passed all five ordered endpoint assertions, with a maximum endpoint
error of 0.731 m and maximum moving cross-track error of 0.731 m. The 54.4 second trajectory reached
1.105 m/s and 0.725 m/s² sampled acceleration. The case observed landing and disarm. Seven
synthetic regressions passed for the missed visit, frame and heading loss, measured cancellation
and orbit progress.

At clean application revision `58dee8d` with observer `a8f0ea1`, FT-04 passed all five ordered
endpoints and landed and disarmed. The maximum endpoint error was 0.735 m against 0.75 m, and
the maximum moving cross-track error was 0.718 m against 1.5 m. The trajectory ran for 54.60 s,
reached 1.116 m/s, and recorded 0.750 m/s² maximum sampled acceleration.

Gazebo published 531 unpaused native statistics samples within that trajectory's feedback
interval. The first and last samples spanned 54.220 s of simulation time and 54.258430 s of
Gazebo real time, yielding a real-time factor of 0.999292. The observation uses Gazebo's
`WorldStatistics.sim_time` and `real_time` fields. Evidence is under
`run-logs/qualification/ft04-gazebo-timing-a8f0ea1/`.

## PX4 ROS 2 Interface Library availability

The pinned Linux amd64 image contains PX4's interface-library documentation. The image and built
`58dee8d` workspace have no `px4_ros2_cpp` package. The local package index and source checkout scan
found no matching library usable for an offline build. The SITL comparison and arm64 dependency and
runtime-cost checks remain pending on access to the matching `release/1.17` source. The inventory
logs are in the FT-04 timing evidence directory.

## Repository changes

- Update `vehicle_control/src/trajectory.cpp`, `orbit_progress.cpp`, the action implementations and source
  interfaces as needed. Extend `test_trajectory.cpp`, `test_orbit_progress.cpp`, seeing pipeline and vehicle
  cases, and `flight_test` measurements. Preserve the known FT-04 evidence and the unresolved original
  teleport verdict.
- Update [vehicle control](../../src/vehicle_control/README.md),
  [mission execution](../../src/mission_execution/README.md), [coordinates](../architecture/COORDINATES.md),
  [flight tests](../testing/README.md), and the architecture mode table. Label orbit and timed trajectory
  examples with the required capability profile and update their success and cancellation descriptions.
- Add a dependency only after the measured comparison. Pin the selected interface-library revision against
  PX4 and `px4_msgs` v1.17.0. Declare it in the relevant package metadata and verify Linux, Mac ARM64
  simulation and native Pi builds with the optional profile. Keep simulator and profiling tools outside the
  Pi runtime.
