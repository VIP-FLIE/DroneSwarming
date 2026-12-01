# Timed trajectory can succeed after missing an intermediate target

## Issue

`FollowTrajectory` reports success when the vehicle settles near the final point after the schedule ends. A flight can meet that condition while missing an intermediate point. This affects timed local trajectories, including surveyed search lanes with required visits.

## Failure mode and location

The November 13 test held the synthetic vehicle near the shared first and final point. The intermediate point was never visited and the action still succeeded. In a separate PX4 SITL flight, FT-04 missed its third ordered target by 0.88 m against a 0.75 m acceptance limit, then completed recovery landing. [Synthetic case](../../../run-logs/torture/verified-20261113-s1731/report.md#L27) · [SITL record](../COORDINATE-MIGRATION.md#flight-cases)

`execute_follow_trajectory` advances the setpoint on elapsed time and starts a success dwell only after elapsed time reaches the last point. It records tracking error as feedback without testing intermediate visits. `interpolate_trajectory` generates a continuous position schedule with velocity discontinuities at piecewise-linear corners. The waypoint acceleration check approximates changes between segment velocities. It does not make the commanded curve acceleration-continuous. [Trajectory action](../../../src/vehicle_control/src/vehicle_control_node.cpp#L1315) · [Validation and interpolation](../../../src/vehicle_control/src/trajectory.cpp)

## Root cause

Time in the command schedule and measured progress through the route are independent. The result uses schedule completion and final position. It has no state for required visits, their order, or excessive tracking loss. The interpolator and validator can also accept a schedule whose corner behavior the aircraft cannot track within the test tolerance. PX4 defines position-control setpoints as inputs to its controller and requires kinematically feasible commands. [PX4 TrajectorySetpoint](https://raw.githubusercontent.com/PX4/px4_msgs/release/1.17/msg/TrajectorySetpoint.msg)

## Proposed fix

1. Specify the trajectory contract. Preserve elapsed-time scheduling for timed commands. For required visits, record the next expected index and require observed positions inside the defined horizontal and vertical tolerance or existing three-dimensional radius. Define the allowable arrival window relative to each scheduled time. Define whether every input point is required or an interface field identifies required checkpoints. The current examples and FT-04 treat listed lane endpoints as required.
2. Advance at most one ordered checkpoint on qualifying observed samples by default. Handle repeated and overlapping points explicitly. A sample at the final point cannot count skipped earlier points. Use distinct source samples and cap any interpolation between samples by a measured maximum gap and a plausible segment. An estimator reset invalidates the procedure independently of position.
3. On expired checkpoint or sustained excessive tracking error, report the failing checkpoint, time, closest distance, and maximum tracking error. Apply the bounded recovery policy while authority is still present. Require all visits, final settle, and current PX4 authority for success. Keep scheduled time and verified visit count separately in feedback.
4. Reconcile schedule feasibility before changing FT-04 tolerances. Capture commanded position, measured position and velocity, PX4 constraints, wind, and timing. First adjust the route schedule to match tested acceleration and clearance. If fixed timestamps are operationally required, generate and validate a continuous trajectory with bounded speed and acceleration before dispatch. Use native PX4 waypoints for untimed routes with native mission semantics. [PX4 multicopter Mission mode](https://docs.px4.io/v1.17/en/flight_modes_mc/mission)

## Verification

- Retain the intermediate-miss case and add reverse-order, endpoint-only, duplicate-point, closely spaced point, sparse sample, and early or late arrival cases. Require explicit failure for every missed required visit.
- Fly FT-04 against the recorded ordered-target metric and use a deliberate missed target as a negative control. Save each checkpoint time, closest distance, action result, and landing outcome. Preserve the historical 0.88 m failure when comparing schedule changes.
