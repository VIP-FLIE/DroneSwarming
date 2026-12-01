# Trajectory cancellation does not confirm a settled hold

## Issue

The trajectory action can report cancellation while the aircraft is still moving. An operator or mission executor may use this result to authorize a follow-on command or estimate occupied airspace. A stop request, a confirmed PX4 mode, and a measured stop carry different guarantees.

## Failure mode and location

`execute_follow_trajectory` calls `hold_current_position`, populates the failure result, and calls `canceled` immediately. `hold_current_position` captures a position target when fresh data is available. It does not measure the subsequent motion. The navigation cancel path now uses `establish_offboard_hold` with mode transitions disabled and a 12-second budget. FT-06 passed after that navigation change. The later regression remaining here is the trajectory contract. Native mission cancellation uses `stop_onboard_mission` and confirms native Hold when it owns the transition. [Trajectory and navigation code](../../../src/vehicle_control/src/vehicle_control_node.cpp#L1185) · [Native stop](../../../src/vehicle_control/src/onboard_mission_execution.cpp#L25) · [FT-06 evidence](../COORDINATE-MIGRATION.md#flight-cases)

## Root cause

The trajectory path treats submission of a hold setpoint as completion of cancellation. The ROS 2 `CANCELING` state exists so action-specific cleanup can finish before the server returns `CANCELED`. The project already has a separate measured settle check, including time inside the position and velocity bounds. [ROS 2 action lifecycle](https://design.ros2.org/articles/actions.html) · [Hold confirmation](../../../src/vehicle_control/src/vehicle_control_node.cpp#L1640)

## Proposed fix

1. Route trajectory cancellation through the existing navigation hold-confirmation path. Capture a fresh position once. Keep the type-specific distance, yaw, and outcome fields in the caller. Share the hold check if both callers need the same contract.
2. Require fresh position and velocity, current frame revision, armed Offboard, and no active failsafe throughout the settle interval. Use both horizontal and vertical speed checks and a continuous dwell. A newer sample should evidence the dwell, so a frozen position cannot complete it. Start with the project’s existing measured-hold tolerances and document the effective result deadline.
3. Keep the aircraft in active application-owned Offboard while settling only if authority remains. An external mode change, reset that invalidates the chosen hold, or stale estimate ends the settle attempt. Release ownership as appropriate and report an aborted, unconfirmed hold. Jazzy permits the abort transition from the canceling state. If the result says the pilot or PX4 has taken control, require fresh evidence of that state. [Jazzy action transition table](https://raw.githubusercontent.com/ros2/rcl/jazzy/rcl_action/src/rcl_action/goal_state_machine.c)
4. Keep the native Hold contract distinct. It confirms a PX4 mode transition, which can include a deceleration period and can depend on a valid global estimate. If the caller needs near-stationary flight before starting another maneuver, add a distinct measured check at that handoff. [PX4 multicopter Hold](https://docs.px4.io/v1.17/en/flight_modes_mc/hold)

## Verification

- Cancel moving trajectories in horizontal and vertical motion. Assert the action stays active until all settle conditions persist, then emits exactly one terminal status. Reuse FT-06 metrics for comparable Offboard holds and retain trajectory-specific coverage.
- Inject a mode exit, estimator reset, stale velocity, and a timeout during settle. Verify bounded failure, diagnostic reason, and no automatic Offboard reacquisition.
- Test a landing request queued during cancellation. Confirm control remains serialized and the result declares the actual postcondition. Use the [blocked landing proposal](07-landing-behind-unconfirmed-child.md) for unresolved cancellation.
