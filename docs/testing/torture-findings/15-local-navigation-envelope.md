# Local navigation bypasses the geographic command envelope

## Issue

The public or direct controller local-navigation path can accept finite coordinates outside the command-relative envelope applied to geographic targets. Ordinary errors in frame selection, units, or signs can generate an unintended target before IEEE 754 overflow becomes relevant.

## Failure mode and location

The later source review found that `local_navigation_goal` immediately returns local ENU input, while the geographic branch checks the resolved target against a 1,000 m horizontal and 120 m vertical-change limit. The public executor validates that local values are finite and forwards an absolute local goal. Relative requests through `resolve_navigation` use their own bounds before geographic resolution. A separate seeing pipeline case observed non-finite output from an extreme finite local input. [Readiness review R2](../SINGLE-DRONE-READINESS.md#r2-bound-local-commands-and-validate-numeric-conversions-p0) · [Controller resolution](../../../src/vehicle_control/src/vehicle_control_node.cpp#L24) · [Executor frame resolution](../../../src/mission_execution/src/geometry.cpp#L47)

## Root cause

Validation is attached to conversion branches instead of the resolved maneuver. A finite position in an estimator-local frame is representable in ROS without being within the current operational envelope. A command-relative range also does not establish site or geofence containment. The project uses ENU conventions in the application and NED only at the PX4 boundary. [Project coordinate contract](../../architecture/COORDINATES.md) · [PX4 Offboard setpoint frames](https://docs.px4.io/v1.17/en/flight_modes/offboard)

## Proposed fix

1. Resolve local, body-relative, ENU-relative, and geographic input from the validated snapshot appropriate to that action. Preserve the existing single captured origin for relative public intent. At the vehicle boundary, compare the resolved target with one fresh current position in the same revision. Apply the horizontal and vertical change rules to every frame. Compute deltas with checked finite arithmetic.
2. Use the documented command envelope as the initial consistent upper bound where no narrower action limit applies. Apply stricter configured operating limits when the current flight profile specifies them. Define separate policy for site containment and PX4 geofence, preserving the firmware layer. A look-at target has different geometry from a flown position. Bound it and validate its heading arithmetic with its own contract.
3. Reject invalid inputs before acquiring control or changing the existing target. Keep the controller-side check because direct ROS callers can bypass the executor. For imported numeric limits or physical-volume checks, make the rule explicit in project documentation and reuse existing geography helpers.
4. Check the final encoded position after ENU-to-NED conversion as specified in the [numeric conversion proposal](16-numeric-conversion-boundaries.md). A valid maneuver must meet both physical and wire-value contracts.

## Verification

- Express the same displacement in every supported frame at, just inside, and just outside the limit. Test large but ordinary finite inputs, incorrect local origins, vertical sign, stale initial state, and a changed frame between resolution and execution.
- Test direct controller and public action paths. Require rejection without a flight target or effect on a current operation. Run the existing positive geographic and body-relative cases for unchanged destinations.
- Use SITL to exercise the configured flight envelope and PX4 geofence independently. Keep the bounds and PX4 outcomes in the run evidence. [PX4 Mission feasibility checks](https://docs.px4.io/v1.17/en/flight_modes_mc/mission#mission-feasibility-checks)
