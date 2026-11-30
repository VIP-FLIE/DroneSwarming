# Navigation can succeed after PX4 or the pilot takes control

## Issue

A navigation action can report arrival after PX4 leaves Offboard or asserts a failsafe. A caller may treat that result as permission to advance a mission even though the application no longer controls the vehicle. Flight exposure is high for standalone navigation and other locally controlled phases.

## Failure mode and location

- The November 13 seed 1731 Manual and low-battery Land cases returned ROS action status 4, `SUCCEEDED`, after the synthetic position reached the commanded target. The Land case establishes false application success while PX4 was already in Land mode. The later review records the same problem with the failsafe flag asserted. [Run report](../../../run-logs/torture/verified-20261113-s1731/report.md) · [Readiness review R3](../SINGLE-DRONE-READINESS.md#r3-check-flight-state-throughout-execution-and-before-success-p0)
- `VehicleControlNode::execute_navigation` checks telemetry freshness, local-frame revision, and required yaw before evaluating arrival. The tracking loop lacks continuing checks for armed state, actual Offboard mode, and failsafe. The takeoff climb loop has a related source gap. `MissionExecutionNode::execute_operation` gives `run_child_action` an admission predicate and leaves its separate execution predicate at the default. [Vehicle loop](../../../src/vehicle_control/src/vehicle_control_node.cpp#L1112) · [Child lifecycle](../../../src/mission_execution/src/mission_execution_node.cpp#L66)

## Root cause

The actions treat a fresh position inside the arrival tolerance as evidence of success. Position is evidence of arrival only while the action owns the relevant PX4 phase. Admission checks are evaluated before dispatch. They cannot establish continuing authority or cover a fault that arrives with the child result. PX4 also reports actual mode separately from user intention, since a failsafe can change the actual mode. [PX4 VehicleStatus](https://raw.githubusercontent.com/PX4/px4_msgs/release/1.17/msg/VehicleStatus.msg) · [PX4 Offboard mode](https://docs.px4.io/v1.17/en/flight_modes/offboard)

## Proposed fix

1. Define the allowed armed and actual-mode states by phase in `vehicle_control`. For navigation tracking, require fresh status, armed Offboard, no active failsafe, and the required fresh estimates. Allow confirmed transitions during acquisition, takeoff, native mission, and committed landing according to the existing action contracts. A single predicate for all phases would reject legitimate transitions.
2. Check the phase predicate before using a sample for progress, changing a target, or returning success. If freshness expires or authority changes, report the specific reason, release application streaming, and leave the newly selected PX4 mode in control. A later healthy sample alone cannot reactivate the interrupted goal. Coordinate timer revocation with [setpoint ownership](05-unsolicited-offboard-setpoints.md).
3. Pass an action-specific execution predicate to `run_child_action`. Keep preflight checks such as landed and disarmed in the admission predicate. Re-evaluate continuing health when a child terminal result is consumed, before accepting success or issuing another child. When a child is still active, cancel and reconcile it through the existing bounded drain. Monitor only the state required by each phase, using the explicit validity fields in the [freshness proposal](08-telemetry-freshness-and-validity.md).
4. Use the last confirmed phase and the observed actual mode in the diagnostic. Distinguish external takeover, active PX4 failsafe, unexpected disarm, and unknown status. Preserve committed landing supervision when PX4 is already descending. [ROS 2 action states](https://design.ros2.org/articles/actions.html)

## Verification

- Inject Manual, Return, Land, unexpected disarm, and an active failsafe flag while the observed position is at the target. Assert failure at both action boundaries and zero follow-on flight children or mode-restoration commands.
- Deliver a successful child result with a mode-loss or stale-status sample in the same poll interval. Exercise both callback orders and verify the final health check takes precedence.
- Confirm healthy takeoff, allowed Hold-to-Offboard acquisition, uploaded mission progress, and committed landing still finish. In SITL, compare PX4 mode and timestamps with action results for pilot takeover and configured failsafes. [PX4 SITL fault exercises](https://docs.px4.io/v1.17/en/simulation/failsafes)
