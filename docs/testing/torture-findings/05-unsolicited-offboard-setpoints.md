# Disabled or restarted controller can publish an unsolicited Offboard target

## Issue

The controller can emit a position target without an admitted flight operation. Its initial target is the local origin. Receiving airborne Offboard telemetry is enough to trigger output even when the node was launched with flight commands disabled.

## Failure mode and location

The retained November 13 disabled and restart cases recorded unsolicited traffic. The November 19 blind tests reproduced it across disabled startup, stale telemetry after conversion, poisoned telemetry and recovery, and rejected navigation. One trace began with an origin target while the synthetic aircraft was at ENU `(5, 2, 3)` meters. The peer recorded published messages and supplied no physical response. [Run report](../../../run-logs/torture/verified-20261113-s1731/report.md) · [Blind findings](../../../tests/blind_torture/FINDINGS.md#unsolicited-px4-output)

`publish_control_setpoint` evaluates `stream_requested_ || (telemetry.offboard && !landed_and_disarmed)`. It does not check `enable_flight_commands_`. The zero-initialized target is indistinguishable from a valid authorized origin target. `reserve_goal` checks enablement for action admission, so the action and timer use different authority rules. [Control timer](../../../src/vehicle_control/src/vehicle_control_node.cpp#L872) · [Admission check](../../../src/vehicle_control/src/vehicle_control_node.cpp#L475)

## Root cause

Observed PX4 mode is treated as authority to publish. A boolean request and an always-present numeric target cannot distinguish inactive startup, an owned prestream, active movement, retained hold, native mission, or lost authority. PX4 derives ROS 2 Offboard liveness from `OffboardControlMode`, separately from the target. The application must gate both messages. [PX4 Offboard mode](https://docs.px4.io/v1.17/en/flight_modes/offboard)

## Proposed fix

1. Put one small ownership state inside `VehicleControlNode` under the existing control-state lock. Start with released ownership and no target. Represent prestream, active local control, and retained hold as explicit publishable states. Native Mission, external control, and released state do not authorize the Offboard pair.
2. Bind each valid target to its owning operation or hold, estimator revision, and intended setpoint type. Initialize prestream from a fresh validated position. An admitted goal must explicitly acquire ownership before initializing, and a stale worker must be unable to install a target after ownership is revoked.
3. Require startup enablement, an authorized phase, a valid target, and required fresh estimates where the timer hands the pair to `Px4Adapter`. Preserve prestream before an intentional mode switch and preserve a healthy retained hold after normal action completion. Release on takeover, expired supervision, invalid state, or intentional handoff to PX4. Coordinate all mode requests with the same authority rules.
4. Make an airborne restart passive until an explicit new command or operator reconciliation succeeds. Verify one owner per namespace and PX4 prefix in deployment. PX4's ROS 2 registered modes offer firmware-level ownership and are documented as experimental in the pinned release. The existing Offboard path can be repaired without changing the firmware or adding a dependency. [PX4 ROS 2 Control Interface](https://docs.px4.io/v1.17/en/ros2/px4_ros2_control_interface)

| Controller phase | Required evidence before publishing |
| --- | --- |
| Released or startup-disabled | No publication |
| Prestream | Explicit acquisition for an admitted action, an initialized target in the current frame, and fresh state consistent with the intended transition |
| Active local movement | Current operation still owns armed Offboard, with the required healthy estimates and target |
| Retained local hold | A verified handoff from the finished operation and continuing hold supervision |
| Native Mission, native Orbit, or PX4-owned descent | No Offboard publication unless an authorized new transition has explicitly entered prestream |

## Verification

- In synthetic tests, assert zero position targets, heartbeats, and flight commands when startup-disabled, idle next to airborne Offboard, restarting, or rejecting an invalid action. Re-run all four blind scenarios.
- Verify healthy owned takeoff prestream, admitted navigation, and retained hold. Test an authorized origin target to distinguish it from an uninitialized target.
- Inject a mode change, frame reset, late worker update, and process restart in SITL. Use PX4 telemetry and the wire trace to verify which owner was active before and after handoff.
