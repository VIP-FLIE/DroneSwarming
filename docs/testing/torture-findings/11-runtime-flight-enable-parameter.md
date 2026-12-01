# Runtime flight disable can report success without disabling control

## Issue

A runtime change to `enable_flight_commands` can succeed at the ROS parameter service while the controller continues using the startup value. A client reading the new parameter value can infer a flight state that never took effect.

## Failure mode and location

The November 13 runtime-disable test set the parameter to false and then observed that the takeoff goal was still accepted. This demonstrates ineffective admission disable. It does not establish that a runtime update stopped or changed an already-airborne operation. `VehicleControlNode` copies the declared value into `enable_flight_commands_` at construction. `reserve_goal` uses that member. The constructor does not declare a read-only descriptor or register an update handler for it. [Run case](../../../run-logs/torture/verified-20261113-s1731/report.md#L37) · [Parameter declaration](../../../src/vehicle_control/src/vehicle_control_node.cpp#L175) · [Flight admission](../../../src/vehicle_control/src/vehicle_control_node.cpp#L475)

## Root cause

The ROS parameter service owns the stored parameter. The flight code owns a separate startup snapshot. The parameter descriptor leaves the stored value mutable. ROS can therefore acknowledge an update that no flight code reads. The planner already uses read-only descriptors for startup geometry limits. [ROS Jazzy ParameterDescriptor](https://raw.githubusercontent.com/ros2/rcl_interfaces/jazzy/rcl_interfaces/msg/ParameterDescriptor.msg) · [Existing planner precedent](../../../src/mission_planner/mission_planner/node.py#L18)

## Proposed fix

1. Declare `enable_flight_commands` read-only through `rcl_interfaces::msg::ParameterDescriptor`. Keep the startup launch override and default false. Apply the descriptor to any other constructor-only safety controls identified in the same audit, including system identity, PX4 topic prefix, and orbit limits. Keep the change scoped to parameters whose effective runtime values are immutable.
2. Use the effective startup flag for admission and the output boundary. Read-only parameters address truthful reporting. The [setpoint ownership fix](05-unsolicited-offboard-setpoints.md) addresses output without authority.
3. Update launch and operator documentation to say how enablement is selected. Record the effective flag and vehicle identity at startup. During flight, use the documented pilot and PX4 recovery channels, or the cancellation and landing actions when their authority is confirmed.
4. If a runtime suspension feature is later required, specify its action result and flight postcondition before implementing it. Committing a boolean change alone cannot establish a bounded hold or landing.

## Verification

- Start with the default, with an explicit false override, and with an explicit true override. Check each effective parameter and its expected admission behavior.
- Attempt runtime changes in both directions with the direct parameter service and an atomic multi-parameter call. Verify an unsuccessful result, a read-only explanation, and unchanged effective and reported values.
- Combine disabled startup with synthetic airborne Offboard telemetry. Assert no flight actions, heartbeats, or setpoints. Confirm the enabled positive controls still pass.
