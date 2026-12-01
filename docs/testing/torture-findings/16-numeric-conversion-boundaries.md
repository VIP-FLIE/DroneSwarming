# Valid source numbers can encode as invalid PX4 or ROS fields

## Issue

A finite position may be outside the range of the PX4 position field. A positive planner tolerance or takeoff altitude can become zero in an application message and acquire different semantics. Both paths need validation at the destination numeric type.

## Failure mode and location

The November 13 controller test observed admission of a finite oversized position. The November 19 controller and public pipeline observed a finite `1e300` input become a non-finite PX4 position. The later planner tests recorded successful responses after positive `1e-50` values for takeoff and tolerance became zero. [Historical admission](../../../run-logs/torture/verified-20261113-s1731/report.md#L16) · [Later numeric findings](../SINGLE-DRONE-READINESS.md#r2-bound-local-commands-and-validate-numeric-conversions-p0)

`Px4Adapter::Implementation::publish_position_setpoint` converts ENU to NED, publishes the heartbeat, and then casts position from `double` to `float`. `global_item` also narrows an AMSL altitude when forming a MAVLink item. `MissionPlanner.plan_flight` assigns Python floating-point values directly to ROS fields with binary32 wire representation. [Adapter](../../../src/vehicle_control/src/px4_adapter.cpp#L158) · [Mission item packing](../../../src/vehicle_control/src/onboard_mission.cpp#L33) · [Planner response](../../../src/mission_planner/mission_planner/node.py#L65) · [PlanFlight service](../../../src/swarm_interfaces/srv/PlanFlight.srv)

## Root cause

The source domains differ from the destination domains. A finite `double` can exceed the finite `float` range. A sufficiently small positive value can round to zero in binary32. C++ narrowing outside the destination floating-point type’s representable range is undefined. PX4 uses intentional NaN values for unset channels, while its controlled position channels must remain valid. [C++ floating-point conversions](https://eel.is/c++draft/conv.double) · [PX4 TrajectorySetpoint](https://raw.githubusercontent.com/PX4/px4_msgs/release/1.17/msg/TrajectorySetpoint.msg)

## Proposed fix

1. Reject physically invalid targets at admission using the [resolved navigation envelope](15-local-navigation-envelope.md). Audit numeric inputs and derived values for takeoff addition, trajectory interpolation, orbit and look-at calculation, and native mission item packing. Keep WGS84 and AMSL as doubles until each protocol encoder requires a narrower type.
2. At the PX4 boundary validate each required NED component against finite binary32 range before any cast, then check the encoded field too. Build and validate the complete outgoing pair before either message is sent. A failed encode emits neither heartbeat nor position target, invalidates the corresponding ownership as required, and reports the reason to the worker. Preserve intentional NaNs for unused velocity, acceleration, jerk, and yaw channels.
3. In Python explicitly round mandatory positive response scalars to IEEE 754 binary32 using a standard-library conversion. Validate the rounded value against the field's semantic contract, including its minimum and maximum if defined. Assign the validated rounded value and set response success only after constructing all required fields. Reserve zero for defaults only in inputs whose interface specifies it. Preserve geographic ROS fields at their existing precision. [Python 3.12 binary floating formats](https://docs.python.org/3.12/library/struct.html#format-characters)
4. Validate native item scaling and range before narrowing or rounding into MAVLink integer and float fields. Maintain named units, preserve valid sentinel fields, and provide the field name in each failure message. Keep conflicting conversion checks out of callers by concentrating each encoding rule at its destination boundary. [MAVLink mission encoding](https://mavlink.io/en/services/mission.html)

## Verification

- Exercise physical limits, values just around binary32 boundaries, small positives that round to zero, subnormals where permitted, non-finite inputs, and overflow after arithmetic. Test both sides of each conversion and preserve geodetic precision in the ordinary route.
- Verify wire behavior through the public command and planner service. Assert zero invalid position output and no heartbeat for an unencodable target. Inspect outgoing unused channels for the intended NaN sentinels.
- Run a valid navigation, planner, and native-upload canary after rejected requests. Run GCC conversion instrumentation where applicable. GCC's `float-cast-overflow` option covers floating-to-integer casts, so retain explicit floating-to-floating unit and wire assertions. [GCC instrumentation options](https://gcc.gnu.org/onlinedocs/gcc/Instrumentation-Options.html)
