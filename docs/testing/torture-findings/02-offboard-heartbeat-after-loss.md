# Offboard heartbeat survives stale telemetry or executor loss

## Issue

The controller continues to advertise healthy Offboard control after losing the state or upstream command owner needed to operate. When the outbound link stays alive, PX4 may continue receiving the Offboard heartbeat throughout the fault. This can delay the recovery that would otherwise follow loss of that heartbeat. [PX4 Offboard loss](https://docs.px4.io/v1.17/en/flight_modes/offboard)

## Failure mode and location

The November 13 stale-stream case paused position, status, and land messages. The executor-death case stopped `mission_execution` with an active navigation child. The retained run counted eight additional heartbeats in each 0.4-second observation window after the case-specific grace period. Separate position-only and status-only dropout assertions confirmed navigation failure. Action termination and heartbeat cessation are distinct checks. [Run report](../../../run-logs/torture/verified-20261113-s1731/report.md)

`publish_control_setpoint` sends both the heartbeat and the position target when `stream_requested_` is true or cached status indicates airborne Offboard. `finish_goal` clears the stream on some fresh mode changes. Neither function establishes continuing end-to-end ownership or requires all inputs the current phase needs. `run_child_action` cannot cancel a child after its own process is gone. [Publisher and control state](../../../src/vehicle_control/src/vehicle_control_node.cpp#L872) · [Child lifecycle](../../../src/mission_execution/src/mission_execution_node.cpp#L66)

## Root cause

The publisher uses observed mode and a historical stream request as evidence of present control health. It has no bounded signal that the application owner still supervises an active child. ROS 2 graph discovery and transport liveliness describe a connection or publisher. They do not establish that the mission worker is healthy or still authorizes the same goal. [ROS 2 QoS policies](https://repo.test.ros2.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html)

## Proposed fix

1. Apply the [explicit ownership state](05-unsolicited-offboard-setpoints.md) in `vehicle_control`. Compute permission to emit both messages from one current snapshot of the owner, target, estimator revision, and phase-specific freshness. Evaluate expiry against a companion monotonic time base. Skip the pair when any required input is expired or invalid.
2. Carry supervision across the command boundary. Use a typed application-level renewal associated with the active operation or retained application hold. Bind renewals to the admitted operation and executor instance. Refresh expiry from locally observed, advancing renewals. A liveness process that can keep publishing while the executor worker is wedged cannot satisfy this contract.
3. Hand off healthy retained hold explicitly when a child finishes. Preserve it while its configured supervisor is healthy. On expiry, revoke streaming, prevent delayed renewals or telemetry recovery from reviving the old operation, and record the reason. Acquire fresh ownership only by a new, valid transaction. Derive renewal cadence and expiry from measured Pi and transport latency and the operating recovery budget.
4. Keep native Mission and PX4-owned landing outside the Offboard renewal path. They have independent supervision and configured PX4 recovery. Commission the effective `COM_OF_LOSS_T` and `COM_OBL_RC_ACT` for the aircraft and verify their behavior with RC available and unavailable in SITL. Use the existing independent pilot control path if the companion cannot confirm recovery. [PX4 parameter reference](https://docs.px4.io/v1.17/en/advanced_config/parameter_reference#COM_OF_LOSS_T)

## Verification

- Test each required stream independently, simultaneous loss, frozen source timestamps, a paused executor worker, and process death while vehicle control is still running.
- Measure the last heartbeat and setpoint relative to expiry. Inject a late renewal and assert no stream resumption. Exercise healthy prestream, active movement, and retained hold with scheduling jitter.
- Confirm the observed PX4 recovery in SITL using mode telemetry and ULog. Repeat a native mission with an executor fault to verify it never acquires Offboard streaming as a side effect. [PX4 SITL fault exercises](https://docs.px4.io/v1.17/en/simulation/failsafes)
