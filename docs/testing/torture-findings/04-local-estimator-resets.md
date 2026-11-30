# Local flight targets can survive an estimator-frame reset

## Issue

An estimator reset can change the coordinates of an unchanged physical position. Local trajectories, takeoff targets, and retained holds require a frame contract when their targets persist across a reset. Uploaded WGS84 latitude, longitude, and AMSL altitude retain their geographic meaning. [Coordinate contract](../../architecture/COORDINATES.md)

## Failure mode and location

Both November 13 reset cases missed their 1.2-second synthetic result budget. The current `execute_navigation` aborts on a revision change, and the timer has a navigation-specific branch that captures the new position. The later controller and public `FollowTrajectory` cases still failed their result deadlines. `execute_follow_trajectory` continues interpolating the original local points. An abort alone also leaves a publication race if the timer has already copied an old target. [Reset cases](../../../run-logs/torture/verified-20261113-s1731/report.md#L17) · [Current vehicle code](../../../src/vehicle_control/src/vehicle_control_node.cpp#L872) · [Readiness review R4](../SINGLE-DRONE-READINESS.md#r4-apply-the-estimator-reset-contract-to-every-local-operation-p0)

## Root cause

`Px4Adapter` tracks local revision from PX4 reset counters and reference fields. The revision is not part of the general target ownership record, so the timer can publish a target from a different revision. Firmware can adjust its cached setpoint when a reset occurs. A new companion message generated in the previous frame can supersede that cached value. [Adapter position callback](../../../src/vehicle_control/src/px4_adapter.cpp#L62) · [PX4 local position fields](https://raw.githubusercontent.com/PX4/px4_msgs/release/1.17/msg/VehicleLocalPosition.msg) · [PX4 v1.17.0 controller reset handling](https://raw.githubusercontent.com/PX4/PX4-Autopilot/v1.17.0/src/modules/mc_pos_control/MulticopterPositionControl.cpp)

## Proposed fix

1. Capture a validated position and revision in one adapter snapshot when setting every local target, including prestream, takeoff, navigation, trajectory, yaw or look-at references, and retained hold. For heading-sensitive operations, track heading discontinuity separately from position and apply the operation's required heading policy.
2. Invalidate the target on revision mismatch at the setpoint output boundary. Have workers update targets only for their current ownership token and revision. Serialize final revision comparison and publication with revision updates, or use an equivalent single-owner handoff that prevents an already-copied internal target from being published after the new revision is processed. DDS packets already in transit require separate SITL observation.
3. Abort motions whose intended geometry cannot be proven after reset. Capture a new stationary hold target only from a fresh valid estimate, with continuing application authority and a bounded confirmation. If the estimate or authority is unknown, release output and report that recovery is unconfirmed. Keep navigation's working reset behavior and move it onto the common path.
4. Keep uploaded geographic destinations stable. Reproject an orbit center from its geographic representation at the local handoff. If the active finite orbit detects a reset, invalidate its progress and use the authority-aware recovery in the [orbit takeover proposal](10-orbit-recovery-after-takeover.md).

## Verification

- Inject independent XY, Z, heading, and reference changes at admission, between worker and timer, during tracking, during cancel-to-hold, and with stale telemetry. Assert no old-frame output after processing the reset and a bounded, specific terminal result.
- Confirm that a healthy navigation reset still captures the new frame when a hold is valid. Confirm that a valid uploaded geographic route keeps the same serialized latitude, longitude, and AMSL altitude.
- Use SITL and recorded estimator reset counters to measure the end-to-end response. The existing 0.7, 0.8, and 1.2-second synthetic deadlines are test settings. Adopt a field reaction requirement from measured scheduling, PX4 recovery timing, and clearance.
