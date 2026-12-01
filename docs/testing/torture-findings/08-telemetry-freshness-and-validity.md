# Old position and unknown flight state can appear current

## Issue

Repeated or out-of-order position samples can refresh the application state. Consumers also lack independent validity for several PX4 streams. A fresh `VehicleState` header can therefore accompany an old estimate, unknown armed or land state, or a stale battery value.

## Failure mode and location

The November 13 frozen-source test kept a repeated position valid. The out-of-order test replaced a newer position with an older sample. The PX4 position callback records companion receipt time and updates the full cache for each received message. It uses `ref_timestamp` for coordinate revision. The application message has no independent `status_valid`, `land_state_valid`, or failsafe field, and the adapter battery callback records no sample receipt age. [Run report](../../../run-logs/torture/verified-20261113-s1731/report.md) · [PX4 adapter](../../../src/vehicle_control/src/px4_adapter.cpp#L62) · [Application message](../../../src/swarm_interfaces/msg/VehicleState.msg)

## Root cause

Receipt time answers whether a packet arrived recently. Source timestamps answer whether the source advanced and whether the observation belongs to the current stream session. Validity flags answer whether the current estimate can be used. The adapter conflates the first two. `publish_state` also reduces unknown values to booleans that callers can read as known false. PX4 defines separate publication, sample, and reference timestamps for local position. [PX4 VehicleLocalPosition fields](https://raw.githubusercontent.com/PX4/px4_msgs/release/1.17/msg/VehicleLocalPosition.msg) · [State publisher](../../../src/vehicle_control/src/vehicle_control_node.cpp#L821)

## Proposed fix

1. Store the last accepted source timestamp and companion monotonic receipt time per stream and session. Ignore duplicates and backward source samples without updating data, receipt time, or estimator revision. Use `timestamp_sample` to detect frozen position observations when the pinned producer confirms its semantics. Also account for publication timestamps where appropriate so changing validity can still be processed. Keep reference timestamp solely for frame identity.
2. Treat timestamp reset as a new producer epoch only after a confirmed session change or an explicit reconciliation policy. Require fresh advancing samples before restoring readiness. Validate actual PX4 and bridge timestamps on reboot and reconnect. DDS receipt, ROS wall time, and PX4 source time are different clocks. Direct subtraction across them requires a verified time-alignment contract.
3. Add application-level validity for status and landing, expose the failsafe flag with its status validity, and expire battery data using a measured stream-specific timeout. Where consumers need ages, publish companion-relative age with explicit units and unavailable semantics. Migrate `mission_execution`, `flight_test`, and peer fixtures together because this changes a ROS message definition. Keep PX4 message types within `vehicle_control`.
4. Require validity before interpreting booleans for admission, tracking, and recovery. Preserve the documented land-detector allowance of at least two seconds for unchanged 1 Hz messages. Require fresh data when completing a handoff. QoS deadline and lifespan can provide diagnostics or transport bounds where compatible, while the adapter still validates source ordering. [Coordinate migration timing](../COORDINATE-MIGRATION.md#flight-cases) · [ROS 2 QoS](https://repo.test.ros2.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html)

## Verification

- Exercise duplicate, backward, frozen-sample, zero or unavailable source timestamps, reconnect, confirmed reboot, and an older packet carrying different reset counters. Assert retained data and revision stay correct until expiry or new-session acceptance.
- Drop individual streams with the others still active, including battery and land detection. Check public health, admission, action completion, and heartbeat release independently.
- Measure actual stream rates and timestamp behavior with pinned PX4 and the intended transport in SITL and on the props-off bench. Include the existing 1.3-second usable and 2.3-second expired land samples.
