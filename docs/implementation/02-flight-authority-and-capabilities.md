# Flight authority and capability profiles

## Issue and evidence

`publish_control_setpoint()` publishes when cached telemetry reports airborne Offboard even when flight
commands are disabled or the process owns no goal. The initial target is zero-initialized. The blind suite
observed setpoint and heartbeat output with fresh synthetic airborne Offboard telemetry and no accepted
operation. Historical probes also observed continued heartbeat output after telemetry or executor loss and
navigation success after a pilot or failsafe mode change. These probes established application output and
results. SITL is required to verify physical consequences and recovery.
[Setpoint timer](../../src/vehicle_control/src/vehicle_control_node.cpp#L872) ·
[Blind observations](../../tests/blind_torture/FINDINGS.md#unsolicited-px4-output) ·
[Heartbeat finding](../testing/torture-findings/02-offboard-heartbeat-after-loss.md) ·
[Mode exit finding](../testing/torture-findings/01-flight-authority-on-mode-exit.md)

## Implementation

1. Create one control authority state inside `vehicle_control`. Replace the overlapping stream and goal
   booleans where they currently confer control implicitly. Delegate per-action execution to focused
   functions or classes behind the node. Keep one setpoint output path. State transitions must identify the
   operation, local supervisor session, expected PX4 mode, applicable frame revision, and target lifetime.
2. Treat master enablement, configured capability, admitted goal, and control ownership as separate
   decisions. Declare startup-only parameters with read-only descriptors and typed constraints. Preserve the
   default disabled state. Use an explicit approved operation list or named deployment profile validated at
   launch and at the public and internal servers. Use the same executable and interfaces in sim and on Pi.
   An operator requesting an unavailable operation gets a clear rejection with no wire effects. Expose
   effective enablement and profile in diagnostics.
   [Current startup parameters](../../src/vehicle_control/src/vehicle_control_node.cpp#L175) ·
   [Planner descriptor example](../../src/mission_planner/mission_planner/node.py#L18) ·
   [ROS parameter descriptor](https://github.com/ros2/rcl_interfaces/blob/jazzy/rcl_interfaces/msg/ParameterDescriptor.msg)
3. Define publication behavior for each phase before changing the worker code.

| Phase | Output and transition evidence |
| --- | --- |
| Disabled, idle, restart, external control or unknown authority | Zero application heartbeat and setpoints. Fresh PX4 Offboard status alone grants no authority |
| Bounded prestream | Start only for an admitted local operation with valid telemetry and a bounded target in the current frame. Split heartbeat and position publication where the pinned PX4 integration supports doing so safely. Validate delivered prestream and handoff in SITL |
| Owned local motion or supervised hold | Require fresh phase-specific telemetry, intact session and source epoch, expected PX4 authority and matching frame revision. A timestamped valid target and supervisor liveness are required |
| Release or native mode handoff | Invalidate the previous target and close the stream at the documented transition point. Confirm the new PX4 mode separately. A stale timer callback must not publish the copied old target after release |

4. Choose one publication serialization strategy. Put state changes and publication in one mutually
   exclusive execution context, or hold a short serialization guard through final validation and
   publication. Include worker updates and telemetry epoch changes in the design. Check current state at
   output time, rather than relying on a check at action acceptance. Keep SDK calls and blocking waits
   outside the serialization boundary. Record maximum callback duration before changing executor
   configuration.
   [ROS 2 callback groups](https://github.com/ros2/ros2_documentation/blob/jazzy/source/How-To-Guides/Using-callback-groups.rst)
5. Implement the local supervision contract with 06. Bind the supervised operation to the process that
   admitted it. Require an expiring renewal from that same local session during motion and retained Offboard
   hold. A restarted executor or unrelated ROS participant must not adopt the previous stream. Define when a
   successful local action hands off to bounded supervised hold. Expire an unhealthy hold and follow the
   commissioned PX4 loss behavior. Keep peer heartbeat and local supervision independent. Link loss during a
   stored native mission follows 05 and 09.
6. Apply continuing authority checks and terminal postconditions to every retained local action, including
   takeoff climb, navigation, trajectory, orbit entry and recovery, and retained hold. Validate current
   armed and mode state, failsafe, operation-specific streams, and frame validity before success. Release
   app authority on pilot takeover and prohibit automatic reacquisition from that session. Reuse a
   captured-position settle check for documented Offboard cancellation where authority remains valid.
   Preserve heading and frame semantics from 01 and 07.
   [PX4 Offboard contract](https://docs.px4.io/v1.17/en/flight_modes/offboard) ·
   [Orbit takeover finding](../testing/torture-findings/10-orbit-recovery-after-takeover.md)
7. Qualify a native-only initial profile. Use stored mission takeoff for waypoint routes. If the ground
   operator needs standalone takeoff, qualify PX4 Takeoff mode against the configured `MIS_TAKEOFF_ALT` and
   a verified terminal handoff. The current action carries a requested height. Reject a height the qualified
   profile cannot honor and preserve the semantics in the public contract. Use native Land with the
   documented touchdown/disarm outcome. Treat any change from the current public postconditions as an
   interface migration and update the contributing rules where they name an obsolete contract. Keep local
   and experimental options opt-in.
   [PX4 v1.17.0 Takeoff mode](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/docs/en/flight_modes_mc/takeoff.md)
   · [PX4 Land](https://docs.px4.io/v1.17/en/flight_modes_mc/land)

## Acceptance tests

| Test | Required assertion |
| --- | --- |
| Disabled, restart into airborne Offboard, invalid goal, and direct internal endpoint | No `OffboardControlMode`, position setpoint, or flight command originates from the node |
| Active local action and retained hold with each required stream lost, executor killed, or source epoch or frame changed | The stream terminates within the documented boundary or reaches a documented, authorized handoff. Zero invalid or obsolete targets after invalidation. A live executor cannot mask unavailable telemetry |
| Fresh telemetry switches to Manual, Land, Return, or failsafe while the aircraft arrives at the old target | No success for the displaced motion and no attempt to reacquire externally selected mode |
| Cancellation during prestream, arming, flight, and an authorized settle | No unintended arming. Terminal outcome and physical state match the phase contract |
| Qualified native flight and rejection of excluded operations | The native route lands and disarms with no Offboard output. Supported takeoff and land actions and all disabled action endpoints match the profile |
| Parameter inspection and attempted runtime mutation | Startup-only settings reject writes. Diagnostics and observed behavior agree with effective settings |

## Repository changes

- Modify the C++ controller, adapter boundary and tests, `mission_execution` admission and `drone_bringup`
  typed launch configuration. Extend the blind default-disabled and seeing takeover, reset, and dropout
  cases. Capture last output time from independent subscribers in SITL.
- Update [vehicle control](../../src/vehicle_control/README.md),
  [mission execution](../../src/mission_execution/README.md), [bringup](../../src/drone_bringup/README.md),
  [architecture](../architecture/README.md), the architecture diagram, and the root simulation procedure.
  Label optional maneuvers in examples and make the documented default example runnable under the native
  profile. Update [readiness](../testing/SINGLE-DRONE-READINESS.md) with the evidence from each retained
  capability.
- Run the same profile in the Linux and Mac containers and on the native Pi launch path. Add dependencies to
  the build metadata if required. Keep the default safe in launch overrides and environment examples.
