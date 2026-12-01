# An unconfirmed child operation can block ROS landing

## Issue

The mission executor serializes vehicle actions. If an active child refuses to cancel, disappears, or never reports a terminal result, an accepted public Land action cannot safely start a second ordinary control operation. The operator may still need immediate recovery.

## Failure mode and location

In the November 13 dead and frozen backend cases the executor returned a bounded failure or unknown outcome. In the later synthetic child case, public Land was accepted, the child ignored cancellation, and no landing child was dispatched. The observed behavior is the designed serialization response to unknown authority. The gap is recovery and result semantics under that condition. [Dead and frozen child cases](../../../run-logs/torture/verified-20261113-s1731/report.md) · [Seeing child scenario](../../../tests/seeing_torture/test_executor_faults.py) · [Readiness review R6](../SINGLE-DRONE-READINESS.md#r6-make-cancellation-and-failure-postconditions-explicit-p0)

`reserve_command` permits landing to interrupt an ordinary action. `run_child_action` then tries cancellation and waits through its drain grace period, which is 15 seconds in the current source. `child_pending_` stays set if no rejection or result is received. That prevents dispatch of the queued landing when the vehicle operation remains unresolved. [Mission executor](../../../src/mission_execution/src/mission_execution_node.cpp#L66)

## Root cause

The same application endpoint handles ordinary serialized intent and an urgent request for physical recovery. The endpoint controls a child action, not an independent authority path. An accepted ROS cancel request means the server entered cancellation processing. It does not prove the aircraft stopped or the child returned authority. A process coming back also does not prove what the aircraft did while it was absent. [ROS 2 action states and cancel service](https://design.ros2.org/articles/actions.html)

## Proposed fix

1. Keep the single vehicle authority and the existing late-acceptance cancellation. Represent a child with unresolved acceptance or termination as an explicit condition. Reject new ordinary motion and handle duplicate Land requests consistently while that condition holds.
2. Return a timely application result or progress message that distinguishes landing queued, landing dispatched, descent confirmed, landed and disarmed, externally controlled, and landing unconfirmed. If the action result type cannot be changed compatibly, provide stable diagnostic codes plus human-readable text and preserve `success=false` for unconfirmed outcomes.
3. Assign urgent recovery to the pilot’s commissioned independent RC or ground-station path and the configured PX4 failsafes. Verify the path remains available when the companion or ROS link fails. Keep PX4 preflight, pilot authority, and applicable failsafes in control. Do not publish competing ordinary setpoints to compensate for unknown child state. [PX4 Hold mode](https://docs.px4.io/v1.17/en/flight_modes_mc/hold) · [PX4 Offboard loss parameters](https://docs.px4.io/v1.17/en/flight_modes/offboard#offboard-parameters)
4. Reconcile after an unresolved result using a late terminal response or explicit recovery evidence from the vehicle-control owner plus fresh PX4 mode and status. Associate reconciliation with the specific session and goal. Keep stored native routes inspectable after cancellation. A crashed server with an already-stored route can leave PX4 executing independently.
5. Set a published response budget based on measured cancellation and recovery data. Budget the normal drain separately from the operator notification deadline. The result should say when landing was never sent and identify the last confirmed vehicle state.

## Verification

- Exercise late acceptance, refused cancel, stuck worker, process death, lost result, duplicate Land, and a simultaneous successful motion result. Assert one authority, bounded diagnostics, and no conflicting child dispatch.
- In SITL, verify landing during cancellable motion and an independent recovery exercise when the companion backend is unavailable. Check native Hold, descent, touchdown, and disarm from PX4 telemetry, with the application result and timestamps in the same record.
