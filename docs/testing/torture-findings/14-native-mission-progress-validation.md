# The executor trusts impossible onboard mission progress

## Issue

A child can report action success with an invalid waypoint count and the public mission can proceed or succeed. A separate source-level risk exists when a raw MAVSDK progress sample has the correct item count but belongs to a different run or stored mission.

## Failure mode and location

The November 19 review records accepted child success with zero completed waypoints for a one-waypoint route and with `UINT32_MAX` completed waypoints. `execute_mission` forwards child feedback counts, copies `completed_waypoints`, and tests the generic action outcome. It does not require the count to match the exact route it dispatched. In vehicle control, `OnboardMission::upload` filters progress on `current` range and `total`, then preserves the maximum. That filter cannot distinguish an old mission of the same length. The current raw test evidence establishes malformed child acceptance. Same-length mission confusion remains a protocol test requirement. [Progress findings R9 and R12](../SINGLE-DRONE-READINESS.md#work-required-to-complete-the-single-drone-baseline) · [Executor dispatch](../../../src/mission_execution/src/mission_execution_node.cpp#L836) · [MAVSDK callback](../../../src/vehicle_control/src/onboard_mission.cpp#L181)

## Root cause

The generic action status and boolean confirm a child-reported outcome. They do not validate semantic progress or session identity. PX4 mission items include takeoff and may include ROI and landing commands. A raw mission item sequence differs from a count of geographic waypoints. MAVLink describes optional plan identity fields in `MISSION_ACK` and `MISSION_CURRENT`. The high-level MissionRaw progress callback available to this code supplies current and total. [FlyMission action](../../../src/swarm_interfaces/action/FlyMission.action) · [MAVSDK MissionRaw API](https://mavsdk.mavlink.io/v4/en/cpp/api_reference/classmavsdk_1_1_mission_raw.html) · [MAVLink Plan IDs](https://mavlink.io/en/services/mission.html#plan-ids)

## Proposed fix

1. In `execute_mission` bind the dispatched route’s expected geographic count and expected terminal phase to the child. Check feedback bounds and monotonicity for that operation. Treat impossible updates as a child protocol failure. On successful completion, require the exact expected count before dispatching orbit, landing, or public success. Accept zero only for a valid dispatched empty waypoint list, including a takeoff-only orbit prefix.
2. Apply the same semantic check to the remaining children. Require finite, consistent completed revolutions for orbit and the existing landing postcondition for a Land result. Use fresh state to confirm the expected native Hold or landed-and-disarmed phase before admitting a dependent handoff. Preserve partial verified progress on failure and record the invalid child value separately.
3. In vehicle control associate each progress record with the selected vehicle and an upload or execution generation. Reset state on upload, reconnect, detected external replacement, and process restart. Discard callbacks from a prior generation. Require confirmed initialization and Mission entry after upload before accepting terminal progress.
4. Verify on the pinned PX4 and MAVSDK versions whether nonzero MAVLink plan IDs are produced and accessible through the existing boundary. Use them for identity if supported. Where a trustworthy ID is unavailable, retain serialized upload, initialization, freshness, and external-change checks. Consider a bounded readback where identity is ambiguous. A same-length count alone cannot establish identity. Report unconfirmed progress on an unresolved replacement or reconnect. [MAVSDK v4.2.0 release](https://github.com/mavlink/MAVSDK/releases/tag/v4.2.0)

## Verification

- Use synthetic child counts of zero, exact, partial, greater than expected, regressing, and `UINT32_MAX`. Cover invalid feedback before a valid result and valid empty prefixes. Assert no dependent dispatch after an invalid outcome.
- In SITL test normal mission with ROI and Land, missing progress, stale same-length progress, external replacement, and reconnect. Save the system ID, upload evidence, raw indices, mapped geographic counts, and verified final PX4 state.
