# Native PX4 mission lifecycle

## Issue and evidence

The native route path already delegates static waypoints to PX4 through MAVSDK `MissionRaw`. The retained
SITL summary reports that an uploaded route could continue and land after vehicle control was killed while
the agent and ground station remained running. The application must treat a missing Pi or an uncertain
status as an aircraft whose route may still be active. The current upload callback uses item count and a
maximum sequence number as progress evidence. Seeing tests recorded accepted success for impossible child
waypoint counts. Same-length traffic and external replacement are source-visible protocol risks that need
fault injection on the pinned stack.
[Mission upload](../../src/vehicle_control/src/onboard_mission.cpp#L132) ·
[Executor mission handling](../../src/mission_execution/src/mission_execution_node.cpp#L893) ·
[Progress finding](../testing/torture-findings/14-native-mission-progress-validation.md) ·
[Recorded SITL link limits](../testing/SINGLE-DRONE-READINESS.md#what-the-existing-evidence-establishes)

## Implementation

1. Keep PX4 Mission mode for static routes and MAVSDK for native mission transfers. Keep geographic route
   items and MAVLink progress inside `vehicle_control`. Introduce explicit per-route states for verified
   vehicle discovery, transfer pending, stored and verified, ready to arm, Mission entered, terminal phase
   and uncertain outcome. Bind them to the local session, physical vehicle binding, ROS goal, and stored
   plan identity. Keep mode and arming commands on the adapter path selected in 03.
   [PX4 Mission mode](https://docs.px4.io/v1.17/en/flight_modes_mc/mission) ·
   [MAVSDK MissionRaw](https://mavsdk.mavlink.io/main/en/cpp/api_reference/classmavsdk_1_1_mission_raw.html)
2. Treat upload, cancel and first-item selection as separate protocol operations. Give each a bounded
   lifetime with one owner. Await transfer terminal state or reconcile stored contents before allowing
   another transfer. Protect callbacks with an operation generation and unsubscribe before destruction.
   After upload, check the same vehicle binding, fresh landed/disarmed and healthy PX4 state, connection,
   captured start movement, remaining deadline and plan identity before any arming. A cancellation between
   upload and mode entry cannot cause delayed arming or start. If a command may already have reached PX4,
   reconcile using 03 and 06 and report the actual stop state.
3. Verify PX4's `MISSION_ACK.opaque_id` and `MISSION_CURRENT.mission_id` on v1.17.0 and inspect MAVSDK 4.2.0
   for a supported way to observe them. Prefer a supported SDK listener and preserve MissionRaw transfer
   semantics. If direct ID observation is unavailable, use fresh readback and comparison to establish stored
   contents before arming, and test which mission-change and progress events the SDK exposes during
   execution. Normalize readback according to the pinned PX4 encoding and exclude transfer metadata such as
   transient sequence selection. A reconnect or suspected replacement requires new identity evidence. Mark
   live progress unconfirmed if available observations cannot establish identity.
   [MAVLink plan IDs](https://mavlink.io/en/services/mission.html#plan-ids) ·
   [PX4 v1.17.0 mission protocol implementation](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mavlink/mavlink_mission.cpp#L242)
4. Track ordered raw mission items and map them to geographic waypoints. Use pinned-stack evidence to define
   what each progress message means for item selection, item reached, and completed mission. Filter by route
   identity, operation and connection epoch. Require fresh mode and terminal observations independently from
   item counts. PX4 can advance past an item under documented mission rules. Record how the application
   interprets reported progress versus independently measured physical coverage. Include takeoff-only,
   waypoint, ROI, and terminal landing items in the tests.
5. Validate child feedback and results in `mission_execution` against the exact dispatched route and
   expected handoff. Reject impossible or regressing counts and conflicting statuses. Require the expected
   final waypoint count on success, including zero for a valid takeoff-only prefix. Report the last verified
   partial count on failure. Before dependent orbit or Land dispatch, use fresh state to confirm the
   expected handoff and reuse the outcome contract from 06.
6. Add explicit landing intent for the qualified fleet profile. Validate a declared recovery destination and
   altitude contract under 04. Current version 1 and 2 examples and typed callers that rely on legacy
   final-waypoint landing retain their documented behavior outside the restricted fleet profile, or receive
   an explicit migration. Handle an empty route explicitly. Confirm the landing item's interpretation on
   v1.17.0 and require landed and disarmed state for terminal success. Bound native Hold confirmation
   separately from settled motion.
7. Reconcile stored missions after cancellation, reconnect and restart. Define when an operator may inspect,
   keep, replace or clear a known stored route and which mode/state permits it. Disable automatic resume,
   re-arm and route replacement for the initial deployment. During flight, documented lost-link behavior is
   resolved by PX4's commissioned profile and the local operator path. A companion restart cannot acquire
   the active route from a waypoint count. Record ambiguous ownership for 06 and keep the recovery volume
   reserved for 11.

## Acceptance tests

| Test | Required assertion |
| --- | --- |
| Valid waypoint route, ROI route, takeoff-only prefix, and explicit native landing | Uploaded bytes and expected geographic count agree. Success requires the declared terminal phase |
| Wrong system, no discovery, upload rejection, canceled transfer, late transfer callback, and cancellation between arming and mode entry | Transfer and command outcomes are bounded. No automatic late start. Reconciliation identifies stored-state uncertainty |
| Missing, delayed, replayed and same-count progress, external replacement and reconnect | Old or foreign progress cannot complete the action. Evidence identifies the route and observed state |
| Permissive child reports zero, partial, excessive, regressing, or contradictory progress | No dependent stage after invalid progress. Preserve the last verified count |
| Stop during active mission, loss of the Pi application and loss of individual links | Verify actual native behavior, cancellation postcondition, and independent recovery on SITL. Record whether PX4 continues and where it lands |
| Restart with a stored mission, new mission with the same route content, and duplicate uploader | No automatic re-arm or resume. Recover only after an explicit, verified decision |

## Repository changes

- Update `onboard_mission.cpp`, `onboard_mission_execution.cpp`, `mission_execution_node.cpp`, and the
  affected source actions or services. Extend `test_onboard_mission.cpp`, `test_command_authority.cpp`, and
  the seeing mission progress cases. Add pinned SITL mission protocol and dual-link fault cases to the
  harness from 08.
- Update [PX4 onboard missions](../architecture/PX4-ONBOARD-MISSIONS.md),
  [JSON guide](../architecture/JSON-FLIGHT-PLANS.md), `vehicle_control`, `mission_execution`, planner and
  interface READMEs. Document legacy landing and add a validated fleet landing example under
  `src/mission_planner/examples/`.
- Keep MAVSDK 4.2.0 and the pinned build paths. If a new MAVSDK plugin is needed to observe protocol
  metadata, verify its availability and footprint on amd64 and arm64, and update dependency declarations,
  Docker targets, the native installer, and setup docs where affected. Capture mission identity and stored
  route inspection in the SITL and Pi run artifacts.
