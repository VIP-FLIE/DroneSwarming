# Native PX4 mission lifecycle

## Issue and evidence

The native route path already delegates static waypoints to PX4 through MAVSDK `MissionRaw`. The retained
SITL summary reports that an uploaded route could continue and land after vehicle control was killed while
the agent and ground station remained running. The application must treat a missing Pi or an uncertain
status as an aircraft whose route may still be active. At the source baseline, the upload callback used
item count and a maximum sequence number as progress evidence. Seeing tests recorded accepted success for impossible child
waypoint counts. Same-length traffic and external replacement are source-visible protocol risks that need
fault injection on the pinned stack.
[Mission upload](../../src/vehicle_control/src/onboard_mission.cpp#L132) ·
[Executor mission handling](../../src/mission_execution/src/mission_execution_node.cpp#L996) ·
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

## Executor checkpoint evidence

`c677ed5c9f30da24f69f2acd97e8f3389de8224e` validates child waypoint counts and ROS result status and checks
terminal phases in the original connection epoch. It retains the last validated count on invalid progress.
The fixture and documentation revision `7e7d992915491a095d4847b3bc2448c24e0461d9` has identical `src/`
and `scripts/` trees.

The pinned Linux amd64 image `drone-swarming:px4-v1.17.0` resolved to
`sha256:cc5ca5037f4ad316e67d2c0c6ffac47b4959cdfdf48222d37a1e11a1bbf0003b` with ROS 2 Jazzy,
PX4 and `px4_msgs` v1.17.0, and MAVSDK 4.2.0. Both runners use isolated Docker networking and private IPC.
The seeing cases launch `mission_execution` and synthetic ROS peers in domain 83, with a 0.3-second
telemetry timeout and 0.5-second action-server and starting-position timeouts. Artifact paths are relative
to `/tmp/droneswarming-campaign.XQz4Se/`.

| Check | Evidence |
| --- | --- |
| Historical malformed child progress | The synthetic run based on `2d682dbf73bc369f8ea6fdbc4766f3c8d2e4a547` with Plan 06 changes in the worktree accepted zero completed waypoints on a one-waypoint route and `UINT32_MAX` as successful. See `plan-06/run-logs/seeing-test-20261130T210523Z-BIIYRv/cases/report.md`. |
| Pinned workspace build | All eight packages built on clean `c677ed5`. See `plan-05/run-logs/packages-test-20261130T211644Z-fYH4c9/build.log`. |
| Package tests | `colcon test-result --verbose` reported 157 tests, zero errors, zero failures, and zero skips on clean `c677ed5`. `mission_execution` passed 20 command authority tests and six geometry tests. See `plan-05/run-logs/packages-test-20261130T211644Z-fYH4c9/test-result.log` and `test-results/`. |
| Targeted seeing | Nine native-child cases passed on clean `c677ed5`. They cover invalid counts, status conflicts, local-frame reset, native Hold, landing and disarm, a zero-waypoint prefix, and an incomplete orbit. See `plan-05/run-logs/seeing-test-20261130T211647Z-bTTw9G/cases/report.md`. The installed executor binary SHA-256 is `658d93045d7a25d36dc5be39dbbab5d4bfdb52977e1924e9b970db169da93fe2`. |
| Targeted seeing rerun | The same nine cases passed on clean `7e7d992`. The installed executor binary SHA-256 matched the first run. See `plan-05/run-logs/seeing-test-20261130T212114Z-3XczAv/cases/report.md`. |
| Fixture lint | Pinned Ruff passed lint and formatting for `harness.py` and `test_executor_faults.py` on `7e7d992`. |

At this executor checkpoint, open acceptance work included MAVSDK/PX4 stored-route identity, direct protocol
and link-loss SITL checks, restart and replacement reconciliation, and the Plan 04 explicit WGS84/AMSL
landing integration. The fleet
landing contract requires a fixed recovery position validated with the immutable geographic route before upload.

## Flight-enabled SITL baseline

Revision `3d6c0b906d25fa3a7c41519413b7aeae71dd8b67` built all eight packages in the pinned Linux amd64 image
and passed `FT-01` with `vip_x500` in `vip_windy`. The container used disabled networking, private IPC,
loopback for PX4 and the XRCE-DDS Agent, and a loopback ground-station heartbeat. PX4 checks and failsafes
remained enabled. The application used the `native` capability profile with flight commands enabled.

PX4 uploaded six mission items, completed all four waypoints within the 0.5 m tolerance, landed, and
disarmed. The largest waypoint position error was 0.496 m. All 515 rows in `vehicle-state.csv` recorded
zero Offboard setpoint publications. The native action completed in 35.04 seconds.

The revision, test command, flight report, telemetry, and PX4 ULog are under
`run-logs/qualification/native-ft01-3d6c0b9/`. Command reconciliation and stored-route changes require a
fresh run on the integrated revision.


## Native protocol and landing evidence

The protocol uses MAVSDK 4.2.0 MissionRaw for transfer and MavlinkDirect for targeted upload acknowledgments
and stored plan progress. PX4 v1.17.0 at `d6f12ad1c4f70ad3230afd7d86e971421e02fef4` emits the plan CRC in
`MISSION_ACK.opaque_id` and `MISSION_CURRENT.mission_id`. The pinned Linux amd64 image uses Ubuntu 24.04,
ROS 2 Jazzy, and JsonCpp `1.9.5-6build1`. Its image ID is
`sha256:cc5ca5037f4ad316e67d2c0c6ffac47b4959cdfdf48222d37a1e11a1bbf0003b`.
[PX4 mission protocol source](https://raw.githubusercontent.com/PX4/PX4-Autopilot/v1.17.0/src/modules/mavlink/mavlink_mission.cpp) ·
[MAVSDK MavlinkDirect interface](https://mavsdk.mavlink.io/v4/en/cpp/api_reference/classmavsdk_1_1_mavlink_direct.html)

| Check | Evidence |
| --- | --- |
| Native FT-01 | Clean `65e700bb049efc68df0e6c32138a7f7ddfe77090` passed. The controller verified plan ID `1936163910` by reading back six items before arming. Four geographic waypoints, PX4 completion, touchdown, and disarming were observed for that mission. See `plan-05/run-logs/sitl-test-20261130T224037Z-My50de/runs/20261130T224543Z/`, including `qualification.status`, console logs, the telemetry bag, and the ULog. |
| Initial full package run | The clean `65e700b` build passed all eight packages. `colcon test-result --verbose` reported 205 tests and two failure entries for one existing bringup case. The first coordinate-reset case timed out waiting for the public goal response. The native mission, executor, and planner package tests passed. See `plan-05/run-logs/packages-test-20261130T224010Z-Q8MQga/test-result.log`. |
| Explicit landing package and synthetic regressions | Clean `484cb425e4271ad7f31b07d72da78a4239dd0e3b` passed 174 scoped package tests, ten seeing cases, and the targeted blind regression for malformed geographic uploads. The empty legacy landing request was rejected before SDK discovery. See `plan-05/run-logs/plan05-verified-landing-484cb42/`. |
| ROI and explicit landing SITL | Clean `484cb42` verified plan ID `1168989210` with Takeoff, ROI setup, one waypoint, ROI clear, and Land. The selected route ended landed and disarmed 0.980 m horizontally from its explicit recovery destination. See `plan-05/run-logs/plan05-verified-landing-484cb42/runs/20261130T225156Z/explicit-landing.json`, console logs, telemetry bag, and ULog. |
| Active final position check | Clean `168b6e9de473b83e8dbc71832e44cbb5e24fca59` passed 174 scoped package tests, the ten seeing cases, and the targeted blind case. The simulated ROI and explicit landing repeated with plan ID `361572868` and 1.083 m horizontal touchdown error. See `plan-05/run-logs/plan05-final-progress-168b6e9/` and `runs/20261130T225704Z/explicit-landing.json`. |
| First mission-link loss attempt | PX4 startup stopped on the stale ULog symlink from the prior simulation in the same container. The attempt ended before an aircraft state was available. See `plan-05/run-logs/plan05-final-progress-168b6e9/runs/20261130T225752Z/console/px4.log`. |
| Fresh-container mission-link loss retry | `834cd14` contained the same source as `168b6e9`. A controlled MAVLink-only interruption during armed Auto Mission aborted the ROS route after 3.070 seconds. The independent DDS feed confirmed native Hold in the same epoch. Public Land succeeded using DDS and reported landed, disarmed and outside Offboard. Offboard setpoint count remained zero. See `run-logs/qualification/native-mavlink-loss-168b6e9/native-link-loss.json`. |

The controller and executor use the startup-only `require_explicit_landing` parameter for fleet admission.
The [explicit landing example](../../src/mission_planner/examples/explicit-landing-fleet.json) assigns separate
WGS84/AMSL recovery locations. The [deployment plan](09-pi-deployment-and-recovery.md#sitl-recovery-evidence) records simulated loss of
the companion application and XRCE agent, together with independent PX4 recovery.


## Stored identity, idle restart, and denied startup

The new cases use the pinned PX4 v1.17.0 Linux amd64 image and its MAVLink 2 XML. The tests use the standard
mission service on the isolated ground-station endpoint. They retain the independent PX4 progress IDs,
mode, arming and landed observations, application diagnostics, state bag, and ULog.
[Runner commands](../testing/README.md#native-mission-identity-and-start-denials) ·
[PX4 Mission mode](https://docs.px4.io/v1.17/en/flight_modes_mc/mission)

| Check | Observed result and artifacts |
| --- | --- |
| External replacement and same-count progress | Clean `67c207d1ce5263278ba10d4cc02a8b7353078499` passed NATIVE-01. PX4 accepted a four-item replacement during airborne Mission, changing ID `1584713058` to `4105811012`. The old ROS route aborted after 0.959 seconds with zero completed waypoints and reported the mismatched ID at item 1 of 4. The ground station independently recorded the new ID and count, confirmed armed Hold with 0.074 m maximum settled drift over three seconds, and verified Land, touchdown, and disarm. See `plan-05/run-logs/sitl-test-20261130T233131Z-OgXcqu/runs/20261130T233716Z/`. |
| Equal-content re-upload and enabled companion restart | In the same NATIVE-01 run, on-ground re-upload retained ID `4105811012` and the normalized route items. Readback after an idle restart with flight commands enabled returned the same ID and items. Independent PX4 observation covered five seconds after restart with no arming or Mission entry. See `independent-px4.jsonl`, `mission-progress.json`, and `application-restarted.log` in the NATIVE-01 run. |
| Mission feasibility and arming denials | The initial NATIVE-02 run at `67c207d` passed with `MIS_TKO_LAND_REQ=3` and `COM_ARMABLE=0`. A route that omitted Land failed native verification before arming. A complete route verified its four stored items and PX4 temporarily rejected command 400. Both ROS results were aborted with zero completed waypoints. Independent PX4 telemetry recorded no arming or Mission entry. See `plan-05/run-logs/sitl-test-20261130T233131Z-6Be4cN/runs/20261130T233717Z/`. |
| Competing upload denied | Clean `7e438b8895fcba0c5e4e323a8ecc7ab180d51301` repeated both NATIVE-02 startup denials and passed the transfer check. PX4 acknowledged the ground station's transfer with an item request, then refused the application's competing upload. The ROS result reported `Mission upload failed: Protocol Error`. Once the ground station canceled its transfer, the stored four items and ID `84938289` matched the prior readback. Independent telemetry recorded the vehicle disarmed and out of Mission. See `plan-05/run-logs/sitl-test-20261130T233442Z-FqnYAm/runs/20261130T234022Z/`. |

The three runs built all eight packages. The [fleet transport plan](10-fleet-identity-and-peer-transport.md)
records crossed MAVLink endpoint rejection in a separate two-aircraft SITL run.

Native arm64 and macOS ARM64 build qualification and supervised hardware checks remain open.

## Native mission timing regression evidence

Clean `f96dc792fb0f74b7e8f934a42d25c491a4564b8c` built `vehicle_control` in the pinned Linux amd64 image
using the existing `af43003` dependency overlay. Its scope included 82 package tests with zero errors,
failures, or skips. Artifacts are under `plan-05/run-logs/native-timing-f96dc79/`.

- The arming fixture presents valid armed and landed state after confirmed arming. The production request
  decision returns Auto Mission on the uninterrupted input and suppresses its command on cancellation
  or a changed connection epoch. The command boundary independently checks cancellation before sending.
- The transfer fixture cancels an upload and expires its drain before issuing the fake SDK completion.
  The pending predicate blocks replacement until that upload callback completes. The separate item
  selection future remains pending and returns its own timeout result. See
  `build/vehicle_control/test_results/vehicle_control/test_onboard_mission.gtest.xml`.
- The ordinary networkless FT-01 reused the same `f96dc79` `vehicle_control` build with the `af43003`
  dependency overlay. The node SHA-256 was `07b5e40ac889270282f2dfc91a315a879cbbdcdb7108a06979f89704144587c7`.
  Plan `3917502103` verified six stored items and completed four waypoints before landing and disarming.
  The test and qualification statuses were zero. See `runs/20261201T000309Z/` for the case report,
  application console, telemetry, and ULog.
