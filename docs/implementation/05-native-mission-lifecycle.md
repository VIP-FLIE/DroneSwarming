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

Open acceptance work includes MAVSDK/PX4 stored-route identity, direct protocol and link-loss SITL checks,
restart and replacement reconciliation, and the Plan 04 explicit WGS84/AMSL landing integration. The fleet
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
