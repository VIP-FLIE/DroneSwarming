# Remaining implementation and qualification work

The eleven numbered plans and their evidence remain in the [implementation index](README.md). The
pre-campaign versions are in Git at `ca0ecd9`. This checklist tracks unfinished work from those plans and
findings from integration. Use the numbered plans for acceptance criteria and the implementation report
for completed work and exact run revisions. [Implementation validation report](../testing/IMPLEMENTATION-VALIDATION.md)

The clean application at `c065f1e` built all eight packages and passed 266 tests. At `af43003`, FT-00,
native FT-01 on both command transports, revised FT-02, and both fixed-sector scenarios passed in
isolated Linux amd64 PX4 SITL. FT-03 through FT-07 have passing runs on earlier revisions. The integrated
fault campaigns recorded five unpaced request-burst failures. [Verified runs and fault findings](../testing/IMPLEMENTATION-VALIDATION.md#verified-runs)

## DDS load, startup, and test infrastructure

- [ ] **Define and verify the supported request load.** At `af43003` the blind executor and planner burst
  cases missed their 5 s and 10 s deadlines. In the seeing campaign, clients received 14/48 vehicle
  replies, 12/48 executor replies, and 18/128 planner replies within 5 s. Earlier traces found gaps before
  server and client take even though each request taken by the server produced a response submission.
  Paced single-client runs passed. Measure startup and steady state with multiple simultaneous clients,
  on Linux and on the Pi. Declare per-client and per-aircraft limits for rate, concurrency, payload, and
  response time. Decide whether the client and middleware settings need changes. At supported load,
  verify bounded outcomes, one ordinary owner, the Land response budget, resource bounds, and a
  post-load canary. Keep the original unpaced cases as separately reported stress measurements.
  [Overload measurements](../testing/OVERLOAD-VALIDATION.md) · [Plan 08](08-test-infrastructure-and-overload.md)
- [ ] **Resolve the planner startup response timeout.** Staging the direct planning canary before starting
  the executor passed 16 repetitions. The original parallel startup reproduced a Fast DDS response-send
  timeout after about 100 ms. Exercise overlapping startup and reconnect with the real planner and
  executor. Verify a supported readiness or bounded recovery behavior under the pinned RMW, with a
  regression that exercises the original timing window. [Startup replay](../testing/OVERLOAD-VALIDATION.md#planner-service-startup-replay)
- [ ] **Verify hosted CI and replay from saved evidence.** Run the package, synthetic, docs, and scheduled
  headless PX4 jobs in GitHub Actions. Verify artifact upload and try a controlled failure. Use a fresh
  checkout to replay a scenario from the recorded revision, image, parameters, test corpus, and seed.
  Reconcile the November 19 planner snapshot if the original executed bytes become available. Record
  them as missing evidence if they remain unavailable. [Plan 08 verification record](08-test-infrastructure-and-overload.md#verification-record)
- [ ] **Run diagnostic sanitizer builds.** Exercise worker teardown and numeric encoding with separate
  AddressSanitizer and UBSan builds. Check that the conversion instrumentation fires on an intentional
  control. Preserve symbolized per-process traces and use deterministic tests for narrowing cases outside
  sanitizer coverage. [Plan 04](04-preflight-and-limits.md) · [Plan 08](08-test-infrastructure-and-overload.md)

## Single-aircraft simulator gaps

- [ ] **Close remaining telemetry and control transition checks.** Exercise PX4 restart with the agent still
  running, agent restart with PX4 running, and simulation pause or clock reset with queued samples. Check
  independent stream expiry, fresh evidence before readmission, and output withdrawal on epoch changes.
  Cover the remaining takeover and cancellation phases in the retained capability profiles and verify zero
  stale Offboard output. [Plan 01](01-telemetry-clocks-and-frames.md) · [Plan 02](02-flight-authority-and-capabilities.md)
- [ ] **Qualify the PX4 command transport for the retained operations.** Topic is the startup default. Native
  FT-01 and dual-aircraft routing passed on both transports. Exercise the original ACK burst with an
  independent concurrent client against the actual pinned replier, including late replies and reconnect.
  Compare command coverage, intermediate results where supported, and same-epoch state confirmation.
  Use the Mac and bench results before selecting the deployment default. [Plan 03](03-px4-command-transactions.md)
- [ ] **Verify the mission-transfer timing windows against PX4.** Deterministic tests cover an interruption
  after confirmed arming and a late SDK callback after upload cancellation. Ordinary FT-01 passed with the
  same controller build. In isolated SITL, exercise cancellation during upload and between arm and Mission
  entry, interrupted or missing protocol responses, and reconnect with an uncertain stored plan. Verify
  independent mode, arming and stored-plan observations, no late start, and an explicit unknown outcome
  when reconciliation is incomplete. Document the operator procedure to inspect, keep, replace, or clear a
  stored route. [Plan 05](05-native-mission-lifecycle.md)
- [ ] **Finish action shutdown and handoff coverage.** Reproduce SIGINT and SIGTERM during startup, planning,
  command wait, transfer, and result delivery on the pinned Linux and Mac paths. Exercise executor and
  controller stop or restart during the remaining handoffs. Record the client deadline, terminal result or
  unknown state, physical state, and cleanup separately. Verify that a restarted process cannot renew the
  old lease and that the operator is notified when ROS Land was never sent. [Plan 06](06-action-recovery-and-shutdown.md)
- [ ] **Finish the recovery matrix for the deployment profile.** Six single-aircraft recovery scenarios and
  one additional GNSS-loss case passed in isolated SITL. Test the remaining position degradation, combined
  faults, and ground-station-present and absent cases required by the selected profile. Observe the selected
  PX4 mode, authority, stopping and touchdown independently, including cases where ROS cannot dispatch Land.
  [Plan 09 recovery evidence](09-pi-deployment-and-recovery.md#sitl-recovery-evidence) · [Required fault matrix](../testing/SINGLE-DRONE-READINESS.md#required-fault-test-matrix)

## Optional trajectory and orbit

- [ ] **Decide the timed-trajectory requirement and supported profile.** FT-02 passed at a 0.8 m/s reference
  and FT-04 at 1 m/s with their established spatial limits. FT-02 at 3 m/s and FT-04 at 2 m/s exceeded the
  tracking guard. Keep those failures in the evidence. Define any needed timing and speed envelope and test
  ordered visits, cross-track error, speed, acceleration, elapsed time, Gazebo real-time factor, and recovery
  on the final revision. Keep optional operation admission tied to the qualified profile.
  [Plan 07 trajectory evidence](07-trajectory-and-orbit.md#timed-trajectory-checkpoint)
- [ ] **Complete independent route and orbit assertions.** Preserve the passing FT-03 orbit and add or verify
  independent measurement of actual orbit progress and native-mission lane coverage for retained features.
  Recheck missing samples, estimator reset, impossible motion, takeover, cancellation, and settled hold
  without relying solely on the controller's own progress counters. [Plan 07](07-trajectory-and-orbit.md) · [G2 baseline gate](../testing/SINGLE-DRONE-READINESS.md#g2-declare-the-single-drone-baseline-complete)
- [ ] **Evaluate the alternate trajectory backend.** Obtain the matching PX4 ROS 2 Interface Library
  `release/1.17`, which was absent from the pinned image and local overlays. Compare one maneuver in SITL
  against the current setpoint path using tracking and dynamics metrics, setpoint gaps, and takeover
  behavior. Measure dependencies and runtime cost on arm64 before deciding on adoption.
  [Plan 07 library availability](07-trajectory-and-orbit.md#px4-ros-2-interface-library-availability)

## Native builds and aircraft qualification

- [ ] **Reproduce the build on Apple Silicon and Raspberry Pi 4.** Run the Mac ARM64 simulator and relevant
  command, telemetry, and shutdown checks. On Pi, build the same reviewed revision with and without tests
  and run the qualification suite. Record package versions, resolved ABI and libraries, startup settings,
  and matching ROS interface overlays. [Mac setup](../setup/MACOS.md) · [Pi setup](../setup/HITL-PI-SETUP.md) · [Plan 09](09-pi-deployment-and-recovery.md)
- [ ] **Measure the actual 4 GB Pi under mission load.** Run the readiness soak with intended payload and
  logging, including cold startup, steady state, reconnect bursts, and shutdown. Record CPU, memory,
  scheduling delay, telemetry or setpoint gaps, command latency, I/O, link utilization, temperature,
  throttling, and undervoltage. Set limits from measured headroom and the applicable PX4 deadlines.
  [Plan 09](09-pi-deployment-and-recovery.md) · [G1 readiness gate](../testing/SINGLE-DRONE-READINESS.md#g1-approve-one-restricted-autonomous-hardware-flight)
- [ ] **Complete supervised props-off commissioning.** Verify that DDS and MAVLink reach the same physical
  flight controller, check reconnect, estimator validity and uncertainty, disabled startup, duplicate
  process handling, command transport, and separate Pi and controller power. Record actual PX4 failsafe
  settings and verify independent pilot access when ROS, the Pi, or one link is unavailable. Qualify the
  commissioned native standalone takeoff height and handoff if that action is retained.
  [G0 bench gate](../testing/SINGLE-DRONE-READINESS.md#g0-supervised-props-off-integration) · [Plan 01](01-telemetry-clocks-and-frames.md) · [Plan 02](02-flight-authority-and-capabilities.md) · [Plan 09](09-pi-deployment-and-recovery.md)
- [ ] **Establish and enforce field limits.** Survey the site anchor, altitude datum, clearance, and recovery
  areas. Measure navigation uncertainty, stopping behavior, landing dispersion, and endurance with the intended
  payload and wind limits. Apply the approved geometry and mission-duration allowance to the commissioned
  launch profile. Verify out-of-envelope plans are rejected before dispatch and that permitted routes retain
  time and energy for recovery and landing. [Plan 04](04-preflight-and-limits.md) · [Plan 09](09-pi-deployment-and-recovery.md)
- [ ] **Complete the staged single-aircraft release gates.** Freeze the reviewed revision, test corpus, launch
  profile, and PX4 parameter export. Complete the required repeated SITL checks and supervised G0–G2
  qualification for the retained features. Record every attempt, independent flight measurements, recovery
  outcomes, limits, and operator signoff. Publish the versioned capability statement and complete release
  review. [Single-aircraft qualification gates](../testing/SINGLE-DRONE-READINESS.md#qualification-sequence-and-acceptance-evidence)

## Fleet and fixed-sector qualification

- [ ] **Qualify the deployed permissions boundary.** The isolated mock policy enforced peer and operator
  permissions. The unconfigured XRCE agent delivered no status to the enforcing observer. Qualify the
  actual agent with enforceable permissions or a separate controller-local graph. Verify the commissioned
  controller and links, authorized operator endpoints, and denial of raw control from the peer network.
  [Plan 10 implementation checkpoint](10-fleet-identity-and-peer-transport.md#implementation-checkpoint)
- [ ] **Verify discovery and peer rebind on the intended network.** Test both directions without a ground
  relay, asymmetric loss, a changed boot, and delayed prior-session reports. Compare multicast and static
  peers where needed and measure discovery, reconnect, and Pi radio load. The simulator already passed
  expiry and same-boot rejoin. Require current identity, session, and plan evidence for a new boot while
  the affected reserves stay assigned. [Plan 10](10-fleet-identity-and-peer-transport.md) · [Plan 11](11-leaderless-search-coordination.md)
- [ ] **Verify lost admission reply and restart in dual PX4 SITL.** The coordinator's 10 s unknown deadline,
  durable one-shot claim, and Land ordering barrier have deterministic and synthetic coverage. Exercise a
  lost admission reply with an actual admitted native sortie and restart the coordinator. Verify the lack
  of replay, the operator notification, and independent reconciliation or recovery when the action remains
  unknown. [Plan 11 admission response loss](11-leaderless-search-coordination.md#admission-response-loss)
- [ ] **Qualify fleet recovery containment and separation.** Use independent simulation truth to cover one
  aircraft in Return or low-battery Land while the other continues, simultaneous recovery, peer partition,
  and a failed companion with its stored mission still active. Check departure, route, hold, return, and
  landing volumes against declared margins. Base deployed separation on measured localization and tracking
  error, latency, stopping distance, wind, and airframe effects. Complete Pi integration and staged
  two-aircraft qualification before adding a third. [Plan 11](11-leaderless-search-coordination.md) · [Fleet readiness conditions](../testing/SINGLE-DRONE-READINESS.md#conditions-for-two-drones-then-three)
- [ ] **Revisit dynamic sector reassignment after fixed-sector qualification.** Keep an unknown peer's reserve
  assigned. Require an explicit release and verified clearance or independently verified recovery before
  designing a transfer. Any adopted transfer needs one accepted owner under duplicates, delay, partition,
  and restart. [Plan 11 implementation](11-leaderless-search-coordination.md#implementation)

## Work order and completion

The DDS investigation, hosted CI, single-aircraft SITL gaps, and native build verification can proceed in
parallel. The optional backend comparison can run independently when the matching dependency is available.
The deployed profile depends on native builds, Pi load evidence, and bench commissioning. Staged fleet
flight follows single-aircraft qualification, controlled peer transport, and isolated fleet recovery tests.

For each fix, add or extend the applicable regression, run it, and update affected documentation, torture
cases, examples, and flight plans. Keep state changes with the owning orchestration code and test decisions
with explicit inputs. On the final integrated revision, rerun the package and isolated fault tiers and every
retained flight case. Record failures, skipped checks, harness errors, exact source and configuration, and
artifact locations in the validation record. Move a numbered plan to `completed/` and check it off in the
index once its required checks pass and the evidence is recorded. [Function state and testability](README.md#function-state-and-testability) · [Plan completion rule](README.md#completing-a-plan)
