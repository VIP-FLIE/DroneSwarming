# Implementation and qualification report

The reference branch is `mavlinkARM-Mac-Sim` at `ca0ecd9`. The integration branch is
`codex/implementation-integration`. Test results below identify the source revision used for each
run. The local flight runs used the pinned Linux amd64 image, PX4 v1.17.0, ROS 2 Jazzy and MAVSDK
4.2.0. The simulation containers had no network interface beyond loopback. The campaign used the
operator's explicit authorization for task-local branches and local integration.
[Version pins](../../.env) · [Implementation plans](../implementation/README.md)

## Behavior changes

| Area | Integrated behavior |
| --- | --- |
| Telemetry | Position, heading, status, landing, battery and geographic streams have separate freshness and validity. PX4 epochs and estimator revisions revoke old local observations. Fixed WGS84 and AMSL targets retain their original coordinates after a local reset. |
| Flight authority | Startup profiles gate flight operations at the executor and vehicle. Offboard output requires an authenticated local executor lease for the matching goal. Expiry, takeover, controller state loss and release stop the stream. The native profile supports stored missions and optional standalone Takeoff at the commissioned PX4 height. |
| PX4 command outcomes | The default topic backend serializes uncertain command exchanges. An opt-in asynchronous VehicleCommand service correlates the response to its own request. Both require independent same-epoch PX4 state confirmation and preserve accepted, denied, unavailable and unconfirmed outcomes. |
| Native missions | The runtime verifies the uploaded plan ID and item readback before native start. Counts come from ordered progress for that plan. Completion requires selection of the final physical position item and the expected terminal state. Version 2 routes can specify a separate WGS84 and AMSL landing destination. |
| Preflight | Planner and executor check the complete route before native dispatch. Local and geographic operations share a physical envelope. Standalone takeoff and orbit reject out-of-range requests before reserving a child. The PX4 adapter rejects invalid floats and timestamps before publishing control. One normal steady-clock deadline caps preparation, children and handoffs. |
| Recovery | The executor correlates each child with its public action and maintains reservations through uncertain outcomes. Both C++ nodes drain typed accepted goals before ROS shutdown. Public landing checks touchdown, disarm and Offboard exit against independent telemetry. |
| Trajectory | The optional timed action requires ordered, fresh evidence for each intermediate visit. Sustained tracking error aborts with a bounded hold if current authority permits it. Final success measures settled position, velocity and requested yaw. |
| Fixed-sector coordination | The commissioned manifest validates per-aircraft configuration. Namespaced nodes exchange bounded peer observations. A private local intent authorizes one prevalidated local native sortie, and local Land has priority. Fixed sector and recovery volumes remain reserved through peer loss and rejoin. |

Less invasive changes include namespaced flight-test artifacts and locks, explicit test and no-test
build metadata, validated command-line selection of headless flight cases, durable manifests and
test XML, scheduled CI definitions, and refreshed planning and deployment examples. The plan index
records the completion rule and the function-state objective. Decision functions consume explicit
inputs and return values or proposed transitions. Node callbacks, workers, and adapters apply the
effects.
[Test tiers](README.md#isolated-verification-tiers) ·
[Function state and testability](../implementation/README.md#function-state-and-testability)

The updated VehicleState, mission actions, planning service, and PeerStatus interface require a
matching rebuilt ROS overlay on participants in the same graph.

## Verified runs

| Revision | Check | Result |
| --- | --- | --- |
| `164bfca` | Exact Linux amd64 workspace build and package tests | Eight packages built. All 235 tests passed with zero failures, errors or skips. |
| `fd553f4` | Further integrated Linux workspace checks | Eight packages built. All 250 tests passed with zero failures, errors or skips, including the coordinator launch and runtime suites. |
| `c82dfb6` | FT-00 supervised Offboard SITL | Takeoff vertical error 0.015 m and hover drift 0.275 m, against 0.5 m thresholds. Landing telemetry confirmed touchdown, disarm and Offboard exit. |
| `94725d4` | Independent Offboard lease probe | Actual PX4 takeoff followed by a three-second retained hold with 62 additional position setpoints. Public Land and raw navigation and landing telemetry confirmed touchdown and disarm. |
| `86fdc2e` | Standard native FT-01 SITL | Four waypoint visits and landing passed. The case retained independent ROS telemetry and the PX4 ULog. |
| `1494e87` | Native FT-01 using confirmed command transitions | All four waypoint visits passed, with worst error 0.494 m against 0.5 m. No Offboard setpoint was produced across 588 telemetry rows. |
| `168b6e9` | Explicit native landing in SITL | An ROI, distinct landing point and verified mission progress completed. Measured horizontal touchdown error was 1.083 m. The same revision passed 174 scoped package checks, ten seeing cases and one targeted blind regression. |
| `ad93849` | Commissioned native standalone takeoff and land in SITL | The public and internal endpoints rejected an unsupported 3.0 m climb without wire effects. MAVSDK confirmed the PX4 setting of 2.5 m. Independent PX4 telemetry recorded 2.281 m of climb, native Hold and landing with disarm. The observer saw zero Offboard heartbeats or position setpoints. |
| `10b2db8` | Fixed-sector and ordered peer-observation tests | Fourteen deterministic tests passed for plan validation, session ordering, and reservation retention. |
| `87db385` | Exact merged FT-01 and full synthetic campaigns | FT-01 passed four waypoints and disarmed. The blind campaign passed 33 of 35 and the seeing campaign passed 81 of 84. All five failures came from original unpaced bursts. |
| `168b6e9` | Isolated loss of native mission MAVLink during flight | The action aborted after 3.070 seconds. The independent DDS link confirmed same-epoch native Hold, then completed public Land and disarm. Offboard setpoint count stayed at zero. |
| `2d0a7fc` | FT-04 and optional maneuver regressions | Fifty scoped package test entries and seven seeing scenarios passed. FT-04 passed at the 1 m/s reference schedule. It measured maximum endpoint error 0.731 m, cross-track error 0.731 m, speed 1.105 m/s, sampled acceleration 0.725 m/s² and elapsed time 54.4 seconds, then landed and disarmed. |
| `c9cd3a2` | Retained frame and actual FT-03 Orbit | Five synthetic frame and authority cases passed. FT-03 passed cancellation and the separately completed circuit with 6.350 rad measured progress, 0.349 m radial error at the 95th percentile and 0.239 m drift after the canceled orbit. Land and disarm passed. |
| `9978f39` | Whole-operation timing | Ten scoped package test entries and five focused synthetic cases passed. Typed and JSON routes exceeding the composed budget were rejected before the first child. Native FT-01 landed and disarmed. |
| `87db385` | Six actual PX4 recovery cases | An interrupted app and an interrupted DDS agent each left the native mission active until the independent control path commanded Hold and then landed. PX4 independently handled combined app and ground-link loss, critical battery, fence breach and simulated manual-control loss. ULogs recorded the fault causes and Land modes. |
| `f964e81` | Isolated coordinator runtime | Twenty-four coordinator cases and the fleet launch configuration passed, covering local one-shot intent, priority Land, same-session peer rejoin, mismatch retention and independent touchdown. |
| `f4df099` | Dual strict identity and routing | The two crossed-link cases rejected all eight Land goals with zero PX4 commands and zero arming. Each aircraft's individual route left the inactive controller unchanged. Both simultaneous routes completed and disarmed during the fresh dual flight. |
| `c3dd19c` | Isolated ROS permissions | Permitted operator and peer mock endpoints delivered. Fast DDS denied the peer raw-command endpoint. An enforcing observer received no status from the unconfigured XRCE agent while its unsecured counterpart still received telemetry. |
| `69e3927` | Controller worker shutdown and supervised FT-00 | Both scoped packages and seven action or process-stop cases passed. SIGTERM during a live goal returned an abort with no new PX4 output. FT-00 landed and disarmed, and both C++ nodes exited cleanly on SIGINT. |
| `e6bb681` | PX4 VehicleCommand service with strict controller identity | All 253 package tests and five focused synthetic cases passed. The opt-in service discovered the pinned PX4 replier, confirmed arming and Auto Mission, and completed four native waypoints, touchdown, and disarm. All 623 recorded samples had zero Offboard publications. |
| `422ddc9` | Shared flight envelope | All 254 package tests passed. The controller applies the launch's native route bounds at admission and before encoding or upload, and unit tests exercise a stricter altitude, waypoint radius, and separate landing. |
| `58dee8d` | Full integration build, packages, and fault tiers | Eight packages built. The corrected package invocation passed all 255 tests. Blind passed 32 of 35 and seeing passed 87 of 90. The six failures are described below. |
| `58dee8d` | Single-aircraft flight sweep | FT-00 and FT-01 and FT-03 through FT-07 passed. FT-02 triggered the measured tracking guard and recovery landing at the earlier 3 m/s reference schedule. |
| `58dee8d` | Dual routing with the opt-in PX4 service | Both configured services were visible. Crossed DDS and MAVLink attempts rejected eight landing goals in total. Both simultaneous routes landed and disarmed. PX4 logs showed only application Arm and Mode commands addressed to the correct controller for each matched route. |
| `2f43b31`, `dfd63c5` | Fixed-sector coordination with and without peer interruption | Both local coordinators completed four waypoints and independently landed and disarmed in their assigned reserves. Minimum sampled Gazebo separation was 45.29 m in the baseline and 46.33 m with a peer outage. The receiving aircraft expired the paused peer and accepted a newer sequence on its existing boot after it returned. |
| `dfd63c5` | Coordinator admission and restart | Five suites passed all 26 tests. A missing admission response becomes unknown after 10 seconds. The durable claim prevents duplicate flight and preserves the Land ordering barrier until admission is correlated. |
| `67c207d`, `7e438b8`, `76c7d6a` | Native replacement, startup denial, and independent Hold | Actual PX4 accepted the replacement with a different plan ID, the old ROS action aborted with zero credited waypoints, and the equal-content upload and enabled idle restart preserved the stored plan. PX4 rejected the invalid mission and the competing upload and denied arming for the valid route under the denial profile. The final integrated Hold-settling check passed native replacement and DDS-loss recovery. |
| `ad47b11` | Vehicle worker failures | Eight deterministic cases exercised the same lifecycle boundary as production on unexpected return, exception, and terminal publication failure. All passed 40 repetitions. The affected package passed all 80 tests. |
| `a8ec2fe` | Revised FT-02 timed stop and return | All six scorer tests and actual FT-02 passed. The revised 0.8 m/s reference preserved the 12 m route and its limits. Measured endpoint errors were 0.045 m outbound and 0.090 m on return, and the aircraft landed and disarmed. |
| `58dee8d` with observer `a8f0ea1` | FT-04 timing from native Gazebo statistics | FT-04 passed. A 54.220 s simulation interval took 54.258 s of Gazebo real time, for a measured real-time factor of 0.999292. |
| `cc6201b` against exact `58dee8d` application | Planner handoff replay | The original fixture passed 11 of 12, and a traced original passed 9 of 10. Staging the independent planner canary before starting the executor preserved the original assertions and passed all 16 repetitions. |
| `af43003` | Integrated package, fault, and flight qualification | All eight packages built and all 264 package tests passed. Blind passed 33 of 35 and seeing passed 87 of 90. FT-00, native FT-01 on both transports, revised FT-02, and both fixed-sector scenarios passed. Minimum sampled fleet separation was 45.59 m for the baseline and 47.12 m with peer loss. |
| `f96dc79` | Native transaction timing | All 82 controller tests passed. Deterministic tests verified that interruption after confirmed arming prevents a Mission start request and a late transfer callback cannot complete another operation. The exact controller build passed native FT-01 with both topic and service transports. |
| `d62d68c` with application `87db385` | Position-estimate loss | The simulator removed GNSS fix during native Mission. The PX4 ULog recorded invalid global and local position at 5.056 s, then failsafe Descend at 5.068 s. The aircraft landed and disarmed within the test's bounded area. |
| `c065f1e` | Final application build and package tests | All eight packages built and all 266 tests passed with zero failures, errors or skips on the clean merged revision. |

Qualification artifacts are under the primary clone's ignored `run-logs/qualification/` directory.
The folder names identify the case and revision. Historical and ignored evidence is separate from
tracked source and test fixtures.

## Fault campaign findings

| Finding | Evidence and status |
| --- | --- |
| Unpaced request bursts lose responses | At `af43003`, the blind executor and planner cases exceeded their 5 s and 10 s bounds. The seeing campaign's vehicle, executor and planner received 14/48, 12/48 and 18/128 replies within 5 seconds. Earlier instrumentation observed server responses for every request it took at the tested rate. The paced qualification cases passed. The original burst cases remain in the campaign. [Overload measurements](OVERLOAD-VALIDATION.md) |
| Oversized standalone flight goals reached the fake controller | The blind suite identified a 121 m takeoff and oversized orbit settings at the public boundary. Admission now rejects them before dispatch. The focused blind regression passed for `6570e04`. [Limits and checks](../implementation/04-preflight-and-limits.md#standalone-public-admission) |
| An empty native route attempted MAVSDK discovery | A legacy route with zero waypoint targets, implicit landing and no fixed landing coordinate reached the mission backend. The native action now rejects it before discovery. The targeted blind regression passed for `168b6e9`. |
| Fast DDS startup response timeout | The initial `58dee8d` blind full run lost the first direct planning reply. An exact replay also lost the executor's planning reply. The traced server took the executor's request, then the response send timed out at about 100 ms. The staged fixture passed 16 repetitions. The underlying middleware race remains open. [Trace and replay](OVERLOAD-VALIDATION.md#planner-service-startup-replay) |
| Timed lane reference outran measured position | At `16d83cc`, FT-04 exceeded 2 m tracking error for half a second at a 2 m/s reference speed. Recovery hold and landing completed. At `2d0a7fc`, the 1 m/s schedule passed with identical route geometry and spatial tolerances. |
| FT-02 reference outran measured position | The earlier 3 m/s out-and-back at `58dee8d` exceeded the sustained 2 m tracking guard. The controller confirmed a recovery hold and the test landed. The revised schedule preserves the 12 m route, position and yaw tolerances and external corridor. |
| Scoped Hold fixture anchored on a transient slow sample | The first combined replacement test reached armed PX4 Hold and correctly aborted the replaced ROS route. An isolated sub-0.5 m/s sample was followed by further braking and drift just above the 2 m limit. The corrected fixture requires 0.5 seconds of advancing settled samples and preserves the 2 m drift limit. Native replacement and DDS-loss recovery then passed. |
| Fixed-sector nodes rejected valid real telemetry before arming | The initial ROS fixture used a leading slash in the estimator frame ID while vehicle control publishes the namespaced frame without one. Matching the actual controller frame and identity fixed readiness. Both standalone baseline and peer-loss flights passed. |
| Isolated runner setup errors | The first combined package command supplied the wrong Ruff boolean syntax, and its identical-source rerun passed. The native fault runner now writes the generated dialect into its writable run directory. Editing the first combined launcher in place interrupted post-flight aggregation after all eight individual flight statuses had been recorded. The final launcher uses a fixed copy. |

## Qualification gates

The plan index remains open for the release gates below. Each completed plan moves only after its
required evidence is recorded.
[Pi and recovery plan](../implementation/09-pi-deployment-and-recovery.md) ·
[Readiness gates](SINGLE-DRONE-READINESS.md#qualification-sequence-and-acceptance-evidence)

| Gate | Evidence still required |
| --- | --- |
| Native build and timing | Clean native Pi 4 and Apple Silicon runs, Pi executable and link identity, and measured resource, latency and shutdown bounds |
| Aircraft commissioning | Supervised props-off estimator and link checks, physical recovery and independent pilot access, measured site geometry, landing dispersion, energy and endurance |
| Optional trajectory backend comparison | An isolated comparison against matching PX4 ROS 2 Interface Library `release/1.17` and runtime cost on arm64. The matching dependency was absent from the pinned image and local overlays. |
| Deployed fleet | Commissioned agent permissions and boot binding, asymmetric network and new-boot rejoin, physical clearance, recovery containment, and measured aircraft/radio workload |
| Remaining fault coverage | Fault windows and simulator limitations are listed in each plan. The original unpaced DDS stress cases continue to report missed responses. |
