# Flight safety and decentralized swarm implementation plans

The plans use source at `149d788` on `mavlinkARM-Mac-Sim`, the Raspberry Pi 4 with 4 GB RAM, Ubuntu 24.04
arm64, ROS 2 Jazzy, PX4 and `px4_msgs` v1.17.0, Micro XRCE-DDS Agent v2.4.3, and MAVSDK 4.2.0. Each aircraft
has its own Pi and flight controller. Peers coordinate directly. Ground control can request takeoff and
landing, and carries no swarm coordination traffic.
[Version pins](../../.env) · [Current architecture](../architecture/README.md)

Use the [remaining-work checklist](REMAINING-WORK.md) for open implementation decisions, regression
tests, and deployment qualification. The numbered plans retain their original scope and acceptance
criteria. Completed runs are recorded in the [implementation validation report](../testing/IMPLEMENTATION-VALIDATION.md).

## Work packages

- [ ] [01. Telemetry, clocks, and frames](01-telemetry-clocks-and-frames.md)
  - Per-stream health, source freshness, estimator resets, fused geographic position.
  - Agree on state fields and their meanings with 02, 05, and 06.
- [ ] [02. Flight authority and capability profiles](02-flight-authority-and-capabilities.md)
  - Offboard ownership, publication gate, mode takeover, opt-in flight actions.
  - Integrate with the 01 state contract, 03 command interface, and 06 supervisor contract.
- [ ] [03. PX4 command transactions](03-px4-command-transactions.md)
  - Adopt the PX4 VehicleCommand service, reconcile timeouts, and remove the shared ACK cache.
  - The service probe can start independently. Transition confirmation uses 01 observation epochs.
- [ ] [04. Preflight, numeric encoding, and deadlines](04-preflight-and-limits.md)
  - Shared operational limits, complete mission validation, checked wire and clock conversion.
  - Agree on profile settings with 02 and the route contract with 05.
- [ ] [05. Native PX4 mission lifecycle](05-native-mission-lifecycle.md)
  - MAVSDK upload, stored route identity, verified progress, landing destination, restart.
  - Integrate the native runtime after 01, 03, and 04. Agree on action outcomes with 06.
- [ ] [06. ROS action recovery and process lifetime](06-action-recovery-and-shutdown.md)
  - Child cancellation and reconciliation, landing priority, worker lifetime, clean shutdown.
  - Integrate with the 01 state contract, 02 control ownership, and 03 command outcomes. Qualify independent
    recovery in 09.
- [ ] [07. Optional trajectory and orbit operations](07-trajectory-and-orbit.md)
  - Measured route coverage, settled cancellation, native orbit and plausible revolutions.
  - Integrate with 01–06 as applicable. Profiles that reject these operations can proceed independently.
- [ ] [08. Reproducible tests and overload](08-test-infrastructure-and-overload.md)
  - Test tiers, container entry points, CI, evidence provenance, callback and queue budgets.
  - Start independently. Adopt the regressions from each work package as they land.
- [ ] [09. Pi deployment and PX4 recovery](09-pi-deployment-and-recovery.md)
  - Arm64 build, hardware workload, recovery parameters, native mission qualification.
  - Build work can start independently. Qualification uses 01–06 and 08.
- [ ] [10. Fleet identity and peer transport](10-fleet-identity-and-peer-transport.md)
  - Per-aircraft config, DDS discovery and permissions, namespaced SITL, peer health.
  - Mock integration can start with the 01 schema. Multi-vehicle SITL uses 03, 05, 08, and the identity checks from 09.
- [ ] [11. Leaderless search coordination](11-leaderless-search-coordination.md)
  - Fixed sector ownership, direct peer reports, partition behavior, recovery volume separation.
  - Integrate after 05, 06, and 10. Simultaneous physical flight requires 09.

Agree on shared interfaces before implementing their consumers. Update the publisher, consumers, fake peers,
examples, and package docs for a ROS interface change in the same integration change. Zero-initialized
fields in older fixtures must retain safe meanings, such as unknown validity. Rebuild the interface overlays
on every participant.

## Completing a plan

- Implement the plan and its regressions. Run the required acceptance checks and record the verified revision,
  verdicts, and artifact locations.
- Leave the plan in `docs/implementation/` and its checkbox unchecked while required checks fail, remain unrun, or lack evidence.
- When the plan passes its required checks, move its Markdown file to `docs/implementation/completed/`. In the
  same commit, fix relative links in the moved file and its inbound references, check off the entry above, and
  change the entry's link to `completed/<filename>.md`.

## Shared interfaces

| Interface or file | Primary plan | Consumer contract |
| --- | --- | --- |
| Adapter telemetry snapshot and `VehicleState.msg` | 01 | 02, 05, 06 and 07 read phase-specific health, connection epoch and frame revision |
| Adapter command client and transition outcome | 03 | 02 and 05 consume typed outcomes and independently verify physical state. 06 reconciles uncertainty |
| Runtime capabilities and the local supervision session | 02 owns publication and capability gates. 06 owns the executor's renewal and drain logic | 04 preflights the applicable operations. 11 submits local intent through 06 |
| Limits and validated mission input | 04 | 05 owns stored mission identity and progress. 07 consumes the same local bounds |
| Per-aircraft manifest and peer message transport | 10 | 09 verifies hardware bindings. 11 defines task status and ownership semantics |

## Function state and testability

- Keep state ownership and side effects in the component that orchestrates the operation. Node callbacks,
  workers, and adapters acquire observations, coordinate their effects, and apply state changes under the
  appropriate ownership and synchronization rules.
- Reduce the amount and scope of mutable state as calls descend from the orchestration layer. Pass lower-level
  decisions explicit inputs such as telemetry snapshots, limits, deadlines, and events. Return computed values
  or proposed transitions. Keep deterministic validation, geometry, timing, and transition rules free of I/O
  and shared state where their contracts permit it.
- Unit-test decisions with explicit inputs, including invalid observations, boundary values, and expired
  deadlines. Use integration tests to verify the caller applies the returned decision to the correct operation
  and handles observable side effects. Extract functions around independently testable rules or invariants.

## Boundaries and acceptance

- Keep the planner side-effect-free, the executor responsible for application intent, and PX4 responsible
  for stabilization, arming checks, and failsafes. Keep PX4 and MAVLink implementation details inside
  `vehicle_control`. Retain ROS actions for operations that outlive a request. Keep destinations in WGS84
  with explicitly named AMSL altitude.
- Keep `enable_flight_commands` false by default. Make the deployment capability set explicit and test
  rejection at both the public and internal action endpoints. The initial flight profile uses stored
  waypoint missions and qualified native takeoff and landing controls. Offboard-dependent actions require
  separate evidence.
- Implementers must follow [CONTRIBUTING.md](../../CONTRIBUTING.md). Use package and integration tests for
  deterministic behavior, headless PX4 SITL for flight-controller effects, and supervised props-off
  integration for the actual hardware and links. Record omitted checks. Apply the existing
  [G0–G3 readiness gates](../testing/SINGLE-DRONE-READINESS.md#qualification-sequence-and-acceptance-evidence)
  for flight authorization.
- Each implementation change updates the package docs, architecture or setup guides, test fixtures, and
  runnable examples named in its plan. Declare new runtime and test dependencies in the package manifests
  and build files. Verify Linux amd64 and native Pi arm64 for shared build changes and the macOS ARM64
  simulation target when its build path is affected. Preserve the pinned stack unless a compatibility change
  has its own evidence.
- Record the revision, installed binaries and image or package versions, effective parameters and capability
  profile, test verdicts, and artifact location. Cite the existing test result separately from the
  regression on the new revision.

## Evidence coverage

The [torture-test issue index](../testing/torture-findings/README.md) provides numbered source reviews. The
[blind findings](../../tests/blind_torture/FINDINGS.md),
[readiness review](../testing/SINGLE-DRONE-READINESS.md), and
[coordinate flight records](../testing/COORDINATE-MIGRATION.md) provide tracked evidence. The readiness
review cites historical raw runs under ignored `run-logs/`. Their absence on a fresh clone is recorded as
missing evidence.

| Work package | Torture-test write-ups | Readiness items |
| --- | --- | --- |
| 01 | 04, 08 | R4, R7 |
| 02 | 01, 02, 04, 05, 06, 10, 11 | R1, R3, R4, R6 |
| 03 | 12 | R8, R12 |
| 04 | 09, 15, 16, 18 | R2, R5, R18, R20 |
| 05 | 09, 14 | R5, R9, R12, R19 |
| 06 | 01, 02, 06, 07, 19, 20 | R3, R6, R14 |
| 07 | 03, 04, 06, 10, 17 | R4, R6, R11, R13 |
| 08 | 13, 19, 20, 21 | R10, R14, R15, R17 |
| 09 | 02, 07, 11, 21 | R8, R16–R18, R20 |
| 10 and 11 | Fleet scope beyond the single-aircraft probes | G3, identity isolation, peer loss, and separation |

## Integration order

1. Preserve the regression baseline in 08. Define telemetry validity, phase ownership, command outcomes, and
   effective flight limits in 01–04 and 06.
2. Close the shared publication defect and qualify the native route path through 05 and 06. A waypoint-only
   profile still requires zero unowned Offboard output.
3. Complete desktop SITL and Pi qualification in 09. Exercise two controllers under crossed identities and
   peer loss in 10 while hardware qualification is in progress.
4. Introduce preassigned sector execution and peer-visible task progress in 11. Qualify each optional
   maneuver in 07 before adding it to any deployed profile.
