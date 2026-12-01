# Leaderless search coordination

## Issue and evidence

JSON version 2 selects preassigned routes by vehicle ID. Existing integration tests establish planner
selection with mock action backends. PX4 can continue a stored route after its application process
disappears, so airspace reservations remain in force through peer timeout.
[Coordination package](../../src/swarm_coordination/README.md) ·
[Fleet assignment selection](../../src/mission_planner/mission_planner/compiler.py#L237) ·
[Stored-route process loss](../testing/SINGLE-DRONE-READINESS.md#what-the-existing-evidence-establishes)

## Synthetic checkpoint

- The preloaded reservation document is pinned by an independently supplied SHA-256 digest. The validator
  checks one shared geographic anchor, exact fleet membership, and closed departure, survey, hold, return,
  and landing boxes. Any contact between two aircraft's boxes blocks simulated admission with the conflicting
  owners and phases in the diagnostic.
- Each synthetic receiver uses the Plan 10 accepted sequence and local expiry window. Retired boot
  IDs stay retired for the life of the receiver. Plan or task mismatch blocks simulated admission until compatible
  evidence arrives in the current verified session. Partition, completion, and grounding preserve all
  reservations. [Synthetic fixtures and test command](../../src/swarm_coordination/README.md#synthetic-fixed-sectors)
### Checkpoint evidence

The clean amd64 package build used ROS 2 Jazzy in project image
`sha256:cc5ca5037f4ad316e67d2c0c6ffac47b4959cdfdf48222d37a1e11a1bbf0003b` on 2026-11-30.
The container used a read-only source mount and disabled networking. The synthetic receiver ran without
ROS nodes or flight commands.

| Check | Result |
| --- | --- |
| `colcon build --packages-up-to swarm_coordination --symlink-install` | Three packages built |
| `colcon test --packages-select swarm_coordination` | Two suites passed, covering 14 deterministic cases |
| `colcon test-result --verbose` | Two suites, zero errors, failures, or skips |

Colcon records the build and test logs under `log/latest_build/` and `log/latest_test/`. CTest records
its XML under `build/swarm_coordination/Testing/`. Multi-PX4 flight, single-aircraft SITL regression,
native arm64 build, and hardware qualification remain unrun for this checkpoint.

## Isolated runtime checkpoint

The version 2 simulation plan pins explicit native routes with the phase reservations. An enabled
local coordinator reads operator-owned sortie markers and routes admission through the public native
mission action. Land takes priority locally. Completion requires an observed, same-epoch grounded
state at the explicit landing target after verified action success. Peer observations carry advisory
task progress. A peer can rejoin during the same commissioned boot with a newer matching report.
[Launch and ground-intent example](../../src/swarm_coordination/README.md#isolated-runtime)

The pinned amd64 workspace image built `swarm_interfaces`, `swarm_geometry`, and
`swarm_coordination` with the host network disabled. Five coordinator package suites passed 24 cases,
including local command repeat, Land priority, incompatible peer evidence, rejoin, and independent
touchdown on a synthetic ROS graph.

## Dual-PX4 fixed-sector qualification

The networkless amd64 run at `2f43b318471065b99849deae3208f3d923abdfa6` started on 2026-11-30 at
23:40:51 UTC. Both aircraft consumed one local takeoff marker and completed their four-waypoint
native routes by 23:44:43 UTC. The test sent no further ground requests. Each command trace addressed
its own system ID, 2 or 3, and independent PX4 status confirmed that each aircraft armed and disarmed.
The loopback PX4 heartbeat stayed active.

Gazebo recorded 3,102 paired pose samples. Both aircraft flew simultaneously and stayed in their
owned reserves. The sampled minimum separation was 45.29 meters. The final positions were within
two meters of their assigned landings. The fixed-sector application exited zero. The separate
peer-loss subcase in the same run stopped before the fault injection because the harness expected a
different ROS launch PID log format. Both earlier preflight runs at `77795d8` stopped before arming
because the coordinator expected a leading slash in the telemetry frame. The runtime and synthetic
fixture now use the frame emitted by the vehicle controller.

Artifacts are in `run-logs/fleet-sitl-test-20261130T234051Z-X0ZXTv/runs/20261130T234337Z/`.
The baseline results are `console/fixed-sectors.log`, `fixed-sectors-dds.json`, and
`fixed-sectors-gazebo-enu.json`.

The corrected peer-loss scenario passed at `dfd63c5a4a0a783c0177cec88aeb8b34e1613b80`. Both
aircraft were airborne when the test paused only the Alpha coordinator. Bravo expired Alpha's
report at 23:52:11.561 UTC and received a newer report from the same boot at 23:52:13.161 UTC.
Both PX4 controllers stayed armed during the pause and continued publishing separate DDS state.
The aircraft completed four waypoints each and disarmed in their own reserves by 23:52:47 UTC.
All 3,078 paired Gazebo samples stayed within those reserves. The sampled minimum separation was
46.33 meters. The runner exited zero and preserved two PX4 ULogs.

The peer-loss run is in `run-logs/fleet-sitl-test-20261130T234618Z-Mag8o0/runs/20261130T235142Z/`.
Its application log records expiry and rejoin. The harness records controller and trajectory
evidence in `fixed-sectors-peer-loss-dds.json` and `fixed-sectors-peer-loss-gazebo-enu.json`.

## Admission response loss

The public executor gives Land priority over an already admitted route. The coordinator queues
Land behind an unresolved native mission admission because the ordinary goal and Land use different
action endpoints. A 10-second receiver-local deadline changes the task observation to unknown and
logs the independent recovery requirement. The durable takeoff claim prevents replay. A separate
marker records the correlated admission response. An unresolved claim preserves the Land ordering
barrier after coordinator restart. On `dfd63c5`, the isolated coordinator package checks passed
all 26 deterministic and synthetic ROS cases in five suites. The tests cover the admission deadline,
late response, and retained ordering barrier. Live admission-response loss and recovery after
coordinator restart still require PX4 qualification.

Measured contingency recovery under Return or low battery, verified new-boot rebind in flight,
and Pi workload and hardware qualification remain open.

## Implementation

1. Implement the same bounded coordination role on each Pi. Use the fleet manifest and peer transport from
   10. Keep all flight requests within the local `mission_execution` admission boundary. The coordinator
   accepts no raw PX4 interface and forwards no remote flight goals into another aircraft's internal API.
   Ground-facing controls remain takeoff and land. Load the survey assignments on the aircraft before the
   run. Agree on how local ground takeoff authorization starts the validated stored mission and how a ground
   landing request preempts local work.
2. Use preassigned nonoverlapping search sectors for the first flight profile. Validate the complete fleet
   plan and assign explicit departure, survey, hold, return and landing volumes before the sortie. Use one
   common site anchor and the geographic and altitude contracts from 01 and 04. Include PX4 geofence and
   recovery settings plus measured tracking and position uncertainty, wind and stopping margins. Use a
   versioned site and mission plan identity so a Pi can reject a mismatched local plan. Each aircraft must
   remain within its authorized normal and recovery area even if peer data goes away. PX4 Position-mode
   collision prevention requires its own supported mode and sensor coverage. It supplies no separation
   guarantee for independent Mission-mode routes.
   [PX4 collision prevention](https://docs.px4.io/v1.17/en/computer_vision/collision_prevention) ·
   [Existing two-aircraft gates](../testing/SINGLE-DRONE-READINESS.md#conditions-for-two-drones-then-three)
3. Publish only bounded observations needed by other peers. Start with aircraft ID, boot/session ID, flight
   plan and task IDs, ordered state revision, local task status, position and health validity, and last
   verified route progress. Use meaningful transitions such as accepted locally, executing, completed,
   grounded, and unknown. Derive task completion from the route and physical postconditions in 05. Treat
   received state as a peer's observation. Use robot-local monotonic receive time for expiry. Exclude large
   sensor payloads from the coordination topics.
4. Specify local decisions for peer expiry, asymmetric reachability, plan mismatch, node restart and rejoin.
   A missed heartbeat means unknown. Keep the missing aircraft's sector and recovery volume reserved. A
   healthy aircraft can continue its own disjoint approved route where its local profile permits it.
   Exercise the configured local recovery if its own estimate, flight authority or containment is lost.
   Refresh peer observations on reconnection and discard older sessions and sequences. Never pull recovery
   decisions or Offboard ownership from peer liveness.
5. Defer dynamic reassignment until the fixed-sector profile passes in two-vehicle SITL and the applicable
   physical gates. Require explicit evidence the former owner has released the task and cleared its reserved
   area, or independent verified recovery evidence under a commissioned procedure. Automatic transfer
   requires that evidence through onboard peer paths or local observations. A clock timeout or disconnected
   Pi cannot approve entry. Require a documented, idempotent transfer with unique accepted ownership under
   duplicates, delayed messages, asymmetric reachability, partition, and reboot. Keep unconfirmed sectors
   reserved for the sortie.

## Acceptance tests

| Test | Required assertion |
| --- | --- |
| Two valid assignments from one preloaded plan, with a deliberate overlapping or mismatched variant | Valid local assignments resolve deterministically. Conflicts or mismatches prevent admission and produce a recorded reason |
| Two actual PX4 SITL aircraft with independent origins, ground request path disconnected after authorization | Both complete their assigned work or their qualified recovery through direct peer operation. No role depends on a designated peer or ground relay |
| Split or asymmetric network, lost peer heartbeat during native flight, peer reboot, delayed prior-session samples | Unknown peer reservation remains in force. No automatic flight into the missing peer's area. Reconnect requires current session and plan evidence |
| One aircraft enters Return or low-battery Land while the other continues or also recovers | Check both flight paths and stopping and landing areas against independent SITL truth and declared margins. Board and application output follow their assigned roles |
| Repeated/late ground requests and unauthorized peer commands | A local aircraft executes each admitted intent once. Ground Land retains priority. Ordinary peer observations cannot create flight requests |
| Intended workload on each 4 GB Pi | Peer discovery, updates and logging stay within the measured radio and resource budgets from 09 and 10. Record effects on flight-command response and telemetry freshness |

## Repository changes

- Implement the coordinator package and its tests under `src/swarm_coordination/`. Update the relevant
  interface definitions under `src/swarm_interfaces/`, along with the executor admission integration and
  bringup profile. Keep the planning-only JSON service and retain the current single-aircraft flow.
- Add a simulated two-sector fleet plan under `src/mission_planner/examples/`, a conflicting plan fixture,
  and partition, rejoin and simultaneous-recovery scenarios in the multi-PX4 harness from 10. Use isolated
  synthetic peers for deterministic state transitions and headless real-PX4 SITL for flight behavior.
- Update [coordination README](../../src/swarm_coordination/README.md),
  [interface README](../../src/swarm_interfaces/README.md), [architecture](../architecture/README.md),
  [JSON plan guide](../architecture/JSON-FLIGHT-PLANS.md), the root scope, and the
  [readiness gates](../testing/SINGLE-DRONE-READINESS.md#conditions-for-two-drones-then-three). Document who
  can take off, which state confirms clearance, and what happens during partition without implying dynamic
  reassignment is implemented.
- Build the coordinator through standard ament/colcon metadata and use the existing Docker and Pi profiles.
  Add Compose or image changes only if dependencies or the two-instance topology require them. Verify clean
  Docker builds, native arm64 launch, and the existing documented single-aircraft simulation.
