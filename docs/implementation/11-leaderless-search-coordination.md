# Leaderless search coordination

## Issue and evidence

`swarm_coordination` is an empty scaffold. JSON version 2 can select preassigned routes by vehicle ID.
Existing integration tests establish planner selection with mock action backends. They supply no evidence
about separation, peer loss, or reassignment. The recorded process-loss test shows why a missing peer cannot
release airspace by timeout. PX4 can continue a stored route even after the associated application process
disappears. [Coordination scaffold](../../src/swarm_coordination/README.md) ·
[Fleet assignment selection](../../src/mission_planner/mission_planner/compiler.py#L237) ·
[Stored-route process loss](../testing/SINGLE-DRONE-READINESS.md#what-the-existing-evidence-establishes)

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
