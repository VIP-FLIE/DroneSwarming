# swarm_coordination

The package validates fixed reservations for synthetic SAR scenarios and tracks peer observations.

`PeerStatusTransport` publishes and receives bounded `swarm_interfaces/msg/PeerStatus` messages.
The fleet observation launch starts one `peer_status_node` per aircraft. Each node derives position
and PX4 failsafe status from its local `vehicle_state` at 4 Hz. It reports task state as unknown.

## Receiver contract

- Derive `<namespace>/peer_status` and the expected `aircraft_id` from the local fleet manifest.
  `aircraft_id` is the configured application `vehicle_id`.
- Bind an opaque `boot_id` using locally verified session evidence. In the bound session, accept
  samples on the exact topic with the expected aircraft and boot IDs and a strictly increasing
  unsigned 64-bit `sequence`. The first sample may have sequence zero.
- Record the receiver's monotonic arrival time in nanoseconds for each accepted sample. Duplicate,
  reordered, or mismatched samples leave the recorded arrival and sequence unchanged.
- Treat the peer's observation as unknown at startup and when its accepted sample reaches the
  timeout. An increasing sample can refresh the same boot after expiry. A different boot needs
  a new receiver-local identity binding. Rebind to the verified new boot with a new window, and
  keep prior boots retired. Keep the peer's assigned sector and recovery volume reserved during
  expiry and session changes.

## Synthetic fixed sectors

The [two-sector reservation example](../mission_planner/examples/synthetic/two-sector-reservations.json)
uses the aircraft IDs in the [synthetic fleet manifest](../drone_bringup/config/simulated_fleet.json).
It is input to `SyntheticSectorReceiver`. The fixture exercises the reservation contract with the
flight command gate disabled.

- Preload the same UTF-8 JSON file on each receiver and supply the independently approved SHA-256 digest
  of its exact bytes. Version 1 combines a `site_id`, `plan_id`, one WGS84 and AMSL `site_origin`, and
  1 to 64 assignments. The configured fleet identity set must match the assignment owners exactly.
- Each assignment has a unique `aircraft_id` and `task_id` and five `volumes`: departure, survey, hold,
  return, and landing. Each volume is a closed, axis-aligned box specified by `minimum_enu_m` and
  `maximum_enu_m` corners in east, north, up order relative to the shared origin.
- The input bounds include all declared margins. The validator rejects missing or non-finite bounds,
  zero extents, and contact or overlap between any two aircraft's phase volumes. The
  [conflicting fixture](test/fixtures/conflicting-reservations.json) crosses a survey and return volume.
  Route containment, tracking, stopping, geofences, and measured recovery margins require flight evidence.
- Each receiver binds its configured peer namespace and aircraft ID to a boot ID using separately
  supplied, receiver-local session evidence. Repeating the current binding preserves its sequence and
  expiry. Rebinding retires the previous boot for the lifetime of the receiver and makes observations unknown
  until a compatible sample arrives.
- An accepted report with a mismatched plan digest or task ID blocks the simulated local assignment
  with a diagnostic until a compatible report arrives in the current verified session. Expiry and a
  new binding preserve the diagnostic.
- A missing or expired observation leaves all reservations with their preassigned owners. Each receiver
  can still resolve its own validated, disjoint assignment unless it has unresolved mismatch evidence.
  Reported completion and grounding also preserve every reservation for the sortie.

Run the deterministic suites from the repository root:

```bash
PYTHONPATH=src/swarm_coordination:src/swarm_geometry python3 -m unittest discover -s src/swarm_coordination/test -v
```

## Isolated runtime

The [version 2 example](../mission_planner/examples/synthetic/two-sector-native.json) uses the
`vip_windy` site anchor and two native routes with separate recovery reserves. Version 2 adds a
`route` to each version 1 assignment. The departure exit is in the departure and survey boxes.
The final survey waypoint is in the survey and return boxes. The landing approach is in the return
and landing boxes above the explicit landing destination. The hold box contains the airborne route.
The landing box encloses the other reserves for in-place local Land. Each modelled handoff has one
meter of clearance inside the declared boxes.

- The coordinator sends a single public `execute_waypoint_mission` request with WGS84 waypoints,
  the declared climb, and an explicit WGS84 landing destination. Departure requires fresh identity-verified local
  landed/disarmed telemetry and a climb inside the declared departure and hold reserves. The
  coordinator also requires a current, compatible, boot-bound observation from every configured peer.
- The local operator creates a regular `takeoff` marker in the aircraft's private sortie directory.
  A rejected attempt needs a new marker. An accepted attempt writes `takeoff.dispatched` before
  submitting the action. The directory lock allows one coordinator to act on the markers.
- A local `land` marker takes precedence over departure and invokes the public
  `mission_execution/land` endpoint once. The coordinator orders Land after an already submitted
  mission goal response, so a delayed mission admission cannot follow the recovery. The mission
  executor owns preemption and child draining after public admission. The coordinator records the
  correlated goal response in `takeoff.admission-observed`. If the reply remains absent for 10
  seconds, the peer task becomes unknown and the coordinator logs the need for independent
  recovery. The one-shot takeoff claim and delayed Land remain in force until a correlated
  response is observed. A restart with an unresolved claim preserves that ordering barrier.
- Completion requires a successful native action with the expected waypoint count. A subsequent
  fresh, same-connection-epoch state must confirm disarmed touchdown at the planned landing
  point. Unknown or incompatible reports block new departure. Active local work remains subject to
  its local executor and PX4 recovery policy. Reservations survive all peer status changes.
- The isolated launch pins each boot for that launch. The same boot can rejoin with a newer
  observation after a partition. A changed boot requires a new locally commissioned binding.
  The simulation launch establishes bindings for trusted localhost participants. Deployment needs
  verified transport identities and permissions.

Work from a built workspace in the isolated simulator. The fleet launch defaults to flight disabled.

```bash
ros2 launch drone_bringup fleet_search_simulation.launch.py \
  sector_plan:=/workspace/src/mission_planner/examples/synthetic/two-sector-native.json \
  sector_plan_sha256:=ddc77d78ba1f7d318e84efc43b11a3593726dcd7414eb7cd95488a0fe675e3ee
```

For an explicitly enabled isolated SITL run, use one new private directory per manifest vehicle ID:

```bash
ground_intent_root="$(mktemp -d)"
install -d -m 700 "$ground_intent_root/uav_alpha" "$ground_intent_root/uav_bravo"

ros2 launch drone_bringup fleet_search_simulation.launch.py \
  sector_plan:=/workspace/src/mission_planner/examples/synthetic/two-sector-native.json \
  sector_plan_sha256:=ddc77d78ba1f7d318e84efc43b11a3593726dcd7414eb7cd95488a0fe675e3ee \
  ground_intent_root:="$ground_intent_root" enable_simulated_commands:=true
```

Start both simulated PX4 instances and their agents using the same identity manifest. The example
expects launch pads at east −25 and +25 meters, north zero, in its shared site frame. Create
`uav_alpha/takeoff` or `uav_bravo/takeoff` locally to authorize that aircraft's route. Create
the corresponding `land` file for local recovery. Retain the dispatch files throughout the sortie,
including across process restarts.

## Dual-PX4 test

Run the fixed-sector scenario in the networkless fleet harness:

```bash
./scripts/test-workspace fleet-sitl --case fixed-sectors
```

The scenario writes both takeoff markers once, then observes the two coordinators and PX4
controllers passively. It checks matching plan digests and waypoint progress on each peer topic,
each controller's own command and arming evidence, and disarm after landing. The harness records
independent Gazebo poses for both aircraft and checks simultaneous flight, containment in each
owner's reserve, and position at the planned landing. Find the pose trace in
`run-logs/fleet-sitl-test-*/runs/*/fixed-sectors-gazebo-enu.json`. The same run records per-aircraft
commands and task status in `fixed-sectors-dds.json`.

Run `./scripts/test-workspace fleet-sitl --case fixed-sectors-peer-loss` to pause only the Alpha
coordinator while both PX4 controllers are airborne. The harness checks that Bravo expires Alpha's
observation locally while both controllers keep publishing independent DDS status. It resumes Alpha
and checks same-boot rejoin with a newer report. Both aircraft must still land within their owned
reserves. Pass `--case fixed-sectors-suite` to run both scenarios with a fresh pair of simulated
controllers for each case. The PX4 test heartbeat stays on loopback. After marker consumption the
test sends no ground requests.

## Coordination transport requirements

The transport payload for [search coordination](../../docs/implementation/11-leaderless-search-coordination.md)
carries the flight plan ID, task ID, local task status, geographic position and its validity, health and
its validity, and the last verified route progress. Position uses WGS84 latitude and longitude in degrees
and AMSL altitude in meters. Peer reports are observations. Flight requests enter through local `mission_execution`.

Periodic observations use a best-effort stream with depth one and volatile durability. Deadline and liveliness
events can prompt an expiry check. The receiver clock and accepted sequence determine freshness.
Flight admission requires independent local telemetry and identity checks.
Commissioned participant identity and topic permissions are prerequisites for trusting a transport source.
The simulated fleet generates fresh boot IDs and supplies every peer binding when it starts.
Run its ROS regression tests in a dedicated local domain with no hardware or external network.
Independent aircraft boot verification and permissions remain
[qualification requirements](../../docs/implementation/10-fleet-identity-and-peer-transport.md).
