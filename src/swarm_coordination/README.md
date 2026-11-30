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
