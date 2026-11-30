# swarm_coordination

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

## Coordination transport requirements

The sample payload for [search coordination](../../docs/implementation/11-leaderless-search-coordination.md)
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
