# swarm_coordination

`PeerObservationWindow` tracks the order and age of samples for one bound peer session. Its tests
pass synthetic samples directly to the receiver.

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

Periodic observations use a shallow best-effort stream with volatile durability. Deadline and liveliness
events can prompt an expiry check. The receiver clock and accepted sequence determine freshness.
Flight admission requires independent local telemetry and identity checks.
Commissioned participant identity and topic permissions are prerequisites for trusting a transport source.
The current window is a Python library. ROS message encoding, topic delivery, session rebind verification,
and workload qualification are open in [fleet identity and peer transport](../../docs/implementation/10-fleet-identity-and-peer-transport.md).
