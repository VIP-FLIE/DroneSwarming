# swarm_interfaces

`VehicleState.px4_identity_verified` reports fresh DDS and MAVLink controller identity evidence for
the native fleet profile. A zero value represents unavailable evidence.

## Peer status

`PeerStatus` carries the source aircraft and boot IDs, session sequence, verified observations,
and optional task state on `<namespace>/peer_status`. The receiver binds the source topic and
identity in its local configuration and measures expiry using its monotonic clock. A nonempty
`flight_plan_id` contains the lowercase SHA-256 of the commissioned sector plan. The zero-valued
task status means unknown. Topic reliability is best effort with volatile durability and depth one.
[Peer transport contract](../swarm_coordination/README.md)

## Local supervision protocol

The version 1 Offboard supervision protocol uses one Linux Unix-domain sequenced packet connection.
The configured `local_supervisor_socket` path belongs in a service-owned directory with mode 0700.
Endpoints validate the peer effective UID from kernel socket credentials. Processes running under the
same service UID share the local trust boundary. Remote ROS peers have no supervision endpoint.

| Packet | Fields in order |
| --- | --- |
| Request, 26 bytes | Version, operation, 64-bit sequence, 16-byte accepted ROS child goal ID |
| Response, 18 bytes | Version, phase, echoed 64-bit sequence, 64-bit controller telemetry epoch |

Integers use network byte order. Version 1 operations are claim (1), renew (2), and release (3).
Response phases are denied (1), pending (2), owned (3), retained (4), and released (5).
Each connection has one request outstanding and a strictly increasing nonzero sequence.
The server grants only the exact accepted, unclaimed goal. A retained hold can transfer to a
new accepted goal on the same connection. A renewal uses the existing goal ID, connection, and epoch.

Renewal runs every 100 milliseconds. The controller expires the lease 500 milliseconds after the
last grant or renewal on its own steady clock. The controller withdraws the lease on a disconnect,
malformed packet, invalid request from its owner, changed epoch, or authority loss. The accepted goal
remains revoked after expiry. A new socket cannot renew that goal. The executor closes on a timed-out
response or invalid response sequence or epoch. Native actions use their ROS result and vehicle state.

Compiled mission destinations use `GeographicPosition`: float64 WGS84 latitude/longitude in degrees and altitude in meters above mean sea level. Shared planning geometry uses ENU meters from a documented geographic anchor. PX4 message types remain confined to `vehicle_control`.

Public endpoints belong to `mission_execution`. `vehicle_control/<operation>` endpoints are internal execution contracts. Build and source the entire workspace after changing these messages, actions, or services.

| Contract | Coordinate semantics |
| --- | --- |
| `VehicleState` | Local ENU telemetry plus a validity-gated current `geographic_position` and estimator-origin diagnostics |
| `NavigateTo` | Public `relative_enu`, `relative_body`, `wgs84`, or legacy `local_enu`; relative input resolves once to WGS84 before child dispatch |
| `ExecuteWaypointMission` | Authored relative ENU/body offsets or WGS84 destinations, selected by `frame_id` |
| `PlanFlight` | JSON, vehicle ID, and a captured state produce fixed geographic waypoints, takeoff climb, and an optional geographic orbit center or native landing position |
| `FlyMission` | Captured geographic starting position, geographic takeoff/waypoint/ROI and optional landing destinations, and execution settings |
| `FollowTrajectory` | Timed estimator-local ENU positions and optional ROS yaw |
| `OrbitPoint` | Estimator-local ENU center and finite orbit settings |

`NavigateTo.geographic_target` and `look_at_geographic_position` apply to `wgs84`. `target_position` and `look_at_position` apply to the other public frames. Relative body axes are forward, left, and up at one captured heading. Relative ENU axes remain east, north, and up.

`ExecuteWaypointMission.waypoint_positions`, `look_at_geographic_position`, and `orbit_center_geographic` apply to `wgs84`. Its offset fields apply to `relative_enu` or `relative_body`. Geographic and relative waypoint lists cannot be combined. An empty frame retains the previous relative ENU input convention. Every relative mission waypoint uses one captured start. Takeoff altitude is a vertical climb from that start for every input frame.

`ExecuteWaypointMission`, `PlanFlight` responses, and `FlyMission` use `has_explicit_landing_position` to enable `landing_position`. This position is fixed WGS84 with AMSL altitude for all input frames and requires embedded native landing. Legacy final-waypoint landing requires at least one waypoint. An explicit landing position supports a takeoff/landing route with zero waypoints.

`VehicleState` telemetry contract 1 requires explicit validity. Rebuild the interface overlay on every publisher and subscriber. A zero connection epoch means startup has no admitted stream. The header stamp is ROS publication time. The geometry is in `<aircraft namespace>/local_enu`, with `local_enu` at the root. Position, velocity, heading, arm and mode, touchdown, geographic position, geographic reference, and battery each have validity fields.

`status_valid` gates `armed`, `offboard`, `holding`, `mission`, and `failsafe`. `land_state_valid` gates `landed`. Invalid flags express unknown state. `battery_available` gates the percent value in `[0, 100]`. An unavailable battery has NaN percentage.

`global_position_valid` gates fused WGS84/AMSL position and its horizontal and vertical uncertainty in meters. `global_reference_valid` gates the geographic coordinates of the estimator-local origin. `connection_epoch`, `local_frame_revision`, and `heading_revision` describe the captured state together. `local_sample_timestamp_us` is PX4 sample time within the epoch. Zero means unavailable. Geographic missions preserve fixed destinations across local revisions. A geographic orbit center is projected at the local orbit handoff.

`VehicleState.holding` and `VehicleState.mission` expose fresh native PX4 mode status. Uploaded mission cancellation confirms native Hold or landed/disarmed state. Navigation confirms a settled Offboard hold; orbit confirms Offboard recovery. The action result and state topic arrive independently.

`SearchRegion`, `TaskAssignment`, and `VictimReport` are provisional definitions without coordination or perception runtime.

The synthetic fixed-sector tests use Python reports. A ROS peer-status message, transport wiring, and
verified session binding are open in [Plan 10](../../docs/implementation/10-fleet-identity-and-peer-transport.md).

The [coordinate guide](../../docs/architecture/COORDINATES.md) provides commands and sensing limits; the [planner guide](../mission_planner/README.md) defines JSON inputs; the [onboard mission guide](../../docs/architecture/PX4-ONBOARD-MISSIONS.md) defines upload and cancellation.
