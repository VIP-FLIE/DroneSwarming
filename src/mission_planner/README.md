# mission_planner

`mission_planner` compiles high-level JSON flight intent into bounded geographic destinations for one vehicle. It creates no flight-action clients. `mission_execution` accepts JSON through `mission_execution/execute_flight_plan`, captures fresh vehicle state, calls `mission_planner/plan_flight`, validates the response, and dispatches an uploaded takeoff/waypoint/landing route through `vehicle_control`. Circle plans retain a finite-orbit child after uploaded takeoff and require the experimental `offboard_simulation` flight capability profile in controlled simulation.

The standalone planner handles SIGINT and SIGTERM on the main thread. It exits the executor loop before removing the node, shutting down the executor, and invalidating its ROS context. Startup and executor errors propagate as process failures.

## Submit a file

Build and source the workspace. Start the [controlled simulation](../../README.md#simulation-flight-procedure), including the flight-enabled application. Submit the file through mission execution:

```bash
ros2 run mission_planner submit_flight_plan \
  /workspace/src/mission_planner/examples/relative-fleet.json
```

The root application selects `uav_1` by default. A namespaced application derives its `vehicle_id` from its namespace, replacing nested slashes with underscores. Set the launch argument `vehicle_id` for an explicit stable identifier. Submit the same fleet document separately to each vehicle's application namespace:

```bash
ros2 run mission_planner submit_flight_plan fleet.json --namespace /uav_1
ros2 run mission_planner submit_flight_plan fleet.json --namespace /uav_2
```

Each command waits for that vehicle's terminal mission result. Run the commands in separate terminals for concurrent submission. The file contents travel in the action goal; the executor does not read a caller-supplied server path. Ctrl-C requests mission cancellation and waits for the result. Cancellation drains the onboard child and confirms native Hold. It ends the ROS mission; no ROS resume endpoint is implemented. Use `mission_execution/land` for an explicit recovery landing.

## Version 2 fleet schema

```json
{
  "version": 2,
  "missions": [
    {
      "vehicle_ids": ["uav_1"],
      "frame_id": "relative_enu",
      "takeoff_altitude_m": 3.0,
      "waypoint_acceptance_radius_m": 0.5,
      "path": {"type": "waypoints", "points": [[3, 0], [3, 3], [0, 0]]}
    }
  ]
}
```

The root contains only `version` and `missions`. Each assignment contains the five fields shown above. Coordinate-specific fields are listed below. Assignments also accept a fixed WGS84 `landing_position`. Vehicle IDs contain 1 to 64 ASCII letters, digits, underscores, or hyphens and begin with a letter. Each ID occurs exactly once in the file. Unknown vehicles, duplicate assignments, unknown fields, and wildcard IDs fail validation. One assignment can name several IDs when the same intent is deliberate.

| Frame | Point order | Path altitude | Additional fields |
| --- | --- | --- | --- |
| `relative_enu` | `[east_m, north_m]` | `takeoff_altitude_m` above the captured vehicle start | None |
| `shared_enu` | `[east_m, north_m]` from a fixed geographic anchor | `takeoff_altitude_m` above the anchor's AMSL altitude | `origin`: `latitude_deg`, `longitude_deg`, `altitude_amsl_m` |
| `relative_body` | `[forward_m, left_m]` at captured heading | `takeoff_altitude_m` above captured start | None |
| `wgs84` | `[latitude_deg, longitude_deg]` | Constant `altitude_amsl_m` | Required `altitude_amsl_m` |

GPS pairs use latitude first. This differs from GeoJSON. Altitudes are meters above mean sea level (AMSL), matching the estimator's published reference. Ellipsoid height and terrain-relative altitude are unsupported.

Version 2 `takeoff_altitude_m` always requests a vertical climb from that vehicle's captured starting position. Shared-origin and GPS path altitude can differ from the takeoff height. Vehicles launching at different elevations require their own climb values if the vertical departure must reach the same AMSL height. Every path destination must remain above that vehicle's mission-start altitude and within its configured envelope.

Every mission requires valid geographic position telemetry. Relative coordinates without an origin resolve from each vehicle's captured geographic start. Body-relative coordinates also require valid yaw and resolve using its captured heading. `shared_enu` requires a fixed geographic `origin`; `relative_enu` with `origin` remains a compatibility alias. A body-relative mission cannot specify `origin` and requires valid yaw in its landed start snapshot. If heading becomes valid only after takeoff, use standalone `NavigateTo` with `frame_id: relative_body` after takeoff. Shared-origin and GPS assignments map to the same geographic positions even when vehicle estimator origins differ. GPS lawnmower geometry is expanded around a path-derived geographic anchor and compiled into identical geographic destinations across vehicles. Direct GPS waypoint values are retained without a projection round trip.

## Explicit native landing

A version 2 waypoint or lawnmower assignment can declare `landing_position` with `latitude_deg`, `longitude_deg`, and `altitude_amsl_m`. The position is fixed in WGS84 with AMSL height for every path frame. The planner and executor check it against the same launch-centered distance and altitude limits as the route. The altitude may equal the launch site's AMSL altitude. PX4 uses its native landing logic and independently confirms touchdown.

An empty `waypoints` list requires an explicit landing position and compiles to Takeoff followed by Land. Circle paths use the separate orbit and landing actions. Version 1 and version 2 waypoint routes without an explicit position retain final-waypoint landing when the executor permits legacy routes. Fleet deployment can require explicit landing on every stored route with `require_explicit_landing`.

The [explicit landing fleet example](examples/explicit-landing-fleet.json) declares separate simulated recovery positions. Match the recovery coordinates and AMSL heights to the commissioned simulation or launch site.

## Path types

All frames accept these path objects. Substitute GPS pairs for ENU pairs in `wgs84` paths. Distances, radii, spacing, and speed retain meter-based units.

| Type | Fields | Execution |
| --- | --- | --- |
| `waypoints` | `points`: ordered coordinate pairs | Navigate to each point at constant path altitude |
| `circle` | `center`, `radius_m`; optional `speed_m_s` (default 1) | One counterclockwise native orbit, then landing |
| `lawnmower` | `area`, `stripe_gap_m`; optional `stripe_heading_deg` | Expand alternating stripes into waypoints |

Lawnmower `area` is either `{"type":"polygon","vertices":[...]}` for a convex polygon, or `{"type":"circle","center":[...],"radius_m":...}`. Stripe heading is counterclockwise from east for ENU or from the captured forward axis for body-relative input. Polygon heading defaults to the first polygon edge. Circular-area heading defaults to east. Native orbit execution accepts legacy `point_spacing_m` as a compatibility field. All circle plans require a valid estimator geographic reference in the captured start snapshot. Mission execution projects the geographic center into the current estimator frame at the orbit handoff.

The examples directory contains [relative fleet](examples/relative-fleet.json), [body-relative forward/left](examples/relative-body.json), [GPS fleet](examples/gps-fleet.json), [shared origin](examples/shared-origin.json), [lawnmower](examples/lawnmower.json), and [legacy SAR triangle](examples/legacy-triangle.json). Replace geographic coordinates and AMSL heights with values for the actual launch site before submission. The shared-origin example assigns 3 and 5 meters AMSL in the zero-elevation `vip_windy` simulation world to its two routes; it implements no collision avoidance or separation guarantee.

The [synthetic two-sector reservation example](examples/synthetic/two-sector-reservations.json) is input
to the coordination test library. The reservation schema uses one geographic anchor and declares closed
phase volumes for each aircraft. [Synthetic reservation format](../swarm_coordination/README.md#synthetic-fixed-sectors)

## Validation and execution bounds

- JSON is UTF-8, at most 65,536 bytes. Duplicate keys, non-finite numbers, booleans in numeric fields, unknown versions, and malformed structures are rejected.
- Version 2 allows 1 to 64 assignments with 1 to 64 IDs each. Each route contains at most 256 generated waypoints; polygon areas contain at most 512 vertices.
- Default selected-vehicle bounds are 30 meters above mission start and 100 meters horizontally from mission start. The entire circle must fit the envelope. Hard configuration bounds are 120 meters vertically and 1,000 meters horizontally.
- Acceptance radius is positive and at most 10 meters. Circle radius is at least 1 meter, defaults to a maximum of 20 meters, and uses a default maximum speed of 3 meters per second. Centripetal acceleration must remain below 2 meters per second squared. Orbit centers also obey vehicle control's local-origin distance limit, default 100 meters.
- Orbit timeout is one revolution's nominal duration plus 30 seconds, with a minimum of 60 seconds and maximum of 600 seconds. Waypoint stages use the existing mission execution timeout defaults.
- Takeoff climb, acceptance radius, orbit radius, orbit speed, and orbit timeout must be within their limits in ROS float32 representation. Positive values that round to zero are rejected. The orbit sweep and acceleration checks include the encoded radius and speed.
- Every assignment's schema and geometry is validated. Geographic-reference availability and the selected vehicle's envelope are checked for its own assignment.
- Compilation completes before takeoff. Mission execution independently validates translated instructions. Planner failure, unavailable service, timeout, invalid output, cancellation, and landing preemption cannot dispatch a late planning response.
- A local-frame revision change alone does not invalidate geographic mission destinations. Stale or invalid geographic telemetry prevents dispatch. Orbit centers are projected into the current local frame at handoff and reject subsequent local reference changes.
- JSON missions start landed and disarmed and land after successful path completion. Failed or canceled paths retain the existing explicit recovery-landing contract.

The launch passes `maximum_plan_altitude_m` and `maximum_plan_distance_m` to both planner and executor. Orbit limits are shared with vehicle control. The executor owns admission, cancellation, landing priority, and all vehicle-action clients. The planner service performs computation without flight side effects.

## Version 1 compatibility

SAR files use root fields `version: 1`, `frame_id: "local_enu"`, `takeoff_altitude_m`, `waypoint_acceptance_radius_m`, and `path`. Coordinate pairs are absolute east/north positions from the estimator's local origin. `takeoff_altitude_m` is the absolute local Z for the path, so the executor's climb is that altitude minus its captured starting Z. The compiler preserves these meanings when resolving geographic destinations using the captured estimator reference. Version 1 contains no vehicle assignment. Use version 2 for fleet files.

## Source and swarm scope

The parser, lawnmower geometry, CLI behavior, legacy example, and focused tests are adapted from `sar-drone` commit `6be553d`, from `src/sar_drone/sar_drone/{flight_plan,lawnmower,flight_plan_cli}.py` and its tests. The retained BSD license is [LICENSE.sar-drone](LICENSE.sar-drone). The SAR planner's direct mission submission, hardcoded `/sar` endpoints, and PX4 dependencies are replaced by the executor-owned handoff.

Fleet assignments are explicit. Automatic area partitioning, fleet broadcast, synchronized starts, inter-vehicle collision avoidance, peer health, allocation, and interrupted-route replanning are unimplemented. Sending overlapping geographic routes to several IDs does not provide separation. The [JSON execution flow](../../docs/architecture/JSON-FLIGHT-PLANS.md) describes the planning/execution boundary and fleet limits.

The planning service requires the captured local position and fused WGS84/AMSL estimate in the selected aircraft's frame. Body-relative input also requires the captured yaw. Version 1 local ENU plans require a valid estimator geographic reference. Version 2 shared ENU plans use their explicit site `origin`. Flight execution requires a MAVLink mission connection. PX4 executes uploaded waypoints in Mission mode. [Onboard mission setup and behavior](../../docs/architecture/PX4-ONBOARD-MISSIONS.md)

The [coordinate guide](../../docs/architecture/COORDINATES.md) documents navigation commands, GPS/heading accuracy limits, shared frames, and research sources. The supported platform has no vision or obstacle sensing.
