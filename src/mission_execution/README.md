# mission_execution

The native fleet profile sets `require_verified_px4_identity`. Public flight admission requires a
fresh `VehicleState` with `px4_identity_verified=true`. Stored routes in the fleet profile also
require a [fixed landing destination](../../docs/architecture/JSON-FLIGHT-PLANS.md).

`mission_execution` is the sole application command authority for `vehicle_control`. Mission callers and the flight-test runner submit flight intent here. The node selects operations using fresh `VehicleState` and owns all application clients for vehicle-control actions. PX4 messages, DDS topics, and frame conversion remain inside `vehicle_control`.

| Public endpoint | Action type | Behavior |
| --- | --- | --- |
| `mission_execution/execute_flight_plan` | `ExecuteFlightPlan` | Decode JSON through the planner, then execute the selected vehicle assignment and land |
| `execute_waypoint_mission` | `ExecuteWaypointMission` | Uploaded PX4 takeoff/waypoint/landing route, with an optional finite-orbit tail |
| `mission_execution/takeoff` | `Takeoff` | Select a vertical climb from a landed, disarmed state |
| `mission_execution/navigate_to` | `NavigateTo` | Select GPS/AMSL, relative ENU/body, or legacy local ENU navigation from application-owned Offboard hold or native Hold |
| `mission_execution/follow_trajectory` | `FollowTrajectory` | Select a timed position trajectory with optional yaw |
| `mission_execution/orbit_point` | `OrbitPoint` | Select a finite orbit with optional center-facing yaw |
| `mission_execution/land` | `Land` | Interrupt ordinary flight work and request controlled landing |

The startup-only `enable_flight_commands` switch defaults to false. With the switch enabled, the `native` profile admits uploaded waypoint and JSON missions and native Land. A nonzero commissioned `native_takeoff_altitude_m` also admits standalone Takeoff at that exact height. The controller verifies the live PX4 parameter before commanding the vehicle. The `offboard_simulation` profile adds standalone takeoff, navigation, trajectory, and orbit for controlled simulation. Both nodes use the same configured `local_supervisor_socket` in a private runtime directory. The executor claims the internal ROS goal UUID and renews it while the child owns local control. Waypoint goals with an orbit tail are rejected in the native profile. JSON plans with a compiled orbit tail fail before any child flight action is sent. Direct requests to the corresponding internal endpoints face the same capability gate.

All names are relative to the application namespace. The five operation types are reused to preserve flight-test goal fields, feedback, measured result fields, and cancellation. Public operation endpoints share admission and state checks with waypoint missions. Internal child endpoints use `vehicle_control/<operation>` and are called only by this package.

Request explicit landing through the public endpoint:

```bash
ros2 action send_goal /mission_execution/land swarm_interfaces/action/Land \
  "{timeout_sec: 60.0}" --feedback
```

Only one ordinary command is admitted at a time. Conflicting ordinary requests and duplicate landing requests are rejected, with a ROS rejection diagnostic. Invalid landing goals cannot interrupt a route. An accepted landing interrupts the active ordinary request, requests child cancellation, and waits for its terminal result before dispatching `Land`. The interrupted request returns aborted unless its caller also canceled it. A landing is committed when accepted by mission execution; its public cancel requests are rejected.

Ordinary cancellation propagates to the active child. Navigation and trajectory cancellation report canceled after position and velocity settle. Vehicle control retains the confirmed hold while the executor renews that child UUID over the authenticated local socket. A loss of supervision ends the stream no later than 500 milliseconds after the last valid renewal, subject to controller scheduling. An unconfirmed hold returns aborted. Orbit cancellation waits for vehicle control to restore and confirm Offboard hold. A confirmed canceled child ends its canceled parent with `success=false`. A child failure during cancellation returns aborted and retains its failure diagnostic, including an orbit hold-recovery failure. Child rejection, failure, missing result, unavailable server, and invalid or stale state return unsuccessful results with diagnostic text. Measured child result fields and operation feedback are retained.

The default server and goal-response deadline is 10 seconds. Cancellation drains for at most 15 seconds. A committed child landing can drain until its result deadline because PX4 may reject its cancellation. A late acceptance triggers one cancellation for that child goal ID. The executor releases the child reservation only after rejection or a correlated ROS terminal result. An unknown result leaves the reservation active and aborts the parent. A queued explicit landing waits at most the server deadline for that outstanding child, then returns failure. PX4 and the operator recovery path retain responsibility when the execution boundary is unreachable.

Explicit landing feedback uses `LAND_QUEUED` at public admission, `LAND_SENT` after dispatch to vehicle control, and `LAND_DESCENT_REPORTED` when the controller reports descent. The result message uses `LAND_LANDED_DISARMED` when the child reports touchdown and fresh vehicle state in the dispatch epoch confirms touchdown, disarm, and Offboard exit. `LAND_NOT_SENT` identifies failure before dispatch. `LAND_UNCONFIRMED` identifies an unsuccessful landing after dispatch was attempted. The result's `landed` field reports fresh land-detector evidence independently of disarm.

Local operation admission requires a recently received, valid, finite position in the executor's aircraft frame. Arm and mode flags require `status_valid`. Touchdown requires `land_state_valid`. Heading requests require valid finite yaw. Standalone airborne operations require armed, airborne native Hold or an application-owned Offboard hold. Vehicle control establishes Offboard before executing those operations. State is checked again immediately before each child dispatch. A mission captures one eligible fused position and connection epoch. It checks the epoch before dispatching the uploaded route. Vehicle control independently checks PX4 telemetry, flight limits, and failsafes.

Pending and active children require fresh vehicle state in the connection epoch used at dispatch, including valid arm, mode, and land observations. Takeoff and landing can change arm and land state during execution. Navigation and trajectory require an armed, airborne vehicle in Offboard or native Hold. Orbit allows native mode transitions and requires an armed, airborne vehicle. An uploaded route requires a valid fused geographic position and can continue across a local estimator reset. Observed loss of required state triggers one child cancellation request and latches an unsuccessful parent outcome. An accepted landing retains the existing drain deadline for committed descent.

Offboard operations require a configured `local_supervisor_socket` in a private runtime directory. The executor authenticates the local controller connection before child dispatch and claims the exact accepted child goal ID. A connection or claim failure leaves the Offboard child unowned. The executor renews the grant every 100 milliseconds while fresh state remains valid. A missing acknowledgement, changed epoch, telemetry loss, or executor stop closes the session. An accepted child without renewed supervision is canceled. The executor releases an existing supervised hold before sending native Land. The [local supervision protocol](../swarm_interfaces/README.md#local-supervision-protocol) defines ownership and expiry.

Standalone Offboard success requires a child success, a current lease, and independent fresh armed and airborne Offboard state. Orbit also requires a finite completed revolution count that reaches the request. A caller-canceled local child requires either fresh landed/disarmed state or a supervised Offboard handoff. A caller-canceled uploaded route requires fresh landed/disarmed state or native Hold.

Relative waypoint offsets use one captured geographic start. ENU offsets use east/north/up; body offsets use forward/left/up at one captured valid heading. Relative input resolves once into geographic destinations. `frame_id: wgs84` uses `waypoint_positions` directly and requires the offset list to be empty. An empty frame preserves relative ENU input compatibility.

When `look_at_point_of_interest` is true, the uploaded route includes a fixed geographic ROI location, resolved from `look_at_offset` for relative input or supplied as `look_at_geographic_position` for WGS84 input. ROI is cleared after the waypoints. This uses PX4 mission heading behavior and does not apply standalone NavigateTo's measured yaw-settle contract.

When `orbit_after_waypoints` is true, the mission runs `OrbitPoint` after the waypoint list and before optional landing. The orbit center resolves to a geographic position using the same captured start as the waypoints. WGS84 requests supply `orbit_center_geographic`. At orbit handoff, the executor projects that center into the current estimator-local frame. `orbit_completed` is true only after the orbit action completes its requested revolutions and confirms Offboard hold. A failed or canceled orbit ends the mission without starting the landing action.

The action server runs mission work on a worker thread and uses asynchronous action clients. A mission cancellation requests cancellation of the active child and waits for its terminal result before ending the mission.

SIGINT and SIGTERM stop new admissions before the ROS context shuts down. The executor gives an active child up to 750 milliseconds to drain during shutdown. An outstanding child produces an unsuccessful result with unknown terminal state while ROS is available. The node joins the worker before the ROS executor stops.

Mission lifecycle events use ROS logging. The action feedback stream reports waypoint progress and OrbitPoint progress without logging each control setpoint.

JSON plans enter this node as content in `ExecuteFlightPlan.plan_json`. The executor captures a single valid start state, sends the content and `vehicle_id` to `mission_planner/plan_flight`, validates the translated response, and dispatches one fixed geographic route. JSON is limited to 65,536 bytes. The planner service deadline uses `action_server_timeout_sec`. Cancellation and explicit landing also interrupt planning; late responses cannot execute.

`vehicle_id` defaults to the application namespace with slashes replaced by underscores, or `uav_1` at root. `maximum_plan_altitude_m` and `maximum_plan_distance_m` default to 30 and 100 meters. Geographic destinations remain fixed across local-frame changes. Vehicle control checks geographic start movement before arming. PX4 executes stored geographic destinations. An optional orbit tail captures the current local reference at handoff. JSON missions start landed and disarmed and land after a successful path. See the [schema](../mission_planner/README.md) and [handoff](../../docs/architecture/JSON-FLIGHT-PLANS.md).

Source-aware swarm/operator arbitration and perception-driven flight are unimplemented. The current executor admits one ordinary command and gives an accepted explicit landing priority over that command.

## Onboard waypoint execution

The startup-only `require_explicit_landing` parameter defaults to `false`. A fleet deployment sets it to `true` on mission execution and vehicle control. It requires every stored route to include a fixed WGS84/AMSL landing position. The position is checked against the configured route envelope before FlyMission dispatch. Embedded landing can follow zero waypoints when the destination is explicit. Legacy embedded landing uses the final waypoint. A takeoff-only prefix without embedded landing is valid when the parameter is `false`.

Waypoint and JSON missions dispatch one internal `vehicle_control/fly_mission` action for native takeoff, waypoints, and optional landing. The route requires a valid global reference, a MAVLink connection, and a landed/disarmed start. The executor validates the complete resolved route before dispatch. It checks the takeoff climb, every waypoint, requested ROI, and orbit capability, sweep, and timing. The standard launch shares the startup route limits with the planner and controller. They default to 30 meters vertically and 100 meters horizontally from the captured start. Vehicle control rechecks the native route before upload. Its hard limits are 256 waypoints, 120 meters vertically, and 1,000 meters horizontally.

Launch applies `max_orbit_radius_m`, `max_orbit_speed_mps`, and `max_orbit_center_distance_m` to the planner, executor, and controller. Their defaults are 20 meters, 3 meters per second, and 100 meters from the estimator origin. The executor checks that last bound again in the current estimator frame at the orbit handoff. A mission preflight error identifies the failing stage and bound.

`maximum_mission_duration_sec` is a startup cap on normal mission stages. Its simulation default and
hard ceiling are 3600 seconds. The executor sums preparation, native route, requested orbit and
landing, and handoff allowances before native dispatch. One steady-clock deadline bounds preparation,
planning, child dispatch, results and normal handoff observations. Cancellation and shutdown use
their separately bounded recovery paths.

Cancellation ends the ROS mission after vehicle control confirms native Hold, or disarming if still landed. It does not preserve a resumable ROS action. Explicit landing waits for this child result before dispatching Land. A failed hold confirmation aborts the parent. PX4 failsafes and externally selected flight modes retain control.

The executor checks child progress against the dispatched geographic waypoint count. Feedback counts must stay within the route and may advance or repeat. A nonzero current waypoint identifies the next waypoint. A successful result requires the exact count, including zero for takeoff-only. An invalid count or conflicting ROS result status aborts the mission and preserves the last validated count. Invalid active feedback triggers child cancellation.

An uploaded route with embedded landing requires fresh landed and disarmed telemetry in its original connection epoch. A route without embedded landing requires armed, airborne native Hold in that epoch. The finite orbit is a separate child that starts from this Hold with a valid local position. The executor requires the requested revolutions and fresh Offboard state to confirm orbit completion. An optional subsequent Land requires that Offboard handoff, a child result indicating touchdown, and fresh landed and disarmed telemetry.

Waypoint acceptance uses PX4 mission acceptance and a 0.5-second dwell. Mission look-at requests become native ROI items and clear ROI after the route. They no longer promise NavigateTo's measured 0.2-radian heading tolerance. Standalone NavigateTo retains its existing heading contract.

Pause/resume, airborne route replacement, and perception-driven rejoin selection are not exposed by the current ROS API. The native mission remains stored in PX4 after cancellation. Reentering Mission through an external client can resume it. See the [onboard mission guide](../../docs/architecture/PX4-ONBOARD-MISSIONS.md).

Native waypoint deadlines are positive and at most 600 seconds; zero on the public mission action selects the configured default. Companion timeout parameters and standalone operation timeouts have a 3,600-second upper bound.

The [coordinate guide](../../docs/architecture/COORDINATES.md) provides forward, north, GPS, and landing commands. The drones use GPS/GNSS without vision or obstacle detection.
