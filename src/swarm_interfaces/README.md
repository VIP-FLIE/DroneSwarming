# swarm_interfaces

Application contracts use `local_enu`: X is east, Y is north, and Z is up, in meters from PX4's local-position origin. PX4-specific message types belong in `vehicle_control` only.

The public command endpoints belong to `mission_execution`; `vehicle_control/<operation>` endpoints are internal execution contracts. Both use the existing `Takeoff`, `NavigateTo`, `FollowTrajectory`, `OrbitPoint`, and `Land` types. `ExecuteWaypointMission` retains its public endpoint and origin semantics.

`OrbitPoint` accepts an absolute `local_enu` center and requests a finite, signed orbit from `vehicle_control`. The center Z value is orbit altitude. The result reports measured completed revolutions and succeeds only after Offboard hold is confirmed. `ExecuteWaypointMission` can optionally run the same action after its waypoints; its orbit-center offset uses the mission-start origin.

`NavigateTo` accepts an optional absolute `local_enu` look-at point. The vehicle yaw tracks the horizontal bearing to that point while position control continues to use the independent ENU position target. `ExecuteWaypointMission` can apply one look-at offset, relative to the mission-start position, to every waypoint.

`SearchRegion`, `TaskAssignment`, and `VictimReport` are provisional initial contracts. Refine them when coordination and perception are implemented.

`ExecuteFlightPlan` carries bounded JSON content to mission execution. `PlanFlight` is a planning-only service: JSON, vehicle ID, and one captured `VehicleState` produce mission-start waypoint offsets, takeoff climb, and optional orbit instructions. Its response contains application coordinates and no flight side effects. JSON execution always lands after successful path completion. See the [schema](../mission_planner/README.md).

`VehicleState.local_frame_revision` identifies changes to the local geographic reference or estimator position-reset counters. `global_reference_valid` gates `reference_latitude_deg`, `reference_longitude_deg`, and `reference_altitude_amsl_m`. These fields describe the geographic location of the local ENU origin. AMSL height is meters above mean sea level. Geographic planning requires valid reference fields and a nonzero revision. Executors abort translated missions if the revision changes.

## Geographic mission contract

All application endpoints are relative to the vehicle namespace. The default vehicle ID is `uav_1` at the root namespace and the namespace with slash separators replaced by underscores otherwise. Set `vehicle_id` explicitly to bind a stable ID across namespace changes. The geographic launch profile is `vip_windy_solo_v1`.

| Endpoint | Geographic behavior |
| --- | --- |
| `vehicle_state` | `position` stays in local ENU. `global_position` carries WGS84 latitude and longitude in degrees and altitude in meters AMSL. `global_position_valid` gates use of current geography. Use `source_epoch`, advancing `source_sample_time_usec`, and local monotonic receive age together. A changed epoch invalidates an in-flight reservation. Repeated publication cannot refresh a position sample. |
| `mission_planner/plan_flight` | Receives document bytes as ROS string, the configured vehicle and profile, and one fresh start snapshot. Returns fully validated geographic steps, run limit, document digest and a stable validation code. |
| `mission_execution/execute_flight_plan` | Accepts file contents and dispatches one child at a time. Results and feedback include the ROS goal UUID in `run_id` and the applicable feature ID. `completed_steps` credits confirmed steps including takeoff, hold and landing. `completed_waypoints` credits confirmed goto steps. |
| `vehicle_control/takeoff`, `vehicle_control/navigate_to`, `vehicle_control/land` | `use_geographic_target=true` selects `geographic_target`. Its altitude is the takeoff or navigation altitude for airborne targets and the pad elevation for landing. False preserves the standalone fields and their original defaults. |
| `vehicle_control/hold_geographic` | Holds a fixed geographic target for `duration_sec` after settling. A hold timeout includes acquisition and settling. |

Geographic action success requires `geographic_completion_valid` and a fresh `final_state` observation for the requested position and authority. Land completion requires a fresh landed, disarmed, outside-Offboard observation inside the touchdown disk. Hold duration uses continuously settled observations. Child timeouts use positive finite seconds. The executor owns the mission steady deadline and has a separate bounded recovery interval.

The additive interface fields compile with baseline source callers. All ROS peers must be built from the same interface revision.

The launch argument `site_profile` identifies the profile and defaults to `vip_windy_solo_v1`. The application ships this one profile. The planner checks a route against its metric rectangle, altitude band, margins, timing limits and landing disk. The executor and controller use the same profile, which is installed by `swarm_geometry`. A start snapshot must be landed and disarmed, with valid coherent position, reference, velocity and source identity. Its measured ground altitude and horizontal position must agree with the profile pad within the profile bounds. The executor checks sample freshness at admission. The planner checks snapshot fields without comparing its process clock to the controller's source time.

[Shared executable and rejection fixtures](../../tests/fixtures/gps_mission)
