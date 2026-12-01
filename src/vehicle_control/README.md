# vehicle_control

On SIGINT or SIGTERM the controller stops admission, withdraws local setpoint authority, and
drains its accepted flight work before shutting down the ROS context.

`vehicle_control` is the only application package that depends on `px4_msgs`. Its PX4 adapter owns DDS topic names, command routing and acknowledgments, telemetry conversion, and ENU/NED conversion. The MAVSDK mission connection owns MAVLink upload and progress for onboard routes. The node publishes `VehicleState` and serves the internal `vehicle_control/takeoff`, `vehicle_control/navigate_to`, `vehicle_control/follow_trajectory`, `vehicle_control/orbit_point`, `vehicle_control/land`, and `vehicle_control/fly_mission` actions. `mission_execution` is their sole application client. External callers use the [mission-execution interface](../mission_execution/README.md). Vehicle control validates and executes the selected operation; mission execution owns intent admission, serialization, and landing preemption.

Compiled missions use fixed geographic destinations. Local telemetry and Offboard position setpoints use `local_enu` in meters from PX4's local-position origin. PX4 v1.17 local position and trajectory setpoints use NED, so the adapter maps ENU `(east, north, up)` to PX4 `(north, east, down)`.

`NavigateTo` leaves yaw unspecified when `look_at_target` is false. When enabled, it updates yaw at a maximum setpoint rate of 2 radians per second toward the horizontal bearing from the current position to the absolute `look_at_position` in `local_enu`. Position targets remain in ENU and do not rotate with yaw. Navigation succeeds after position is within its requested tolerance and yaw error is at most 0.2 radians for 0.5 seconds. PX4 controls the resulting attitude and rotor outputs.

`FollowTrajectory` controls position alone by default. Set `control_yaw` to true to interpolate each point's `yaw_rad`; the action then requires valid yaw telemetry and checks the final wrapped yaw error against `yaw_tolerance_rad` for 0.5 seconds. A zero tolerance selects the configured default. When `control_yaw` is false, yaw fields are ignored, `yaw_tolerance_rad` must be zero, and yaw error feedback and results are NaN. Yaw control ends when the action completes or cancels.

`enable_flight_commands` defaults to false. The startup-only `flight_capability_profile` defaults to `native`, which allows uploaded missions and native Land when flight commands are enabled. The opt-in `offboard_simulation` profile also allows standalone takeoff, navigation, trajectory, and orbit in controlled simulation. The native profile can explicitly commission a standalone takeoff height through `native_takeoff_altitude_m`. Its default value of zero leaves standalone native takeoff disabled. Both settings and `local_supervisor_socket` are read-only after startup.

An authenticated local supervisor claims the UUID of a currently accepted internal action before the action can send any flight command. The supervisor and controller use the same Unix sequenced-packet socket in an existing mode-0700 directory owned by their effective UID. An admitted local operation owns one PX4 connection epoch and local frame revision. Heading-controlled operations also own a heading revision. Armed local operations enter Offboard from native Hold or continue a current application-owned hold. Telemetry reporting external airborne Offboard grants no publication authority. Bounded prestream sends only `OffboardControlMode` for at least 1 second before requesting Offboard. The controller publishes the captured position target after fresh PX4 status confirms Offboard. Prestream and mode entry have a combined 8-second limit, further bounded by the operation deadline. Experimental Offboard takeoff runs from landed and disarmed, confirms Offboard, then requests arming and climbs.

Setpoint and heartbeat output requires fresh PX4 status, local position, and land state. Required yaw and velocity must remain valid. A mode departure, failsafe, changed epoch or frame, or expired deadline revokes the operation and its target. Outgoing Offboard topics use volatile durability. Native mission and Land admission release local control before commanding PX4.

Navigation and trajectory cancellation capture the current position and confirm position within the configured default tolerance and speed at most 0.3 m/s for 0.5 seconds. Settle confirmation is bounded by 12 seconds and the operation deadline. Successful local operations and confirmed cancellations retain a position-only Offboard hold while the same authenticated session renews the lease. Each lease expires 500 milliseconds after receipt. The same socket may transfer the current hold to an accepted successor UUID. Socket closure, late or invalid renewal, or loss of required PX4 state revokes authority. A new socket cannot renew or take over the previous operation. PX4 applies its configured recovery when Offboard heartbeats cease.

A commissioned native takeoff requires a landed, disarmed rotary-wing PX4 vehicle with current preflight eligibility and fused geographic altitude. The requested height must match the startup setting and the live PX4 `MIS_TAKEOFF_ALT` read over MAVLink. Vehicle control requests PX4 Takeoff, confirms mode before requesting arming, and monitors the same connection through a settled native Hold at the requested relative height. Success requires airborne, armed native Hold, altitude within the configured position tolerance, and speed at most 0.3 m/s for 0.5 seconds. Cancellation before arming sends no arm command. Cancellation after arming reports canceled only when the terminal Hold is confirmed. This path uses zero Offboard output.

Landing uses PX4's `VEHICLE_CMD_NAV_LAND`, waits for its land detector, disarms if needed, and selects Auto Loiter. The action succeeds after PX4 reports landed, disarmed, and in Auto Loiter.

`OrbitPoint` sends one PX4 `VEHICLE_CMD_DO_ORBIT` command. It accepts an armed, airborne rotary-wing vehicle in application-owned Offboard hold or native Hold with fresh global-reference and velocity telemetry. A Hold start establishes and settles Offboard before requesting Orbit. Its center is an absolute point in `local_enu`; the center altitude is the requested orbit altitude. PX4 performs the approach and circle. The action measures signed angular travel from position telemetry after the vehicle reaches the requested radius and altitude band. It rejects a missing or changed local reference, unsupported vehicle state, invalid radius or speed, and speeds above the 2 m/s² lateral-acceleration bound. Defaults limit the radius to 20 m, speed to 3 m/s, and center distance from the local origin to 100 m. These bounds are ROS parameters `max_orbit_radius_m`, `max_orbit_speed_mps`, and `max_orbit_center_distance_m`.

Revolution tracking requires advancing estimator sample timestamps in one connection epoch and local frame revision. A missing timestamp, a gap over 250 ms, or a departure from the radius or altitude band requires a new in-band baseline. An in-band step exceeding 90 degrees or a three-dimensional displacement above `max_orbit_speed_mps` times elapsed sample time plus 0.10 meters aborts before crediting that step. The displacement allowance is provisional for `offboard_simulation`.

`OrbitPoint` leaves yaw uncontrolled by default. Set `face_center` to true to request PX4 center-facing yaw. The action then requires valid yaw telemetry, checks the wrapped heading error while the vehicle is on the orbit circle, and fails after two seconds outside `yaw_tolerance_rad`. It completes only while yaw is within tolerance. Zero tolerance selects 0.524 radians. A nonzero yaw tolerance requires `face_center`.

After completion or cancellation in intact native Orbit, `OrbitPoint` captures the current position, streams Offboard setpoints for one second, requests Offboard, and waits for position and velocity to settle. It reports success or cancellation only after Offboard hold is confirmed. A mode departure, invalid telemetry, changed frame, or implausible displacement during Orbit causes failure and leaves the active PX4 mode in control. Orbit entry requires a fresh post-send `VehicleStatus.nav_state` observation in the original connection epoch.

Vehicle lifecycle, goal rejection, and PX4 transition events use ROS logging. Rejection logs include goal values, telemetry freshness, and yaw validity. Failed action results include measured progress, PX4 state, and applicable tolerances. The control setpoint timer does not emit per-setpoint log messages.

The PX4 topic prefix is the full path through `fmu` and is independent of the ROS namespace. For example, application namespace `/uav_1` with PX4 prefix `/uav_1/fmu` resolves app actions under `/uav_1` and PX4 topics under `/uav_1/fmu/in/...` and `/uav_1/fmu/out/...`.

## PX4 command acknowledgments

The read-only startup parameter `px4_command_transport` selects `topic` or `service`. Its default is
`topic`. One command exchange may be open per adapter. Each exchange belongs to the admitted
operation and the current PX4 connection epoch. The send guard checks the current control phase for
local operations.

The topic transport publishes to `in/vehicle_command` with reliable, volatile QoS and subscribes to
`out/vehicle_command_ack` with best-effort, volatile QoS and receive depth 16. A terminal result can
replace an intermediate acknowledgment. The adapter ignores responses collected after the acknowledgment
deadline and responses with a DDS source timestamp before the send. A reply for a repeated command enum
or without a DDS source timestamp has ambiguous correlation. The topic protocol has no per-request
identifier.

The service transport sends an asynchronous `px4_msgs/srv/VehicleCommand` request to
`<px4_topic_prefix>/vehicle_command`. It checks discovery before each send and matches a reply to its
ROS request, command enum and requester address. The client retires responses on acknowledgment
timeout, exchange completion, cancellation, owner loss, and connection changes. Retiring a request
only releases client response state. PX4 may already have applied a sent command. An unavailable
service produces an unavailable outcome. Changing the selected transport requires restarting the node.
With strict controller identity enabled, an identity conflict retires any pending exchange.

Both transports target the configured PX4 system and autopilot component 1. The adapter checks
acknowledgments for requester system 255 and component 1. PX4 v1.17 leaves
`VehicleCommandAck.from_external` unset on acknowledgments.

The controller requires independently published post-send status in the same connection epoch for a
sent command to succeed. The publication boundary uses DDS source time or synchronized PX4 time. The
documented setups run the DDS Agent and adapter on the same host. Fresh post-send status can confirm a
lost acknowledgment. A rejection, timeout, cancellation, or authority loss ends collection and causes
no automatic retransmission. Logs retain raw PX4 result fields and distinguish unavailable, rejected,
confirmed, accepted-unconfirmed, progress-unconfirmed, and unknown outcomes.

## Telemetry streams and epochs

The adapter subscribes to telemetry with best-effort, transient-local QoS and receive depth 1. Each snapshot uses one steady-clock time to evaluate age. The controller's `telemetry_timeout_sec` defaults to 1 second.

| PX4 topic under `px4_topic_prefix` | Validity | Receive expiry |
| --- | --- | --- |
| `out/vehicle_status_v1` | Arm, mode, failsafe, and vehicle type | `telemetry_timeout_sec` |
| `out/vehicle_local_position_v1` | ENU position, ENU velocity, yaw, and geographic reference, evaluated separately | `telemetry_timeout_sec` |
| `out/vehicle_global_position` | Fused WGS84/AMSL position and uncertainty | `telemetry_timeout_sec` |
| `out/vehicle_land_detected` | Touchdown | Greater of 2 seconds and `telemetry_timeout_sec` |
| `out/battery_status_v1` | Connected battery with finite remaining fraction | Greater of 2 seconds and `telemetry_timeout_sec` |

The land detector republishes unchanged state once per second. Geographic admission requires PX4 latitude/longitude and AMSL validity, finite in-range coordinates, and finite nonnegative horizontal and vertical uncertainties. PX4 dead-reckoning status invalidates the geographic estimate. Site-specific uncertainty cutoffs require qualified measurements. The geographic origin used to project local commands has its own validity.

The adapter rejects duplicate or older source and estimator sample times. The DDS source timestamp and time-synchronized PX4 publications are checked against local system time to reject expired data. The adapter checks differences in source time against local steady elapsed time. ROS time is used for the state publication stamp. Local expiry and application waits use steady time.

A stream begins after two fresh advancing observations from one publisher, received at least 5 milliseconds apart. After startup, a status publisher change, a status clock discontinuity, or expiry of status, local position, and geographic streams together requires a new status baseline. A lone old status packet cannot advance the epoch. During re-baselining the streams are unknown. Confirming the replacement status baseline increments the process-local epoch, clears dependent observations, and requires advancing samples from each stream again.

The first local observation in each epoch advances both local and heading revisions. Within an epoch the local revision advances when PX4's reference timestamp, reference values, global-reference flags, or XY/Z reset counters change. A heading reset increments its own revision. Navigation and trajectories monitor the captured epoch and local revision. Operations that command yaw also check its revision. Native missions monitor fresh status and the fused geographic estimate in the upload epoch. A local-frame change leaves uploaded WGS84/AMSL destinations fixed. Touchdown confirmation uses the independent land detector.

## Uploaded missions

The internal `vehicle_control/fly_mission` action accepts fixed WGS84/AMSL takeoff and waypoint positions and a captured geographic starting position. Vehicle control validates coordinate ranges, start movement, and meter-based envelopes before encoding geographic destinations directly into mission items. MAVSDK 4.2.0 uploads raw takeoff, waypoint, optional ROI, and optional land items. Before arming, vehicle control verifies the targeted upload ACK, normalized stored-item readback, and a fresh matching plan ID at item zero. PX4 Mission mode executes the route without an Offboard stream. A mission requires fresh ordered progress with the verified plan ID and independent PX4 state for terminal success.

The startup-only `require_explicit_landing` parameter defaults to `false`. When `true`, `FlyMission` requires an explicit landing position. A declared WGS84/AMSL destination is encoded into the native Land item after bounding its displacement from launch. Legacy embedded landing requires a final waypoint. A takeoff-only goal omits landing, and an explicit takeoff-and-land goal can omit waypoints.

`mission_connection_url` defaults to `udpin://0.0.0.0:14540`. The selected MAVLink autopilot must match `px4_system_id`. Configure a separate MAVLink endpoint for each vehicle. DDS remains required for status, position, command acknowledgments, and cancellation confirmation. `VehicleState.holding` and `VehicleState.mission` expose fresh native mode status.

`require_verified_px4_identity` enables the native fleet identity gate. It requires fresh DDS status
from the primary component of the expected PX4 system and exactly one connected autopilot with that
system ID on the configured MAVLink endpoint. A conflicting DDS status or a changed status publisher
latches a conflict until the application restarts. `VehicleState.px4_identity_verified` reports the
combined check. Commissioning verifies that both links lead to the assigned physical controller.

Only one mission uploader may control a vehicle during an application run. The onboard mission guide defines the readback normalization, transfer drain, and restart rules. Do not upload or select mission items through QGroundControl while a ROS mission is active. Cancellation confirms native Hold, or landed/disarmed state before takeoff. Telemetry loss and external mode changes return failure; active PX4 failsafes are not overridden. After successful uploaded landing, the terminal contract is landed and disarmed; Auto Loiter is not required.

Native Hold requires global position and follows PX4's configured Hold altitude policy. Standalone navigation, trajectories, and orbit accept native Hold in the simulation profile and establish a settled Offboard hold before motion.

See the [onboard mission guide](../../docs/architecture/PX4-ONBOARD-MISSIONS.md) for native waypoint acceptance, retained code, operating constraints, and validation evidence.

`NavigateTo` accepts internal `wgs84` or `local_enu` goals. Public relative commands resolve in mission execution. Geographic navigation projects at this package boundary. Both input frames limit navigation to 1,000 horizontal meters and 120 meters of height change from the current position. Experimental standalone takeoff accepts heights up to 120 meters. See the [coordinate guide](../../docs/architecture/COORDINATES.md).
