# vehicle_control

`vehicle_control` is the only application package that depends on `px4_msgs`. Its PX4 adapter owns DDS topic names, command routing and acknowledgements, telemetry conversion, and ENU/NED conversion. The node publishes `VehicleState` and serves the internal `vehicle_control/takeoff`, `vehicle_control/navigate_to`, `vehicle_control/hold_geographic`, and `vehicle_control/land` actions. `mission_execution` is their sole application client. External callers use the [mission-execution interface](../mission_execution/README.md). Vehicle control validates and executes the selected operation; mission execution owns intent admission, serialization, and landing preemption.

The adapter matches command acknowledgements by command and destination system/component. PX4 v1.17 does not set `VehicleCommandAck.from_external` when it publishes acknowledgements. Transition logs identify the stage, command, attempt, acknowledgement, and observed state change. Action errors include PX4 result codes and result parameters for non-accepted acknowledgements.

Application positions use `local_enu` in meters from PX4's local-position origin. PX4 v1.17 local position and trajectory setpoints use NED, so the adapter maps ENU `(east, north, up)` to PX4 `(north, east, down)`.

Flight commands default to disabled. Idle startup emits zero commands, setpoints, and Offboard heartbeat even when flight commands are enabled and PX4 is already in Offboard. Check the vehicle, operator control link, PX4 preflight state, topic prefix, and system ID before enabling commands. An accepted takeoff prestreams for 1.1 seconds, confirms Offboard, and requests arming. An owned stream continues between actions while PX4 confirms Offboard authority and telemetry stays valid. Stale telemetry, a disconnected source epoch, a failsafe, or unexpected Offboard exit withdraws the stream.

The explicit landing path outside geographic authority uses PX4 Auto Land, confirms the land detector, disarms if needed, and confirms Auto Loiter. Navigation within a plan leaves yaw unspecified.

The PX4 topic prefix is the full path through `fmu` and is independent of the ROS namespace. For example, application namespace `/uav_1` with PX4 prefix `/uav_1/fmu` resolves app actions under `/uav_1` and PX4 topics under `/uav_1/fmu/in/...` and `/uav_1/fmu/out/...`.

## Geographic control and telemetry

`vehicle_id` defaults to the application namespace with slashes replaced by underscores, or `uav_1` at the root. `site_profile` defaults to `vip_windy_solo_v1`, the installed simulated operating site. PX4 status must match the configured system ID and autopilot component. The adapter drops zero, duplicate, reordered, and stale source timestamps. A new status epoch after a stale gap requires two ordered observations and discards the prior position, land, and acknowledgment observations. `telemetry_timeout_sec` accepts 0.05 to 5 seconds and defaults to 1 second. Land-state freshness uses at least 2 seconds. Geographic position requires an advancing position sample within 0.5 seconds.

`VehicleState` publishes local ENU position and velocity, reference coordinates, and current geographic position with independent validity flags. Geographic position uses the current sample's valid WGS84 reference and local position. Altitude is meters AMSL. The reference timestamp, geographic validity, and PX4 XY/Z reset counters change `local_frame_revision`. Fixed geographic targets stay fixed through coherent frame changes. The setpoint stream withdraws when observed geography is discontinuous, unavailable, or outside the profile volume.

Geographic takeoff requires fresh landed/disarmed status, settled position within the pad bounds, and PX4 preflight readiness. Geographic stages pace the fixed target in the site frame with the profile's per-axis speed and acceleration caps. The adapter projects each paced point into the current estimator frame. Takeoff and navigation require 0.5 seconds of advancing settled position and velocity samples. Hold measures its requested duration from confirmed settling and restarts the dwell after unsettled samples or a frame revision. A timeout or cancellation brakes the commanded motion inside the operating volume while valid authority continues.

Geographic landing requires a settled approach within 1.5 meters of the pad and within cruise altitude tolerance. It requests PX4 Auto Land once and requires a matched acknowledgment and observed Auto Land. Touchdown must be inside the 2-meter pad disk and within 0.5 meters of the pad altitude.

If PX4 restores Offboard after fresh, settled touchdown and disarm, the controller requests Hold once. The result requires fresh landed and disarmed status outside Offboard. PX4 controls descent and disarm.
