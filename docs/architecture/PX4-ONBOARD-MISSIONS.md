# PX4 onboard waypoint missions

`execute_waypoint_mission` and `mission_execution/execute_flight_plan` execute waypoint routes as uploaded PX4 missions. Firmware and messages remain PX4 v1.17.0. MAVSDK 4.2.0 supplies MissionRaw transfers and the MavlinkDirect listener. JsonCpp decodes the listener’s MAVLink field envelope.

## Execution changes

| Responsibility | Previous waypoint backend | Current waypoint backend |
| --- | --- | --- |
| Takeoff and waypoint dispatch | Takeoff child, then one NavigateTo child per waypoint | One internal FlyMission child |
| Route coordinates | Local ENU targets streamed as PX4 NED | Geographic latitude/longitude and AMSL mission items |
| Waypoint progression | ROS loop on the companion computer | PX4 mission executor |
| Ordinary route landing | Separate Land child | Uploaded Land item |
| Route motion setpoints | Application Offboard stream | PX4 generates motion |
| Cancellation | Streamed Offboard hold | Confirmed native Hold, or disarming if still landed |
| Optional finite circle | OrbitPoint child and optional Land | Retained OrbitPoint child and optional Land after uploaded takeoff/waypoints |

The old per-waypoint child-action loop and separate ordinary takeoff/landing transactions are removed from mission execution. The replacement adds raw mission construction, MAVLink upload/progress handling, and native-mode monitoring. It does not provide a net reduction in application source code.

Standalone Takeoff, NavigateTo, FollowTrajectory, OrbitPoint, and Land remain available. They serve individual commands and flight tests. Timed trajectories retain their timing and yaw contracts. Finite orbits retain measured revolution counting and Offboard recovery.

PX4 owns ordinary route execution after upload and arming. The companion retains input validation, route generation, command admission, monitoring, cancellation, and result reporting.

## Connection setup

Rebuild the image after changing the pinned dependencies:

```bash
./scripts/sim up --build -d simulation
./scripts/sim-shell
colcon build --symlink-install
source /workspace/install/setup.bash
```

Start the [controlled simulation](../../README.md#simulation-flight-procedure), including QGroundControl and passing PX4 preflight checks. Launch the application with:

```bash
ros2 launch drone_bringup single_vehicle.launch.py \
  enable_flight_commands:=true \
  mission_connection_url:=udpin://0.0.0.0:14540 \
  px4_system_id:=1
```

- The first local SITL vehicle sends its mission-capable MAVLink stream to UDP 14540. QGroundControl uses UDP 14550.
- Each vehicle requires a separate mission endpoint and matching system ID. ROS namespaces and DDS topic prefixes do not configure MAVLink routing.
- DDS carries position, command acknowledgments, and the independent PX4 status used to confirm mode
  changes, arming, disarming, and stopping. An unconfirmed startup command leaves the mission outcome
  uncertain until a physical effect or recovery transition is observed.
- The command topic is the default transport. The opt-in service resolves to
  `<px4_topic_prefix>/vehicle_command` when launched with `px4_command_transport:=service`.
  MAVLink still carries stored-route uploads and progress.
- A valid global reference is required even when public input uses relative ENU offsets. Local-only waypoint execution is unsupported by these mission endpoints.
- Use one uploader per aircraft during a run. A changed plan ID, an unexpected item selection, or a MAVLink disconnect invalidates the active ROS mission.
- Hardware needs a configured MAVLink link in addition to DDS. The [Pi setup](../setup/HITL-PI-SETUP.md) describes the native build and serial-link requirements. The [remote simulation guide](../setup/pi-desktop-sim.md#configure-the-mission-link) describes desktop-to-Pi routing.

## Stored mission and progress identity

PX4 v1.17.0 provides the stored plan ID in MISSION_ACK and MISSION_CURRENT. Vehicle control requires an accepted mission ACK addressed to the local MAVSDK companion, with the configured autopilot as sender and a nonzero plan ID. MissionRaw downloads the stored route before arming. Readback compares item order, mission type, autocontinue, geographic coordinates, AMSL altitude, and command parameters. The comparison accounts for the PX4 absolute-frame aliases, volatile item selection flags, and unused ROI heading normalization.

Vehicle control selects item zero in a separate transaction and waits for a fresh matching plan ID and selection on the bound autopilot. Arming requires fresh landed and disarmed state outside Auto Mission. Upload, readback, and selection each have a 10-second deadline. Cancellation drains a pending SDK operation for up to three additional seconds. An unresolved operation blocks replacement until its terminal callback arrives.

After the typed Mission mode request, route progress requires a fresh same-ID active observation at item zero and ordered observations for that plan. PX4 sends periodic MISSION_CURRENT at 1 Hz. Four seconds without a valid report, a regressing sequence, or changed plan identity aborts monitoring. Progress describes PX4 navigation item selection. The app counts geographic waypoints preceding the selected item and requires prior active selection of the final position item and PX4's complete state at the last item before terminal success. A trailing ROI clear can complete immediately after the last position item. Physical route coverage requires position evidence. Completion also requires airborne observation and a fresh same-epoch native Hold or landed and disarmed state, as applicable.

## Acceptance and completion

The upload contains Takeoff, waypoint, optional ROI setup/clear, and optional Land items. Latitude and longitude use MAVLink integer scaling. AMSL altitude is explicit in each compiled geographic destination. The captured geographic start supplies the vertical takeoff climb. Explicit landing encodes the declared WGS84 position and AMSL altitude in the Land item. PX4's land detector and disarm state confirm the actual terminal phase. Fleet deployments require an explicit recovery position by setting `require_explicit_landing` on both C++ nodes. Legacy final-waypoint landing requires a nonempty waypoint list.

Vehicle control rejects non-finite values, more than 256 waypoints, heights above 120 meters from mission start, and waypoints beyond 1,000 horizontal meters from mission start. JSON defaults are 30 meters vertically and 100 meters horizontally. Takeoff is a vertical climb. Movement or a reference change before arming invalidates the start conditions.

Native item deadlines are at most 600 seconds. Zero on the public waypoint action selects the configured default. Companion timeout parameters and standalone operation timeouts are capped at 3,600 seconds.

Waypoint acceptance uses PX4's mission acceptance radius and a 0.5-second dwell. PX4 altitude and trajectory parameters also affect acceptance and motion. This differs from the former NavigateTo 3D distance and heading-settle conditions. Mission look-at uses ROI items and clears ROI after the waypoints. It does not promise standalone NavigateTo's measured heading tolerance.

The executor requires the child to report the exact geographic waypoint count on success. Invalid or regressing progress fails the mission and retains the last validated count. A landing route requires fresh landed and disarmed state in the original connection epoch. A route without landing requires armed, airborne native Hold in that epoch. Hold requires global position and follows PX4's configured altitude policy.

Geographic destinations remain fixed after an estimator local-frame reset. Geographic distance feedback remains available across local revisions. A finite-orbit tail projects its geographic center into the current reference at the confirmed native Hold handoff and checks subsequent local revisions. A Land tail requires the requested orbit revolutions and fresh Offboard state.

## Cancellation, handoff, and process loss

Cancellation confirms native Hold, or disarming if the vehicle is still landed. An unconfirmed stop returns failure. Explicit landing cancels the active child and waits for its terminal result before dispatching Land. PX4 failsafes and externally selected flight modes retain control.

Standalone navigation, trajectories, and orbit accept native Hold. Vehicle control prestreams a current-position target, confirms Offboard, waits for hold settling, and then begins the requested motion.

The ROS API exposes no mission pause/resume or airborne route replacement. Cancellation ends the ROS action and leaves the route stored on PX4. External Mission mode selection can resume that stored route. A companion restart requires a new explicit ROS goal before any upload or arm operation. A new route requires fresh landed, disarmed state outside Auto Mission and repeats upload, readback, selection, and identity verification. Inspect a stored mission through the ground station with the vehicle disarmed. An operator can retain or clear it while landed and disarmed. Coordinate ground station clearing or replacement with the companion after its ROS action has ended.

Stopping the ROS launch is not a landing command. An uploaded mission can continue after the vehicle-control process exits. Flight-controller parameters and remaining communication links determine the response to companion or link loss. Use the [landing procedure](../setup/LINUX.md#stop-a-flight) before stopping application processes.

The [testing guide](../testing/README.md#coordinate-migration-validation) records current SITL evidence, unresolved failures, and hardware validation limits.
