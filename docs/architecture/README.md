# Application architecture

The application targets ROS 2 Jazzy and PX4 v1.17.0. The [root guide](../../README.md#simulation-flight-procedure) provides the simulation commands. [Package guides](../../README.md#architecture) describe individual APIs.

## Nodes and command ownership

`drone_bringup` launches three nodes: `mission_execution`, `mission_planner`, and `vehicle_control`. PX4, Gazebo, the DDS agent, and QGroundControl run separately.

```mermaid
flowchart LR
    Caller[Mission caller or flight test] -->|Public action| Executor[mission_execution]
    Executor -->|JSON planning service| Planner[mission_planner]
    Planner -->|Typed route| Executor
    Executor -->|Internal action| Control[vehicle_control]
    Control -->|VehicleState| Executor
    Executor <-->|Local Offboard supervision| Control
    Control <-->|DDS telemetry and commands| PX4[PX4]
    Control <-->|MAVLink upload, readback, and plan progress| PX4
```

`mission_execution` validates intent, captures mission state, admits one ordinary command, and dispatches child actions. An explicit landing request interrupts ordinary work and waits for the child to terminate before dispatching landing. An unknown child outcome blocks further dispatch.

`mission_planner` parses JSON, selects the configured vehicle assignment, generates route geometry, and returns application instructions. Its planning service issues no flight commands.

`vehicle_control` owns PX4 message types, frame conversion, telemetry freshness checks, mode transitions, MAVLink mission upload, and internal action execution. `flight_test` submits public actions and reads application telemetry for independent measurements.

The PX4 adapter uses volatile DDS command and acknowledgment topics by default. Its optional
asynchronous `VehicleCommand` service transport is selected at startup. Each bounded exchange
belongs to the admitted operation and PX4 connection epoch. Independently published post-send status
confirms a physical transition. The controller ends ambiguous exchanges without retransmitting the command.
[PX4 command acknowledgments](../../src/vehicle_control/README.md#px4-command-acknowledgments)

Internal endpoint names express application ownership. They do not enforce access control against other ROS participants.

## ROS communication concepts

| Mechanism | Use in this repository | Caller-visible behavior |
| --- | --- | --- |
| Action | `execute_waypoint_mission`, `mission_execution/navigate_to`, and other flight operations | Goal acceptance, progress feedback, cancellation, and a terminal result |
| Service | `mission_planner/plan_flight` | One planning request and response, with no flight side effects |
| Topic | `vehicle_state` and PX4 telemetry | A stream of typed state samples; receiving a sample does not request a maneuver |

Action results and state topics travel independently. An action result can arrive before the state subscriber observes the resulting mode or touchdown. Callers that require a terminal vehicle state wait for fresh telemetry as well as the result.

Long-running operations execute on worker threads. ROS callbacks continue to process telemetry, cancellation, and child-action responses during execution.

## Flight modes and execution

The public and internal flight action servers default to disabled. Their startup-only `native` capability profile allows uploaded PX4 missions and native Land when enabled. A commissioned, nonzero `native_takeoff_altitude_m` adds standalone PX4 Takeoff with a terminal native Hold check. The `offboard_simulation` profile adds experimental standalone takeoff, navigation, trajectory, and orbit for controlled simulation.

| Operation | Flight-controller behavior | Application work during execution |
| --- | --- | --- |
| Waypoint or JSON route | Stored PX4 mission with Takeoff, waypoints, and ordinary Land | Monitor progress and state; handle cancellation |
| Standalone Takeoff | Native PX4 Takeoff and Hold when commissioned, or Offboard in the simulation profile | Verify the configured relative height and terminal authority |
| NavigateTo | Offboard position control in the simulation profile | Publish setpoints and monitor completion |
| FollowTrajectory | Offboard timed position and optional yaw setpoints | Interpolate the requested schedule and check the final target |
| OrbitPoint | Native PX4 `DO_ORBIT` | Count measured revolutions, check requested heading, and restore Offboard hold |
| Standalone Land | Native PX4 Auto Land | Confirm touchdown, disarming, and Auto Loiter |

Native missions and landing use no application Offboard stream. Local operations require admitted authority, fresh phase-specific telemetry, an intact connection epoch and frame, and a valid target. The stream defaults to 20 Hz. Native mission cancellation confirms Hold. Local cancellation can retain a confirmed Offboard hold while the same executor session renews its lease. A private local socket binds authorization to the exact internal goal UUID. Its receiver-local lease expires after 500 milliseconds without renewal. [Onboard missions](PX4-ONBOARD-MISSIONS.md) documents the changed acceptance and interruption contracts.

## Coordinates and vehicle identity

Compiled mission destinations use WGS84 latitude/longitude and AMSL altitude. Metric planning uses ENU. Relative ENU and body-frame inputs resolve once from a captured geographic start and optional captured heading. Local telemetry, trajectories, and orbit execution use `local_enu` in meters: X east, Y north, Z up. PX4 local positions use NED: X north, Y east, Z down. The adapter maps `(east, north, up)` to `(north, east, down)` at the PX4 boundary.

All relative mission waypoints use one captured starting position. Earlier waypoints do not change that origin. Standalone NavigateTo accepts WGS84/AMSL targets, relative ENU offsets, forward/left/up offsets at captured yaw, and legacy absolute local ENU targets. The [coordinate guide](COORDINATES.md) provides commands and the research basis.

`VehicleState.header.stamp` records ROS publication time. The frame ID is `<aircraft namespace>/local_enu`, with `local_enu` for a root node. The PX4 adapter evaluates per-stream expiry on the local steady clock. `status_valid` gates mode, arm and failsafe flags, and `land_state_valid` gates touchdown. Fused geographic position has its own validity and AMSL uncertainty fields. Position, status and the fused estimate expire after 1 second by default. Land and battery allow at least 2 seconds.

`connection_epoch` identifies a process-local PX4 connection. Local position and heading revisions identify their respective estimator resets. The geographic reference places the local origin in latitude, longitude, and AMSL altitude. The planner and executor preserve geographic mission destinations through local resets. An orbit center is projected at handoff and then depends on that local reference. [Telemetry streams and epochs](../../src/vehicle_control/README.md#telemetry-streams-and-epochs)

| Setting | Purpose | Root-launch default |
| --- | --- | --- |
| `namespace` | Prefix application node and endpoint names | Empty |
| `vehicle_id` | Select a JSON fleet assignment | `uav_1`, or the namespace with slashes replaced by underscores |
| `px4_topic_prefix` | Select PX4 DDS topics | `/fmu` |
| `px4_command_transport` | Select PX4 command topic or service at startup | `topic` |
| `px4_system_id` | Address the flight controller and match MAVLink discovery | `1` |
| `enable_flight_commands` | Enable public and internal flight admission | `false` |
| `flight_capability_profile` | Select available flight operations | `native` |
| `local_supervisor_socket` | Authenticate opt-in Offboard operation claims | Empty |
| `native_takeoff_altitude_m` | Commission one native standalone takeoff height | `0.0`, disabled |
| `require_explicit_landing` | Require a fixed recovery destination for a stored route | `false`, required in the fleet profile |
| `mission_connection_url` | Connect the mission protocol client | `udpin://0.0.0.0:14540` |

These settings are independent. A ROS namespace configures neither the PX4 DDS namespace nor a MAVLink destination. Multiple vehicles require matching identities and separate mission endpoints. The [JSON flow](JSON-FLIGHT-PLANS.md) explains relative, shared-origin, and geographic assignments.

The [fleet observation launch](../../src/drone_bringup/README.md#fleet-observation-launch) reads these settings from a validated manifest. Each manifest row also records the airframe ID, XRCE client key, and capability profile. Fleet flight admission requires matching DDS and MAVLink controller identity and an explicit landing position for stored routes. The launcher uses localhost discovery and defaults to flight commands disabled.

## Supported scope

Single-vehicle waypoint execution and individual flight operations are implemented. JSON version 2 supports explicit per-vehicle assignments. Two-namespace ROS tests cover assignment selection with simulated action backends.

`swarm_coordination` exchanges direct ROS observations between configured namespaces and validates
fixed-sector reservations. Each receiver expires reports locally. All phase volumes remain reserved
across partition, session changes, and reported completion. Flight admission, multi-aircraft flight,
and independent physical session verification require further qualification.
[Peer and coordination package](../../src/swarm_coordination/README.md)

## Architecture diagram

[`current-system.dot`](current-system.dot) includes the application nodes, simulation processes, and communication paths. Install Graphviz and GNU Make, then run from the repository root:

```bash
make diagrams
```

The command generates SVG and PNG files under `docs/architecture/generated/`. Generated files are ignored by Git. `make clean-diagrams` removes them.
