# GPS solo mission rebuild

Start from `77468b6c8bebfc4613257e7e6ddfcae28b16ecc1` on `codex/gps-solo-rebuild`. This base predates project-level MAVLink and PX4 mission upload. Execute one vehicle's geographic mission with application-owned ROS actions and PX4's ROS 2/DDS Offboard interface. One vehicle application instance retains the planner, executor and controller nodes. Keep stable vehicle identity and namespaced interfaces for future decentralized deployments. Defer peer coordination, synchronized starts and multi-vehicle execution. Package the same single-vehicle application for the Raspberry Pi. [History audit](GPS-SWARM-HISTORY.md) · [Qualification](GPS-SWARM-QUALIFICATION.md) · [Agent handoffs](agents/README.md)

## Baseline execution and replacement

At the selected base, `mission_planner/cli.py` loads the caller's file and sends its content to `ExecuteFlightPlan`. The namespaced executor reserves an operation, captures one valid start snapshot and requests pure translation using `PlanFlight.srv`. `flight_plan.py` bounds JSON and geometry and rejects duplicate keys and nonfinite numbers. `compiler.py` validates version 1 and version 2 assignments and compiles the selected route into mission-start ENU offsets. The executor sequences takeoff, local navigation, optional orbit and landing using ordinary ROS actions. The alternate typed `ExecuteWaypointMission` accepts local offsets. `VehicleState` exposes a geographic local-frame reference and revision. `NavigateTo` takes a local target. The PX4 adapter uses DDS commands and setpoints. [Baseline architecture](../architecture/JSON-FLIGHT-PLANS.md)

Keep file-content loading, explicit assignment, strict parsing, one command owner and application action sequencing. Add typed GPS targets and valid current geography. Extract dependency-free geodesy and selected interface and adapter changes from `fec930a`. Exclude that commit's `FlyMission`, onboard backend and MAVSDK build. The planner emits fixed GPS targets. The executor validates and sequences them. The controller projects each target at the local setpoint boundary. `swarm_coordination` remains a scaffold. The file contract is available to future map editors.

## GeoJSON and Aerostack2

RFC 7946 defines WGS84 longitude then latitude in decimal degrees. The optional third ordinate is height above the WGS84 ellipsoid in meters. A position with additional ordinates has undefined extra semantics. Point features identify action locations. LineStrings describe geographic paths and RFC interpolation can differ from a geodesic. A MultiPoint lacks per-point feature properties. A Polygon is appropriate for site geometry. GeoJSON supplies geometry and feature properties. Mission ordering, vehicle assignment and behavior are application semantics. [RFC 7946 §§3.1, 3.2, 3.3, 4, 6 and 7](https://www.rfc-editor.org/rfc/rfc7946.html)

Use a direct RFC 7946 `FeatureCollection` of two-dimensional `Point` features. Keep the PX4-compatible AMSL height in each feature's `properties.altitude_amsl_m`. Preserve the mission identifier, schema version, site profile and run limit with one collection-level foreign member named `drone_swarming`. A collection foreign member carries document-wide values that otherwise have no collection-level `properties` slot. The feature geometry and every feature remain ordinary GeoJSON. A map can plot the points and may display their properties. A GeoJSON round trip can discard the foreign member or properties. Require mission validation after saving or import. A future editor can derive route lines by sorting the points by vehicle and sequence. Keep derived lines outside the executable collection.

| Aerostack2 reference | Observed behavior and design choice |
| --- | --- |
| Core tag `1.1.3` at `81518c85217bf95a34691263bfc7e766aec295a4` | `as2_python_api/as2_python_api/mission_interpreter/mission.py` defines one `target` string and an ordered `plan` of items with `behavior`, optional `method` defaulting to `__call__`, and `args`. The interpreter selects one active mission ID, constructs a `DroneInterfaceBase` for the mission target, loads modules and dispatches stack items in order. Adopt explicit IDs, typed parameters and ordered steps. Use a fixed enum and typed action dispatch. [Release](https://github.com/aerostack2/aerostack2/releases/tag/1.1.3), [mission model](https://github.com/aerostack2/aerostack2/blob/81518c85217bf95a34691263bfc7e766aec295a4/as2_python_api/as2_python_api/mission_interpreter/mission.py), [interpreter](https://github.com/aerostack2/aerostack2/blob/81518c85217bf95a34691263bfc7e766aec295a4/as2_python_api/as2_python_api/mission_interpreter/mission_interpreter.py) |
| ROS adapter and status | The adapter receives namespaced `mission_update` commands, including load, start, pause, resume and stop, and publishes `mission_status` as JSON. Status carries current behavior feedback and pending/done counts. The inspected interpreter breaks on rejected or unavailable behaviors and logs returns without checking their success values. Use correlated ROS results and observed arrival, with an explicit failure reason and recovery outcome. [1.1.3 ROS adapter](https://github.com/aerostack2/aerostack2/blob/81518c85217bf95a34691263bfc7e766aec295a4/as2_python_api/as2_python_api/mission_interpreter/ros2_adapter.py), [official concepts](https://aerostack2.org/docs/concepts/missions) |
| Simulator project `09eb7aa1441c3f6a94f19b68b0af418531be3621` | `mission_interpreter.py` embeds a single target JSON plan with takeoff height/speed, local `go_to` positions/speed/yaw mode and land speed. It arms and enters Offboard in Python before starting the interpreter. The example calls `start_mission(0, 0)`, which matches the two-argument signature at core `main` snapshot `1ef258b430351c4edda2433d504faf07c74fa8fb`. Tag `1.1.3` uses `start_mission(mid)`. The simulator project's Pixi workspace identifies itself as `1.1.4` and references core `main`. [Pinned interpreter example](https://github.com/aerostack2/project_as2_multirotor_simulator/blob/09eb7aa1441c3f6a94f19b68b0af418531be3621/mission_interpreter.py), [core snapshot](https://github.com/aerostack2/aerostack2/blob/1ef258b430351c4edda2433d504faf07c74fa8fb/as2_python_api/as2_python_api/mission_interpreter/mission_interpreter.py), [workspace version](https://github.com/aerostack2/project_as2_multirotor_simulator/blob/09eb7aa1441c3f6a94f19b68b0af418531be3621/pixi.toml) |
| GPS example | `mission_gps.py` uses one `DroneInterfaceGPS` and calls GPS behaviors with `[latitude, longitude, altitude]` and speed. It checks navigation results before advancing. The GPS module documents altitude in meters. Use the RFC coordinate order and an explicit project altitude datum. [Pinned GPS example](https://github.com/aerostack2/project_as2_multirotor_simulator/blob/09eb7aa1441c3f6a94f19b68b0af418531be3621/mission_gps.py), [1.1.3 GPS module](https://github.com/aerostack2/aerostack2/blob/81518c85217bf95a34691263bfc7e766aec295a4/as2_python_api/as2_python_api/modules/go_to_gps_module.py) |
| Multi-drone example and behavior trees | `mission_swarm.py` creates one `Dancer` per namespace, starts behaviors without blocking per drone and polls for all behaviors to become idle before advancing. This program implements the barrier. The JSON model has one target and lacks a fleet barrier, a wait deadline and a typed fleet failure policy. Behavior trees express events and reactivity through `WaitForEvent`, `WaitForAlert` and tree control nodes. Adopt explicit local action outcomes now. Fleet admission and cross-vehicle sequencing remain future work. [Pinned swarm example](https://github.com/aerostack2/project_as2_multirotor_simulator/blob/09eb7aa1441c3f6a94f19b68b0af418531be3621/mission_swarm.py), [behavior tree tutorial](https://aerostack2.org/docs/tutorials/behavior-tree-mission) |

Use DroneSwarming-defined messages, validation and runtime. Aerostack2 contributes conventions for named behaviors, action results and composition.

## Mission file contract

| Object | Required fields and validation |
| --- | --- |
| Collection | `type: "FeatureCollection"`, `drone_swarming`, and `features`. Version 1 accepts exactly those root fields. Use UTF-8, at most 65,536 bytes, at most 16 nested containers, 1 to 64 distinct vehicle IDs, at most 256 steps per vehicle and at most 1,024 features per document. The byte limit applies independently. Reject duplicate object keys, non-JSON numbers, booleans where numbers are required, and unknown fields or versions. |
| `drone_swarming` | `schema_version: 1`, `mission_id`, `site_profile`, and `mission_timeout_sec`. IDs match `[A-Za-z][A-Za-z0-9_-]{0,63}`. Execution requires a match to the installed, versioned profile. Mission timeout is finite and positive and bounded by the site cap and a hard 3,600-second guard. |
| Feature | `type: "Feature"`, globally unique string `id`, `geometry` and `properties`. Geometry is exactly one nonempty two-dimensional Point with finite `[longitude_deg, latitude_deg]`, longitude in `[-180, 180]` and latitude in `[-90, 90]`. The first release uses commissioned sites inside a single local operating area. Reject out-of-site points and legs, including unintended coordinate flips that still parse. |
| Properties | `vehicle_id`, integer `sequence`, `action`, `altitude_amsl_m` and `timeout_sec`. IDs follow the collection rule. Sort by `sequence` within each ID. Sequences start at 1 and are contiguous and unique. Feature-array order has no execution meaning. Every executed file contains exactly one assigned ID matching the local configured vehicle. Schema-only validation accepts future documents with several explicit assignments. Reject multi-vehicle dispatch with `MULTI_VEHICLE_UNSUPPORTED`. |
| Coordinates and heights | WGS84 geographic degrees with explicit AMSL meters, positive up. Each site binds the AMSL datum used for its pad survey and PX4 reference. Check their agreement at admission, plus declared pad elevation and terrain clearance. Require labeled source datums for imports and convert ellipsoid or above-home values before producing AMSL values. Authoring owns altitude provenance. A mislabeled value can pass numerical range checks. Keep adequate coordinate precision for the profile's tolerances. |
| Timing | Each step has a finite positive `timeout_sec` bounded by its action and site caps. Hold duration is positive and fits within its step deadline after acquisition and settling. Each route's summed step budgets must fit the mission timeout. Admission and recovery have their own bounded budgets. |

### Actions and validation

| Action | Geographic target and parameters | Completion evidence |
| --- | --- | --- |
| `takeoff` | First and unique per vehicle. Point is the assigned pad's horizontal position. AMSL is the climb target. Require current horizontal position and ground height within profile tolerances and a clear climb volume. | Fresh airborne state, measured altitude and position within tolerance at settled speed. |
| `goto` | At least one per vehicle. Point and AMSL specify a fixed destination. Move within the commissioned speed, acceleration and position envelope. | Matched child success and advancing position/velocity samples continuously inside the arrival and settling thresholds. |
| `hold` | Optional. Point and AMSL equal the preceding reached airborne target. Extra required property `duration_sec`. Start timing after confirmed settling. | Measured position remains inside tolerance with fresh observations for the duration. A stale or out-of-tolerance observation invalidates the dwell. |
| `land` | Last and unique. Point and AMSL name the commissioned touchdown zone and its ground elevation. Require the previous settled airborne step to be above the zone. Recheck position and landing authority before requesting descent. | Fresh landed, disarmed and outside-Offboard state plus observed touchdown inside the allowed zone. |

Validate the complete plan before issuing a flight command. Require one allowed volume and landing/recovery area per vehicle, including its takeoff/landing columns. Check segments, planned motion bounds and reserved recovery footprints against those volumes. Use conservative margins for navigation error, braking distance and vehicle size. Use the local vehicle's commissioned volume for execution. The schema can describe other assignments for future independent deployments. Reject finite but impossible cases before any arm or setpoint. Compute a lower travel-time bound using the per-axis distance, maximum speed and acceleration for settled endpoints. For one axis with distance `d`, acceleration cap `a` and speed cap `v`, use `2 sqrt(d/a)` up to `v²/a` and `d/v + v/a` above it. Use the greater horizontal or vertical time plus settling and command margins as the minimum budget. Validate the approved recovery and stage limits separately. Profile limits, detailed containment and steady-clock conversion require validation at the point of use.

### Complete solo flight example

Use `vip_windy_solo_v1` from the [qualification plan](GPS-SWARM-QUALIFICATION.md). The pad elevation is 0 m AMSL in the simulator fixture. `uav_1` climbs to 3 m, flies about 6.7 m north, holds for five seconds, returns above its pad and lands.

```json
{
  "type": "FeatureCollection",
  "drone_swarming": {
    "schema_version": 1,
    "mission_id": "solo_lane_smoke",
    "site_profile": "vip_windy_solo_v1",
    "mission_timeout_sec": 150
  },
  "features": [
    {
      "type": "Feature",
      "id": "solo_takeoff",
      "geometry": {
        "type": "Point",
        "coordinates": [8.546, 47.39795]
      },
      "properties": {
        "vehicle_id": "uav_1",
        "sequence": 1,
        "action": "takeoff",
        "altitude_amsl_m": 3,
        "timeout_sec": 30
      }
    },
    {
      "type": "Feature",
      "id": "solo_north",
      "geometry": {
        "type": "Point",
        "coordinates": [8.546, 47.39801]
      },
      "properties": {
        "vehicle_id": "uav_1",
        "sequence": 2,
        "action": "goto",
        "altitude_amsl_m": 3,
        "timeout_sec": 20
      }
    },
    {
      "type": "Feature",
      "id": "solo_hold",
      "geometry": {
        "type": "Point",
        "coordinates": [8.546, 47.39801]
      },
      "properties": {
        "vehicle_id": "uav_1",
        "sequence": 3,
        "action": "hold",
        "altitude_amsl_m": 3,
        "timeout_sec": 10,
        "duration_sec": 5
      }
    },
    {
      "type": "Feature",
      "id": "solo_return",
      "geometry": {
        "type": "Point",
        "coordinates": [8.546, 47.39795]
      },
      "properties": {
        "vehicle_id": "uav_1",
        "sequence": 4,
        "action": "goto",
        "altitude_amsl_m": 3,
        "timeout_sec": 20
      }
    },
    {
      "type": "Feature",
      "id": "solo_land",
      "geometry": {
        "type": "Point",
        "coordinates": [8.546, 47.39795]
      },
      "properties": {
        "vehicle_id": "uav_1",
        "sequence": 5,
        "action": "land",
        "altitude_amsl_m": 0,
        "timeout_sec": 30
      }
    }
  ]
}
```

### Future two-vehicle example

This example specifies two independent assignments for later decentralized operation. Each vehicle would own its own route and progress. `vip_windy_dual_v1` places the two lanes about 24 m apart with separate pads. Use this as a schema and editor fixture. The solo executable must reject it before flight admission.

```json
{
  "type": "FeatureCollection",
  "drone_swarming": {
    "schema_version": 1,
    "mission_id": "future_dual_lanes",
    "site_profile": "vip_windy_dual_v1",
    "mission_timeout_sec": 150
  },
  "features": [
    {
      "type": "Feature", "id": "west_takeoff",
      "geometry": {"type": "Point", "coordinates": [8.546000, 47.397950]},
      "properties": {"vehicle_id": "uav_1", "sequence": 1, "action": "takeoff", "altitude_amsl_m": 3, "timeout_sec": 30}
    },
    {
      "type": "Feature", "id": "west_north",
      "geometry": {"type": "Point", "coordinates": [8.546000, 47.398010]},
      "properties": {"vehicle_id": "uav_1", "sequence": 2, "action": "goto", "altitude_amsl_m": 3, "timeout_sec": 20}
    },
    {
      "type": "Feature", "id": "west_hold",
      "geometry": {"type": "Point", "coordinates": [8.546000, 47.398010]},
      "properties": {"vehicle_id": "uav_1", "sequence": 3, "action": "hold", "altitude_amsl_m": 3, "timeout_sec": 10, "duration_sec": 5}
    },
    {
      "type": "Feature", "id": "west_return",
      "geometry": {"type": "Point", "coordinates": [8.546000, 47.397950]},
      "properties": {"vehicle_id": "uav_1", "sequence": 4, "action": "goto", "altitude_amsl_m": 3, "timeout_sec": 20}
    },
    {
      "type": "Feature", "id": "west_land",
      "geometry": {"type": "Point", "coordinates": [8.546000, 47.397950]},
      "properties": {"vehicle_id": "uav_1", "sequence": 5, "action": "land", "altitude_amsl_m": 0, "timeout_sec": 30}
    },
    {
      "type": "Feature", "id": "east_takeoff",
      "geometry": {"type": "Point", "coordinates": [8.546320, 47.397950]},
      "properties": {"vehicle_id": "uav_2", "sequence": 1, "action": "takeoff", "altitude_amsl_m": 3, "timeout_sec": 30}
    },
    {
      "type": "Feature", "id": "east_north",
      "geometry": {"type": "Point", "coordinates": [8.546320, 47.398010]},
      "properties": {"vehicle_id": "uav_2", "sequence": 2, "action": "goto", "altitude_amsl_m": 3, "timeout_sec": 20}
    },
    {
      "type": "Feature", "id": "east_return",
      "geometry": {"type": "Point", "coordinates": [8.546320, 47.397950]},
      "properties": {"vehicle_id": "uav_2", "sequence": 3, "action": "goto", "altitude_amsl_m": 3, "timeout_sec": 20}
    },
    {
      "type": "Feature", "id": "east_land",
      "geometry": {"type": "Point", "coordinates": [8.546320, 47.397950]},
      "properties": {"vehicle_id": "uav_2", "sequence": 4, "action": "land", "altitude_amsl_m": 0, "timeout_sec": 30}
    }
  ]
}
```

### Legacy files and optional relative command

Provide an explicit offline conversion command that emits GeoJSON, validates the generated plan, and reports unmapped behaviors. Version 2 `wgs84` files use latitude first and a route-level AMSL altitude. Swap the horizontal order, expand altitude per waypoint, and derive takeoff and landing targets using a commissioned pad. Preserve every assignment only when each has a valid separate operating volume. Version 2 `shared_enu` files supply a geographic anchor. Expand geometry in its metric planning frame, then write geographic points. Version 1 `local_enu` requires an explicit legacy estimator origin and start height. Version 2 `relative_enu` and `relative_body` require a supplied start pose for each assignment and a timestamped valid heading for body-relative input. Save the resolved positions in the output file. Expand legacy lawnmower geometry offline and retain its attribution. Report remaining native ROI, orbit, and timed-trajectory semantics as unmapped and require operator review before producing an executable substitute. Add an explicit approach waypoint before land where required. Keep a compatibility wrapper for an existing typed caller only if it can produce the same validated geographic contract.

An optional single-vehicle `forward` command belongs at the command ingress. Capture one coherent current WGS84/AMSL position and one valid true-north heading from the same vehicle and source epoch. For ROS yaw `ψ` counterclockwise from east, compute the true bearing clockwise from north as `90° − ψ` after converting units. Resolve a 5 m horizontal displacement along that bearing at unchanged AMSL using the shared geographic direct projection within the site envelope. For the baseline spherical implementation the equivalent input is east `5 cos ψ`, north `5 sin ψ`. Freeze the resulting GPS target and send the ordinary geographic navigation command. Use profile age and skew bounds for position and heading, and reject missing, stale, invalid, mismatched or out-of-envelope inputs. Define positive forward in the gravity-level horizontal plane. Test east, north, longitude wrap at the projection level and heading changes after goal acceptance. A saved plan contains the resulting geographic target.

## Execution and command authority

| Owner | Contract |
| --- | --- |
| `mission_planner` | Validate the entire solo route against the configured site and operating profile. Return typed geographic steps through `PlanFlight.srv`. Reuse the parser offline for legacy migration and schema validation. Reject multi-vehicle files when planning for execution. |
| `mission_execution` | Expose the existing namespaced `ExecuteFlightPlan` action. Bind its run to one configured vehicle ID and profile. Check landed/disarmed readiness. Validate the planner reply and execute one geographic child at a time. Correlate every goal and result to the active run and step. Keep reservations while a child outcome is unknown. |
| `vehicle_control` | Own flight enable, DDS identity, authority, telemetry screening, setpoint pacing, geographic-to-estimator projection and observed arm, mode and land transitions. Withdraw old local setpoints at a frame reset. Reproject the fixed geographic goal only when the new reference and position pass freshness and continuity checks. Abort if the controller cannot reestablish valid authority and position within the stage budget. |
| PX4 | Own preflight, estimation, stabilization, landing and failsafes. The application revokes its output on observed pilot or firmware takeover. |

The shared interface commit adds `GeographicPosition.msg` with float64 WGS84 latitude and longitude and explicit `altitude_amsl_m`. Add validity-gated current geography to `VehicleState`. Define a typed geographic step message with feature ID, sequence, action enum, target, timeout and hold duration. `PlanFlight` returns typed steps, validation status and stable reason codes. `ExecuteFlightPlan` sends document contents and returns per-vehicle run and step IDs, completion count, outcome and recovery state. Extend `Takeoff`, `NavigateTo` and `Land` with an explicit geographic target discriminator and add a geographic hold interface. Keep the shared contract commit buildable with the baseline callers by making the initial interface changes additive. Default fields preserve standalone inputs. The interface commit fixes field names, units, endpoint names, compatibility defaults and ownership before separate worktrees consume them.

Admit only one matching document and one configured vehicle. Use one steady deadline for normal stages and bound planner and child waits by the remaining budget. Track source epochs, advancing sample time and local monotonic receive age. Reject stale, reordered and previous-epoch samples. Keep idle startup passive. During authorized Offboard control use the baseline 20 Hz proof-of-life target and prestream for more than one second. Pace setpoints inside the commissioned envelope. [PX4 v1.17 Offboard](https://docs.px4.io/v1.17/en/flight_modes/offboard)

On stale telemetry, missed waypoint, timeout or cancellation, stop dispatching later normal steps. Cancel or drain the active child. Report the affected step, confirmed completion count and recovery outcome. With fresh position and authority, confirm settled hold and use the approved recovery area or guarded landing. Bound recovery independently so a mission deadline cannot consume its time. On controller link loss or pilot takeover, revoke application command output and verify PX4 recovery independently when possible. Otherwise report it as unconfirmed. A restart beside an airborne controller stays passive. A stale reply, retry or callback cannot start or complete another run.

Stable vehicle, run and step IDs and local status support future decentralized callers. Keep peer traffic, shared flight authority, synchronization, fleet leases, reassignment and aggregate results out of this release.

## Preserve the pre-upload boundary

1. Keep the baseline ROS 2/DDS transport and application action sequence. Extract the applicable geographic position, geodesy and adapter changes from `fec930a` by path. Keep compiled destinations independent of PX4 message types.
2. Exclude `FlyMission.action`, the onboard mission backend, MAVSDK and all MAVLink clients from `src/`, the development container, Compose, Pi build and startup, and qualification scripts. Verify application-owned waypoint progress. The application never sends a PX4 Mission mode or transfer request.
3. Preserve PX4 target system ID, DDS topic prefix and flight enable at the adapter. Correct the legacy MAVLink label in the launch argument. The stock PX4 firmware may include upstream MAVLink modules. Use a SITL startup profile with its MAVLink link instances disabled and no GCS heartbeat. Verify the resulting transport by inspecting active links and traffic. Use DDS and simulator-native observations and preserve PX4 preflight checks, failsafes and operator takeover.
4. Build a clean overlay and audit interface registration, manifests, CMake link inputs, dynamic dependencies, launch arguments and observed flight modes.

## Raspberry Pi container

Use a dedicated `deploy/pi/Dockerfile` for `linux/arm64` on 64-bit Ubuntu 24.04 with ROS 2 Jazzy. Use the Docker Pi branch's Ubuntu base pinned at `sha256:261d8cb462e9e7dba34577fd5e443220b1d9cc650157958bbab4523a5c5124e2` and its checksum-verified Noble ROS apt-source package 1.3.0, subject to arm64 resolution at build time. Pin runtime packages with the approved apt inputs and record the resolved package manifest. Build `px4_msgs` at v1.17.0 and verify source revision `86d8239e962f6939e05c3737784f60c02fa884db`. Build from the checked-out application commit and retain compiler, builder base digest and build dependency metadata. Reuse the Docker Pi branch's sequential Release build, and use normal colcon installs with `-DBUILD_TESTING=OFF`. Move test dependency discovery behind `BUILD_TESTING` where needed.

- Builder inputs are the pinned ROS development packages, ament and ROS interface generators, C/C++ compiler, CMake, colcon and its shell/package-selection extensions, Git for the pinned `px4_msgs` overlay, and the project `src/` tree.
- Build `px4_msgs` first and then the dependency closure through `drone_bringup`. The runtime contains their install trees and ROS launcher, RMW, client libraries, geometry/std messages and type support from the manifest-derived runtime dependency closure. PX4 message types support the ROS adapter. The XRCE-DDS bridge stays external to the Pi image.
- Use a non-root runtime. The entrypoint sources `/opt/ros/jazzy/setup.bash`, the PX4 message overlay and the application overlay, then execs `ros2 launch drone_bringup single_vehicle.launch.py enable_flight_commands:=false`. Allow namespace, vehicle ID and DDS topic prefix configuration for late integration. Start idle with no mission, no hardware mounts and no network/firewall provisioning. One launch hosts the three application nodes for one vehicle.
- Exclude MAVSDK, Gazebo, PX4 firmware tools, GCS, build tools, torture tests, HITL, the Pi supervisor and its host hotspot/firewall setup from runtime. Keep flight-controller serial commissioning and onboard XRCE-DDS integration in a later hardware plan. Ethernet with UDP micro XRCE-DDS is a candidate for supported flight controllers. [PX4 v1.17 XRCE-DDS](https://docs.px4.io/v1.17/en/middleware/uxrce_dds)

The proposed application manifests close over `drone_bringup`, `mission_planner`, `mission_execution`, `vehicle_control`, `swarm_interfaces`, `swarm_geometry` and `px4_msgs`, plus their ROS dependencies. Declare the `ros2launch` runtime requirement for the container entrypoint. The pinned `px4_msgs` manifest uses ROS interface generation and runtime packages. Keep the baseline's ROS and PX4 DDS dependency closure. Exclude the later MAVSDK link and `OnboardMission` instantiation. The existing Pi image is evidence for packaging techniques. The proposed image still requires build and linkage verification. [Pinned PX4 message manifest](https://github.com/PX4/px4_msgs/blob/86d8239e962f6939e05c3737784f60c02fa884db/package.xml)

The proposed builder/startup checks run outside the Dockerfile and outside normal entrypoint execution.

```bash
docker buildx build --platform linux/arm64 --load \
  -f deploy/pi/Dockerfile -t drone-swarming-pi:local .
docker image inspect --format '{{.Os}}/{{.Architecture}}' drone-swarming-pi:local
docker run -d --init --network none --name drone-pi-smoke drone-swarming-pi:local
docker logs drone-pi-smoke
docker stop -t 15 drone-pi-smoke
docker inspect --format '{{.State.ExitCode}}' drone-pi-smoke
docker rm drone-pi-smoke
```

On an arm64 runner, require the expected architecture, all three launch nodes running with flight disabled, no required telemetry or external application connection, and clean SIGTERM shutdown. Check live nodes or startup logs before stopping. Verify no mission command or Offboard publications during an observation window, including with a synthetic ROS peer in a separate integration check. Audit the base, image layers, installed packages and dependency closure of application ELF binaries and libraries for MAVSDK/MAVLink and unresolved shared libraries. Audit the entrypoint and runtime configuration for the same dependencies and record image size, digest and startup evidence. Prefer a native Pi smoke run for release evidence. Cross-build or emulation establishes packaging compatibility only.

## Implementation phases

| Phase | Owners and prerequisites | Deliverable and verification |
| --- | --- | --- |
| 0. Common interfaces | Integration lead owns `src/swarm_interfaces`, shared geodesy and fixture/profile files. | Land one reviewed contract commit with exact ROS fields, compatibility defaults, a solo plan, a future dual fixture and the rejection corpus. Build interfaces and test the shared geographic primitives. |
| 1. Parallel work | Planner, executor, vehicle control, test qualification and Pi packaging start from the same contract in separate worktrees. Pi scaffolding and harness extraction can begin before the gate. | Compile a solo GPS route, run the executor against fake children, qualify adapter authority and geographic conversion in isolation, migrate tests to the shared fixtures, and prepare the runtime image. [Agent handoffs](agents/README.md) |
| 2. Integrate the single-vehicle path | Merge planner and control, then executor, qualification and Pi packaging. Use one interface revision and combined workspace. | The normal file client submits the solo plan to one executor. Run `colcon build --symlink-install`, `colcon test` and `colcon test-result --verbose`. Verify direct submission of the two-vehicle file fails before dispatch. |
| 3. Qualify flight and packaging | Combined runtime in the clean simulation environment. Arm64 runner for Pi smoke. | Run [solo SITL cases](GPS-SWARM-QUALIFICATION.md) with no active MAVLink link. Verify observed route, authority, landing and recovery. Audit Pi image architecture, runtime dependency closure, passive startup and shutdown. Keep tests out of image build and startup. |
| 4. Document outcomes | Complete scoped package, SITL and image evidence. | Update the root and package docs for the implemented contracts. Record exact refs, observed outcomes, and outstanding hardware and transport commissioning. |

## Open decisions and required evidence

| Decision | Evidence required |
| --- | --- |
| Vertical datum and landing zone | Compare the simulated pad and PX4 reference, and validate height and touchdown conversion against independent Gazebo truth. Commission the hardware datum separately. |
| Motion and telemetry limits | Measure speed, acceleration, braking, drift and data age with calm and windy profiles. Freeze scenario values before final scoring. |
| DDS-only preflight and recovery | Observe passive startup, Offboard execution, landed/disarmed completion and firmware fallback with the GCS path absent. Resolve any GCS-dependent firmware profile without bypassing preflight or failsafes. |
| Legacy callers and optional forward command | Inventory typed waypoint, orbit and local navigation callers. Confirm compatibility needs and verify equivalence. Add optional forward ingress only if live use and its input contract are confirmed. |
| Pi and eventual decentralized operation | Record arm64 startup, resource use, dependency closure and shutdown. Treat later Ethernet XRCE-DDS commissioning and multi-vehicle authority, separation and recovery as separate work. |
