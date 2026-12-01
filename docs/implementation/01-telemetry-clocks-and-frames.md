# Telemetry, clocks, and frames

## Issue and evidence

`publish_state()` stamps each application message at publication time. It maps expired status to false mode
and arm flags and republishes the last battery value without an age check. The adapter accepts callback
arrival as freshness and updates the local-frame revision from the last sample presented. A delayed sample
can move the estimate or revision backwards. The current geographic position is reconstructed from the
estimator-local position and its geographic reference.
[Adapter](../../src/vehicle_control/src/px4_adapter.cpp#L63) ·
[State publication](../../src/vehicle_control/src/vehicle_control_node.cpp#L821) ·
[Freshness finding](../testing/torture-findings/08-telemetry-freshness-and-validity.md)

Use the harness evidence for application behavior. The November 13 out-of-order case observed stale source
data replacing the estimate. The later reset findings distinguish the navigation code that detects a reset
from trajectories that keep using old local targets.
[Estimator-reset finding](../testing/torture-findings/04-local-estimator-resets.md) ·
[Readiness review](../testing/SINGLE-DRONE-READINESS.md#r7-expose-explicit-health-and-freshness-to-the-executor-p0)

## Implementation

1. Add a coherent adapter snapshot with per-stream observation validity, last accepted reception time,
   source timestamp and optional sample time where PX4 supplies them. Use a local monotonic clock for
   receive expiry and deadlines. Use source chronology for duplicate and out-of-order rejection inside a
   valid connection epoch. Keep the ROS publication header for its documented publication semantics.
2. Define the connection epoch from observable link and source evidence. Specify how the adapter enters an
   unknown state on source restart or ambiguous clock discontinuity and how it establishes a new baseline. A
   single older packet must never reset the epoch. Clear dependent state on epoch change, and require fresh
   advancing evidence before re-admission. Test PX4 restart with the agent still running and agent restart
   with PX4 running. Do not compare remote monotonic clocks across Pi boards.
   [PX4 timestamp handling](https://docs.px4.io/v1.17/en/middleware/uxrce_dds#time-synchronization)
3. Track status, local position, velocity, heading, land detection, geographic position and battery validity
   separately. Accept the measured land detector cadence, including the existing one-second unchanged-state
   period. Turn stale armed, landed, battery and mode into unknown for consumers. Version the application
   contract in the same change as its publishers and consumers. Record the required streams for each action
   phase in collaboration with 02 and 06. For example, geographic readiness depends on an eligible
   geographic estimate, and yaw is required only when a command consumes it.
4. Subscribe to the fused `VehicleGlobalPosition` output with the exact topic and QoS from the pinned build.
   Use its explicit latitude/longitude and altitude validity, AMSL field, and available horizontal and
   vertical uncertainty for geographic admission and fleet reporting. Measure the stream before selecting
   thresholds. Preserve local telemetry for local motion and retain the PX4 projection for mapping into the
   active estimator frame. A change to a geographic input source must preserve fixed compiled destinations
   and the one captured relative start.
   [PX4 global position definition](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/versioned/VehicleGlobalPosition.msg)
   ·
   [PX4 DDS mappings](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/uxrce_dds_client/dds_topics.yaml)
5. Keep one revision for estimator-local target coordinates. Define which reference changes and XY/Z reset
   counters advance it. Treat PX4 heading reset separately and document its effect on retained yaw targets
   while preserving already resolved geographic destinations. Publish the revision and epoch coherently with
   the state used to compute the target. Plan 02 consumes these values at publication. Plan 07 uses ordered
   position samples for progress.
6. Use ROS conventions for stamped geometry and frame identities. Keep a per-aircraft estimator frame and an
   explicit common site anchor. Use `tf2` if runtime consumers need to transform stamped metric poses. Keep
   geodetic conversion in `swarm_geometry`. Evaluate GeographicLib only for separately validated geodetic or
   geoid needs. Its ellipsoid height must be converted when an AMSL contract applies, and its local
   projection must preserve the existing PX4 adapter semantics where used. Use existing ROS diagnostics for
   operator-facing stream health if a new diagnostic publisher is needed.
   [REP-103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst) ·
   [REP-105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst) ·
   [GeographicLib](https://geographiclib.sourceforge.io/doc/library.html)

## Acceptance tests

| Test | Required assertion |
| --- | --- |
| Drop each stream independently while the application header continues advancing | Only the dependent validity expires. Unknown status cannot imply disarmed, and stale battery cannot establish readiness. The land-state control still passes at the observed PX4 cadence |
| Deliver duplicate, out-of-order, delayed transient samples, and a controlled source restart | Old samples never advance progress or move the estimate. A new epoch requires fresh evidence. Advancing samples after a genuine restart restore availability |
| Inject local XY/Z and yaw resets during active motion, idle retained hold, and geographic route execution | The application exposes coherent revision and yaw changes. Stale local targets are withdrawn by 02. Uploaded geographic bytes stay fixed |
| Compare the fused estimate, reported AMSL, and a known site anchor | Frame, units, uncertainty, invalid flags and altitude datum agree with reference inputs. Test distinct local origins on two aircraft and an antimeridian case where supported |
| Exercise simulation pause, time reset, and reconnect | Local deadlines remain bounded. Clock jumps and transport backlog cannot refresh command readiness |

## Repository changes

- Work in `src/vehicle_control/src/px4_adapter.cpp`, `px4_adapter.hpp`, `VehicleState.msg`, and the state
  publisher. Update `mission_execution`, `mission_planner`, `flight_test`, and synthetic publishers that
  construct `VehicleState`. Extend `test_px4_adapter.cpp`, the geometry tests, and the seeing telemetry
  cases. Coordinate the introduction of fields across the plans before changing the interface.
- Update the [coordinate guide](../architecture/COORDINATES.md), [architecture](../architecture/README.md),
  package READMEs and interface field comments. Update shared-origin and GPS examples or their documented
  inputs when required. Label site fixtures and independent test references explicitly.
- Declare added runtime dependencies in the owning manifest and build file. Verify the Jazzy interface
  overlay in the existing Linux, Mac simulation, and Pi build paths. Record the pinned topic names and
  observed QoS. Preserve the XRCE Agent and firmware pins.

## Acceptance evidence

The Linux amd64 evaluation used application revision `0ac71d3513170a53dad0863296471cf20c2d84b0`
and image `drone-swarming:px4-v1.17.0` with ID
`sha256:cc5ca5037f4ad316e67d2c0c6ffac47b4959cdfdf48222d37a1e11a1bbf0003b`.
The image has ROS 2 Jazzy, PX4 `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`,
`px4_msgs` `86d8239e962f6939e05c3737784f60c02fa884db`, Micro XRCE-DDS Agent v2.4.3,
MAVSDK 4.2.0, Gazebo Harmonic 8.15.0, and Ruff 0.17.1.

### Package checks

The build used a read-only source mount, an isolated writable workspace, Fast DDS, ROS domain 83,
and a container with `--network none`. It sourced `/opt/ros/jazzy/setup.bash` and
`/opt/px4_ros2/install/setup.bash`.

```bash
colcon build --symlink-install --executor sequential
source install/setup.bash
colcon test --executor sequential
colcon test-result --verbose
```

Eight packages built under the strict project compiler profile. The test summary reports 156 tests,
zero errors, zero failures, and zero skips. The package tests include the one-second land publishing
cadence, independent XY/Z and heading revisions, two distinct local origins, fixed uploaded geographic
items across estimator resets, and antimeridian projection. Logs are under
`/tmp/droneswarming-o1-validation/final/` in `build.log`, `test.log`, and `test-result.log`.

The earlier `7b805e7` baseline built eight packages and passed 154 tests. Its log is
`/tmp/droneswarming-before-plan-01.4jNQSJ.log`.

### Synthetic telemetry checks

The synthetic PX4 source and application shared a networkless container. Flight commands were disabled
for the new telemetry cases. Run the focused cases with the sourced package overlay.

```bash
python3 tests/seeing_torture/run.py \
    --case test_vehicle_faults.VehicleFaults.test_telemetry_ --output /artifacts/seeing-telemetry
python3 tests/seeing_torture/run.py --case frame_reset --output /artifacts/seeing-frame-reset
```

The five cases passed independent stream expiry, duplicate and out-of-order rejection, paced
re-admission after source clock rollback, fused geographic eligibility and AMSL reporting, and
expiry with paused and reset ROS time. The reports are under
`/tmp/droneswarming-o1-validation/final/seeing-direct/`.

Four real-node frame-reset cases passed navigation, trajectory, orbit, and end-to-end public
trajectory failure propagation. The reports are under
`/tmp/droneswarming-o1-validation/final/seeing-frame-reset/`.

The broader `--case test_telemetry_` run also matched
`test_executor_faults.ExecutorFaults.test_telemetry_loss_during_child_prevents_success`. That case
failed because a held synthetic child returned success after the application's entire state publisher
stopped. The executor lacked continuous child-state supervision. [Plan 06](06-action-recovery-and-shutdown.md)
owns that integration. The failure is recorded under
`/tmp/droneswarming-o1-validation/final/seeing-telemetry/`.

### Headless SITL telemetry

The passive SITL probe ran Gazebo with `vip_windy` and `vip_x500` on an internal-only Docker bridge.
The controller used ROS domain 41, PX4 system ID 1, topic prefix `/fmu`, default 1-second telemetry
expiry, and `enable_flight_commands=false`. The probe started `MicroXRCEAgent udp4 -p 8888`,
`gz sim -r -s /workspace/worlds/vip_windy.sdf`, the pinned PX4 binary with `-d`, and
`ros2 run vehicle_control vehicle_control_node`. PX4 preflight checks and failsafes remained enabled.

| Measurement | Result |
| --- | --- |
| Fused DDS endpoint | `/fmu/out/vehicle_global_position`, best-effort and transient-local |
| Fused receive interval | 19.96 ms median |
| Unchanged land-state receive interval | 0.995–1.019 s |
| Known site anchor | World origin 47.3979710577°, 8.5461637398°, 0 m elevation. Observed estimate 47.3979709814°, 8.5461635470°, 0.196 m AMSL |
| Reported horizontal and vertical uncertainty | 0.153 m and 0.174 m |
| Simulation pause and resume | Readiness expired in 0.905 s. Resume established epoch 2 after epoch 1 |
| Agent restart while PX4 remained running | Readiness expired in 0.992 s. Reconnect established epoch 3 |
| PX4 restart while the Agent remained running | Readiness expired in 0.997 s. Reconnect established epoch 4 |
| Offboard publication | Zero messages across all observed phases |

The executable probe, raw snapshots, and process logs are under
`/tmp/droneswarming-o1-validation/final/sitl/`. The DDS QoS export from the earlier observation run is
`/tmp/droneswarming-o1-validation/sitl-measure/global-qos.log`.

### Queued position observations

The seeing test paused the isolated vehicle-control process while the synthetic PX4 peer published a new
position and frame reset. A separate subscriber observed the publication. The test held those observations
past the 0.3-second receive deadline before resuming the controller and confirmed that the buffered
position could not establish readiness. Five runs passed on the pinned Fast DDS image against controller
source `85ab05d`. An advancing local stream restored readiness in each run.
Evidence is under `run-logs/qualification/queued-position-85ab05d/`.

### Retained hold reset evidence

At `c9cd3a2`, a simulated look-at action produced finite PX4 yaw targets during motion and
released yaw on entering the retained position-only hold. A heading reset advanced the heading
revision while position hold continued with yaw unset. A later combined XY/Z reset advanced
the frame revision, withdrew position targets and Offboard heartbeats, and emitted no recovery
mode command. The same isolated run passed the active frame-reset, lease expiry, delayed position
and native geographic route regressions.
Evidence is under `run-logs/qualification/frame-and-orbit-c9cd3a2/`.

### Outstanding checks

- Run the native Mac simulation, Pi arm64 validation, and supervised props-off link and estimator checks
  before selecting deployed uncertainty limits. [Flight-enabled Linux SITL](05-native-mission-lifecycle.md#flight-enabled-sitl-baseline)
