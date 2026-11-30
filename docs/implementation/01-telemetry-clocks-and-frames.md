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
