# Mission preflight, numeric encoding, and deadlines

## Issue and evidence

The raw mission path can dispatch a valid native prefix before checking an invalid orbit tail. Planner and
controller receive orbit settings that the executor does not receive. Legacy `local_enu` navigation bypasses
the geographic route's metric limits. Finite double coordinates can exceed PX4 float fields, and small
positive planner values can round to ROS float32 zero, which some goal fields interpret as a default.
November 13 UBSan traced an oversized navigation timeout to a float-to-integer duration conversion in older
code. The current navigation path caps the timeout. Standalone public orbit still accepts a larger value
than the controller. Treat the blind 121 meter takeoff probe as a contract question for standalone takeoff.
[Preflight finding](../testing/torture-findings/09-whole-mission-preflight.md) ·
[Local envelope finding](../testing/torture-findings/15-local-navigation-envelope.md) ·
[Numeric conversions](../testing/torture-findings/16-numeric-conversion-boundaries.md) ·
[Deadline evidence](../testing/torture-findings/18-action-deadline-overflow.md)

## Implementation

1. Define a typed effective limit configuration and document one table of units, default values, hard
   bounds, zero sentinels, consuming layers, and the phase in which each is enforced. Pass the same
   operational limits and capabilities to the planner, executor, and controller through ROS launch
   parameters. Share C++ geometry or validation only when both callers enforce the same contract. Use
   cross-language fixtures for the Python/C++ agreement. Keep the controller's defensive checks for direct
   calls and keep encoding limits at the transport boundary.
2. Resolve version 1 and 2 JSON or typed action inputs into a single immutable geographic route at the
   captured start. Use the same preflight path for planner responses and typed missions. Preserve fixed
   WGS84/AMSL destinations, the documented relative axes, positive climb and the expected waypoint count.
   Validate every requested stage and capability before creating a flight child or starting upload. Cover
   the ROI coordinate, takeoff, route legs, orbit approach and swept radius, explicit landing destination,
   applicable site containment, and duration budget. Precompute only geometry that does not depend on live
   telemetry. Recheck the aircraft's position, PX4 authority, frame, and relevant bounds at the actual
   handoff.
3. Define what each bound protects. Use an approved site envelope for flight and recovery, and the supported
   vehicle envelope for displacement, tolerances, speed and acceleration. Inspect leg and turn geometry
   where applicable. PX4 mission feasibility and the geofence remain independent checks. PX4's
   far-first-waypoint check can warn while still allowing the mission. A metric plan limit cannot stand in
   for clearance or a legal landing site.
   [PX4 Mission feasibility](https://docs.px4.io/v1.17/en/flight_modes_mc/mission#mission-feasibility-checks)
4. Apply the physical navigation envelope to legacy local and geographic goals using the captured aircraft
   reference. Guard each narrow conversion before it executes. Validate geometry after arithmetic, PX4 float
   encoding, geographic integers scaled for MAVLink, and required finite angles and altitudes. Preserve NaN
   only in PX4 message fields documented as unused. In Python, check how input numbers encode in ROS float32
   before assigning them and reject values that become an unintended sentinel. Use standard library
   representation and float pack/unpack facilities for these checks. Preserve float64 geographic coordinates
   through the application path.
   [Python binary float formats](https://docs.python.org/3.12/library/struct.html#format-characters) ·
   [MAVLink mission fields](https://mavlink.io/en/services/mission.html)
5. Validate raw and composed duration budgets before scaling to an integral monotonic clock. Exercise valid
   zero defaults and validate the effective result. Check multiplication of waypoint count by per-item time
   and addition of upload, command, tracking, and cleanup time. Pass one absolute operation deadline through
   normal stages. Give cancellation and recovery their own documented, bounded budget that callers can
   observe. Use steady clock waits and classify responses by stage. Reject unsupported large values at
   admission even if the clock could represent them.
   [C++ duration conversion](https://eel.is/c++draft/time.duration.cast)
6. For the initial qualified profile, require an approved route-duration allowance that accounts for launch,
   route, wind and payload, recovery and landing, plus measured reserve. Establish the data in 09. Preserve
   existing development examples as simulation fixtures and label field parameters separately. Flight
   profiles must enforce the limits they advertise.

## Acceptance tests

| Test | Required assertion |
| --- | --- |
| Typed and JSON missions with valid prefix and invalid later stage, with both default and stricter launch settings | Rejected before any `FlyMission`, upload, or arm request. The result names the stage and bound |
| Valid legacy JSON, fleet JSON, body-relative mission, explicit geographic route, and valid takeoff-only orbit prefix where supported | Preserved route and optional stages. Aircraft axes, AMSL, waypoint list and zero defaults retain their declared meanings |
| Local and geographic equivalents, huge finite doubles, NaN, infinity, rounding to zero, exact limits, next representable values | Same physical decision in equivalent frames. No unencodable setpoint, unintended zero, or invalid MAVLink field reaches the wire |
| Every duration boundary and checked sums near the outer deadline, including retries | Strict admission with bounded processing. The reproduced historical oversized timeout is rejected before conversion |
| Fresh mission start changes before upload/start, frame reset during route, or disallowed telemetry at later handoff | Revalidation matches the specific operation. Uploaded geographic targets stay fixed. Failed later stage invokes the recovery policy in 06 |
| PX4 SITL route feasibility and landing checks | Accepted route remains inside the approved envelope. A disallowed route does not arm through the application |

## Repository changes

- Update `mission_planner/compiler.py` and its Python tests, `mission_execution/geometry.cpp` and goal
  paths, controller admission and encoding, and `single_vehicle.launch.py`. Include tests for differences in
  effective limits across endpoints. Use diagnostics with stage and units.
- Update [interface comments and examples](../../src/swarm_interfaces/README.md),
  [JSON guide](../architecture/JSON-FLIGHT-PLANS.md), [planner README](../../src/mission_planner/README.md),
  package docs for both C++ nodes, and [coordinate guide](../architecture/COORDINATES.md). Refresh valid
  examples in `src/mission_planner/examples/` and put rejected variants in test fixtures.
- Rebuild and source interface overlays if the landing contract changes under 05. Include numeric-boundary
  and sanitizer regressions in the container workflow from 08. Keep exact on-Pi profile limits in the
  provided launch configuration and bench evidence from 09.

## Standalone public admission

The executor rejects a Takeoff climb above 120 m. Standalone Orbit admission checks the configured radius,
speed, and local-origin limits, the controller's centripetal acceleration bound, and a positive timeout
of at most 3600 seconds. These checks run before the executor reserves command authority or sends a child.

The pinned Linux amd64 build passed 37 executor package checks. The blind malformed-goal case passed,
covering the previously admitted 121 m climb and the oversized orbit radius, speed, and timeout.
Test artifacts are under `/tmp/droneswarming-public-bounds.fi4GlM/`.

## PX4 numeric boundary

The PX4 adapter checks signed timestamps, finite ENU coordinates and float32 position range
before publishing a paired Offboard heartbeat and position setpoint. Omitted yaw uses PX4's unused
field sentinel. A supplied non-finite yaw rejects the setpoint. Native Orbit checks the geographic
center, float32 AMSL representation, radius and speed before encoding. Radius rounding to zero
rejects the command.

## Normal mission deadline

The startup-only `maximum_mission_duration_sec` accepts positive finite limits up to 3600 seconds,
the simulation default. Native route time includes the effective waypoint timeout and native stage
overhead. The executor validates the sum with preparation, optional orbit and landing, and physical
handoffs before sending a native child. It carries a single steady-clock deadline from preparation
through the final handoff and also applies each stage's shorter limit. Cancellation and shutdown
retain separate bounded budgets. A flight profile uses a site allowance supported by the measured
launch, flight, landing and reserve in 09.

At clean `9978f39`, the scoped package verdict and all five focused synthetic cases passed.
The composed-duration case rejected a valid native prefix and valid orbit and landing tail before
any child at both public entry points. Actual native FT-01 passed, including all four waypoint
visits and disarm. Evidence is under `run-logs/qualification/mission-deadlines-9978f39/`.

## Effective limits

| Limit | Launch default | Hard limit | Zero | Consumers and phase |
| --- | ---: | ---: | --- | --- |
| Native route vertical displacement | 30 m | 120 m | Invalid | Planner resolution, executor preflight, and controller admission and final pre-upload validation |
| Native route horizontal displacement | 100 m | 1,000 m | Invalid | Planner, executor, and controller check fixed points against the captured launch. Planner and executor also check orbit sweep. |
| Orbit radius | 20 m maximum | Commissioned range starts at 1 m and caps at 1,000 m | Invalid | Planner and executor before dispatch, controller before entry |
| Orbit speed and acceleration | 3 m/s speed maximum | 10 m/s speed maximum and acceleration strictly below 2 m/s² | Invalid speed | Planner and executor before dispatch, controller before entry |
| Orbit center from estimator origin | 100 m | 1,000 m | Invalid | Planner estimate and executor's live orbit handoff. Controller rechecks direct local input. |
| Native waypoint timeout | 30 s | 600 s | Public zero resolves to the configured positive value | Executor preflight and native controller progress tracking |
| Composed normal mission duration | 3,600 s | 3,600 s | Invalid | Executor preparation, dispatch, result and handoff deadline |

Direct vehicle-control nodes without a launch override use the native route hard limits. The
standard launch supplies the same vertical and horizontal bounds to all three nodes. PX4's
independent mission feasibility, arming and fence checks remain active.
