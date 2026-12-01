# A mission can start before an invalid orbit tail is rejected

## Issue

A multi-stage request can dispatch the onboard route before the executor recognizes that a later orbit violates the active controller limits. The vehicle can launch on a mission whose remaining stages it cannot execute.

## Failure mode and location

The November 13 case recorded one arming request before rejecting a later invalid orbit. The later seeing case recorded an onboard child dispatch before its synthetic orbit child rejected an excessive radius. The blind suite used a permissive child and observed dispatch for 21 m radius, 3.1 m/s, and 3,601 s standalone orbit probes. The 121 m standalone takeoff probe assumes the mission ceiling applies to that separate action. [Raw historical report](../../../run-logs/torture/verified-20261113-s1731/report.md#L23) · [Blind contract probes](../../../tests/blind_torture/FINDINGS.md#executor-limit-probes) · [Readiness review R5](../SINGLE-DRONE-READINESS.md#r5-validate-the-whole-mission-before-dispatching-takeoff-p0)

`execute_mission` resolves a mission and dispatches `FlyMission` before building the orbit action. For a mission with an orbit tail, its onboard prefix omits landing. The executor returns on a failed orbit before reaching the later landing branch. The standalone executor orbit validator lacks an upper timeout bound. `single_vehicle.launch.py` supplies orbit limits to planner and vehicle control but omits them from mission execution. The default controller enforces radius, speed, centripetal acceleration, and duration. [Mission dispatch](../../../src/mission_execution/src/mission_execution_node.cpp#L836) · [Orbit failure and landing dispatch](../../../src/mission_execution/src/mission_execution_node.cpp#L960) · [Launch configuration](../../../src/drone_bringup/launch/single_vehicle.launch.py) · [Controller orbit admission](../../../src/vehicle_control/src/vehicle_control_node.cpp#L374)

## Root cause

Validation is distributed across admission and execution stages. The planner, public executor, and vehicle backend can apply different envelopes. PX4 feasibility checks apply to the uploaded mission it receives. They cannot validate an application-owned orbit that the executor plans to dispatch later. [PX4 Mission feasibility checks](https://docs.px4.io/v1.17/en/flight_modes_mc/mission#mission-feasibility-checks)

## Proposed fix

1. Pass one startup flight-limit configuration to all three nodes. Add the missing executor orbit settings to launch and validate their types and ranges at startup. Keep natural protocol bounds local to each implementation and expose one common configured value for each operational limit.
2. After resolving the start snapshot and geographic route, validate every stage before calling `run_child_action<FlyMission>`. Use the same rules for raw missions and compiled planner responses. Check takeoff altitude, waypoint containment, orbit radius and direction, positive bounded duration, speed and centripetal acceleration, center coordinates, heading requirements, and the orbit’s swept envelope. Include the route-to-orbit handoff geometry using the planned prefix endpoint.
3. Keep geographic intent immutable and revalidate fresh telemetry and the current resolved orbit center at handoff. Preflight covers static and planned constraints. It cannot establish that the estimate or pilot authority will still be valid in flight. If the handoff or orbit fails, terminate the orbit stage and report the actual recovery state. Define whether a mission with a requested landing should dispatch it after a confirmed safe handoff. Dispatch recovery landing only with a terminal or reconciled child, valid authority, and the documented landing policy. Surface an unconfirmed or externally owned outcome through the [landing recovery contract](07-landing-behind-unconfirmed-child.md). A successful recovery landing leaves the original mission result unsuccessful.
4. Apply the same physical limits to standalone orbit admission in both executor and controller. Define the standalone takeoff ceiling as a separate public contract or explicitly adopt the launch altitude policy. Keep the controller’s defensive validation for direct ROS callers.
5. Preserve PX4 upload acknowledgment and preflight checks. Keep the overall application planner independent of PX4 message types. When validation fails, return the failing stage and limit before any flight child, upload, or arming request.

## Verification

- Use a permissive fake child and exercise default and non-default radius, speed, acceleration, timeout, center, and takeoff boundaries. Cover raw mission, compiled plan, and standalone orbit. Assert zero flight children on a rejected mission with a valid prefix.
- Use current valid circle and takeoff-only prefix missions as positive controls. In SITL, verify the uploaded prefix, native Hold handoff, orbit, and optional landing. Inject reference or mode loss at handoff and confirm bounded failure without an unauthorized second stage. Exercise an orbit failure with confirmed hold and another with unknown child state. Verify the two recovery outcomes follow the declared landing policy.
