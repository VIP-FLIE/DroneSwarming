# Codebase tour

## Runtime architecture

`drone_bringup` starts one planner, executor, and controller in the application namespace. The configured PX4 DDS topic prefix identifies the flight controller independently of the ROS namespace. Flight commands default to disabled. [Launch settings](../../src/drone_bringup/README.md)

| Interface | Owner | Purpose |
| --- | --- | --- |
| `mission_execution/execute_flight_plan` | Executor | Submit GeoJSON as one cancellable mission |
| `mission_execution/land` | Executor | Request landing with priority over the active mission |
| `mission_planner/plan_flight` | Planner | Validate a route against identity, site, and one starting-state snapshot |
| `vehicle_control/{takeoff,navigate_to,hold_geographic,land}` | Controller | Execute the selected child action |
| `vehicle_state` | Controller | Publish measured state and freshness flags |

All names in the table are relative. Only the executor dispatches internal flight actions. [Current system graph](current-system.dot) · [Future system graph](future-system.dot)

## Geographic mission flow

1. [The submission CLI](../../src/mission_planner/mission_planner/cli.py) sends the file contents and reports progress. SIGINT requests cancellation of the active mission.
2. [The executor](../../src/mission_execution/src/mission_execution_node.cpp) reserves one run and captures fresh telemetry. The planner validates the full route, and the executor checks the reply against the original document digest and current flight state before dispatch.
3. [The controller](../../src/vehicle_control/src/geographic_flight.cpp) paces fixed WGS84 targets in the site frame and projects each emitted position into the current estimator frame. Each step must supply a correlated result backed by advancing telemetry.
4. [The PX4 adapter](../../src/vehicle_control/src/px4_adapter.cpp) maps application ENU into PX4 NED and owns DDS topic names, acknowledgments, and identity checks. PX4 retains estimation, preflight checks, flight control, and failsafes.

Takeoff requires a settled, disarmed start inside the pad bounds. Hold counts continuously settled time with fresh observations. Landing requires a settled approach and confirms touchdown, disarm, and exit from Offboard. [File contract](JSON-FLIGHT-PLANS.md) · [Controller checks](../../src/vehicle_control/README.md)

## Authority and coordinates

ROS callbacks update telemetry and queue action work. Separate node workers wait for results. The controller timer maintains the authorized setpoint stream while that work runs. Cancellation drains the active child, and an unconfirmed terminal result blocks later dispatch. [Command and recovery contracts](../../src/mission_execution/README.md)

Positions on `vehicle_state` use east, north, and up in meters in `local_enu`. Geographic targets use WGS84 longitude and latitude with altitude in meters AMSL. A valid estimator reset can change local coordinates while the geographic target stays fixed.

## ROS graph inspection

Use these commands for the root namespace. Prefix application interfaces with the selected namespace when one is configured. PX4 DDS topics follow `px4_topic_prefix`.

```bash
ros2 node list
ros2 node info /vehicle_control
ros2 topic echo --once /vehicle_state
ros2 action list -t
ros2 interface show swarm_interfaces/action/ExecuteFlightPlan
ros2 topic info /fmu/out/vehicle_local_position_v1 --verbose
```

[Single-vehicle qualification and evidence](../testing/GPS-SOLO-RUNNER.md)
