# GeoJSON flight plans

A solo geographic mission is an RFC 7946 `FeatureCollection` of ordered Point features. Each feature holds its sequence, action, vehicle assignment, AMSL altitude and timeout in properties. The collection declares one mission ID, one versioned site and one mission deadline. [File schema](../implementation/GPS-SWARM-REBUILD.md#mission-file-contract)

## Flight handoff

```mermaid
sequenceDiagram
    participant Caller as File client
    participant Executor as mission_execution
    participant Planner as mission_planner
    participant Control as vehicle_control
    Caller->>Executor: ExecuteFlightPlan(document)
    Executor->>Executor: Reserve command and capture fresh landed state
    Executor->>Planner: PlanFlight(document, vehicle_id, site_profile, starting_state)
    Planner-->>Executor: Typed geographic steps or validation error
    Executor->>Executor: Validate the full response before dispatch
    loop Ordered confirmed steps
        Executor->>Control: Geographic Takeoff, NavigateTo, HoldGeographic, or Land
        Control-->>Executor: Correlated result and final observation
    end
    Executor-->>Caller: Run identity, progress, outcome and recovery
```

The planner checks site association, containment, coordinate bounds, feasible timing, action order and landing approach. Schema-only validation accepts several explicit assignments. Execution requires one matching vehicle ID. The ROS namespace locates the executor. The vehicle ID stays stable across namespace changes when set explicitly.

The executor sends one geographic child at a time and receives completion evidence for each step. The controller projects the requested WGS84 target into the current estimator ENU frame and converts ENU to PX4 NED for DDS setpoints. Takeoff checks the pad and planned climb. Landing checks the approach and the touchdown observation. PX4 retains preflight, low-level control and failsafes.

Legacy relative documents can be converted offline using labeled context. Standalone typed local actions retain the `local_enu` convention with east, north and up in meters. The application mission path uses ROS 2 and PX4 DDS Offboard.

[Wire fields and endpoints](../../src/swarm_interfaces/README.md) · [Solo and dual fixtures](../../tests/fixtures/gps_mission)
