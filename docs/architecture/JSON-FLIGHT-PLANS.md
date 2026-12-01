# JSON planning and execution

The [planner package guide](../../src/mission_planner/README.md) defines the JSON schema, examples, bounds, and file-submission commands.

## Planning boundary

```mermaid
sequenceDiagram
    participant Caller as File CLI
    participant Executor as mission_execution
    participant Planner as mission_planner
    participant Control as vehicle_control
    participant PX4
    Caller->>Executor: ExecuteFlightPlan(JSON content)
    Executor->>Executor: Reserve command and capture start state
    Executor->>Planner: PlanFlight(JSON, vehicle ID, start state)
    Planner-->>Executor: Geographic waypoints and optional orbit center or landing position
    Executor->>Executor: Validate geographic route and meter-based bounds
    Executor->>Control: FlyMission(fixed geographic route)
    Control->>PX4: Upload geographic Takeoff, waypoints, optional Land
    PX4-->>Control: Mission progress
    Control-->>Executor: FlyMission terminal result
    Executor->>Executor: Check waypoint count and native terminal phase
    opt Finite circle
        Executor->>Control: OrbitPoint from native Hold
        Control-->>Executor: OrbitPoint terminal result
        Executor->>Executor: Confirm revolutions and Offboard state
        Executor->>Control: Land
        Control-->>Executor: Land terminal result
        Executor->>Executor: Confirm touchdown and disarm
    end
    Executor-->>Caller: Mission result
```

The CLI sends file contents in the action goal. The executor never opens a caller-selected server path. The planner service accepts application messages and has no flight side effects. The executor validates its response before dispatching an internal vehicle action.

## Frames and assignments

Each executor selects its explicit assignment using `vehicle_id`. ROS namespaces address endpoints and scope each aircraft's estimator frame. The planner service checks the supplied snapshot against the aircraft's frame ID. Shared-site geometry uses the geographic `origin` listed in the plan.

Relative ENU routes use the vehicle's captured geographic start. Relative body routes also use one valid captured heading. Shared ENU routes use a geographic anchor. GPS routes use latitude/longitude and AMSL height. The planner compiles each assignment into fixed geographic destinations. Direct GPS waypoints retain their original coordinates. Geometry expansion uses metric ENU coordinates from an anchor shared across vehicles.

`VehicleState.connection_epoch` identifies the captured connection. A changed epoch before dispatch invalidates the captured launch state. `VehicleState.local_frame_revision` identifies changes to the estimator's local reference. Geographic destinations remain fixed across local resets during planning and execution. A finite circle retains a geographic center until it is projected into the current local frame at handoff; subsequent local resets abort that orbit.

Cancellation or explicit landing interrupts a pending planning request. A late planning response cannot start flight. Uploaded-route cancellation confirms native Hold and ends the ROS action. JSON missions start landed and disarmed. Successful completion requires the selected assignment's exact waypoint count and fresh landed and disarmed state in the original connection epoch.

Version 2 assigns a fixed WGS84/AMSL `landing_position` for native landing. The selected assignment can contain zero waypoints with this position. Fleet launch can require this field by setting the startup-only `require_explicit_landing` parameter on mission execution and vehicle control. See the [explicit landing example](../../src/mission_planner/examples/explicit-landing-fleet.json).

## Fleet limits

The CLI submits to one namespace at a time. Sending the same file to several executors provides independent assignment selection. It provides no synchronized start, automatic allocation, collision avoidance, peer-health monitoring, or reassignment. ROS pause/resume, airborne plan replacement, and perception-driven detours are unimplemented.

The [synthetic reservation document](../../src/mission_planner/examples/synthetic/two-sector-reservations.json)
uses one site origin and five ENU volumes per assigned aircraft. Its approved digest identifies the exact
preloaded file. The coordination tests read this document through the Python reservation validator.
[Reservation validation](../../src/swarm_coordination/README.md#synthetic-fixed-sectors)
