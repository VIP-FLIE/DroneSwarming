# mission_execution

The executor owns application flight commands. All endpoints below are relative to the application namespace.

| Public endpoint | Action type | Behavior |
| --- | --- | --- |
| `mission_execution/execute_flight_plan` | `ExecuteFlightPlan` | Execute a single validated geographic assignment through guarded touchdown |
| `mission_execution/land` | `Land` | Interrupt the active plan and request controlled landing |

The executor admits one ordinary command at a time. An accepted explicit landing interrupts the active plan and waits for its child to reach a terminal result. Invalid landing goals are rejected before preemption. Public landing commits on acceptance and rejects cancellation. A landing during geographic authority uses the site pad guard. Outside geographic authority, explicit landing asks the controller to confirm PX4 Auto Land and disarm.

Cancellation propagates to the active child. A late goal acceptance is canceled. An unconfirmed child terminal result blocks further dispatch. The default server response deadline is 10 seconds. Cancellation drains for at most 15 seconds, with a committed child landing allowed to drain until its result deadline. The executor retains the affected stage, completed count, and recovery status in the result.

## Geographic file execution

Submit GeoJSON content in `ExecuteFlightPlan.plan_json`. The executor sends up to 65,536 bytes and the configured identity, profile, and one captured `VehicleState` to `mission_planner/plan_flight`. The planner assigns the route to one vehicle. The executor checks the response against the SHA-256 of the input bytes, validates every typed stage, and checks the fresh settled pad state before dispatch.

The worker sequences geographic Takeoff, NavigateTo, HoldGeographic, and Land children. The mission clock uses elapsed steady time from admission. Each child has a stage deadline capped by the mission deadline. Progress requires a correlated successful result with an advancing sample and a corroborating fresh `vehicle_state` observation from the same source epoch. Flight plan feedback and results carry run and step identity. `completed_steps` counts all confirmed stages. `completed_waypoints` counts confirmed NavigateTo stages.

On cancellation or failure, the executor drains the active child within its cancellation budget. Recovery uses a separate steady deadline and accepts landed, disarmed confirmation from the commissioned pad. Guarded Land requires fresh Offboard authority and continuously settled observations inside the approved approach. A hold outside that approach returns unconfirmed touchdown. The command gate fences ordinary dispatch until confirmed grounded state releases the reservation. The controller retains authority over flight enablement, motion limits, and PX4 preflight checks.

`vehicle_id` defaults to the application namespace with slashes replaced by underscores, or `uav_1` at root. `site_profile` defaults to `vip_windy_solo_v1`. The maximum plan altitude and distance defaults are 30 meters above the pad and 100 meters horizontally from the pad. The installed site geometry sets the tighter operational bounds. [Geographic mission handoff](../../docs/architecture/JSON-FLIGHT-PLANS.md) · [File schema and CLI](../mission_planner/README.md)
