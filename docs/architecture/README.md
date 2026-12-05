# Architecture diagrams

The [codebase tour](CODEBASE-TOUR.md) links the ROS 2 nodes, action flows, and PX4 adapter to their source files.

| Diagram | Source | Description |
| --- | --- | --- |
| Current system | [`current-system.dot`](current-system.dot) | ROS 2 application nodes, action and state flows, PX4 integration, and simulation processes that run today. |
| Future system | [`future-system.dot`](future-system.dot) | Planned multi-vehicle intent arbitration, coordination, operator instructions, and perception results. |

## Generate diagrams

Install Graphviz and GNU Make. Run `make diagrams` from the repository root to generate SVG and PNG files under `docs/architecture/generated/`.

```sh
make diagrams
```

The generated directory is ignored by Git. Run `make clean-diagrams` to remove the generated files.

To render one source file directly, run Graphviz from the repository root:

```sh
dot -Tsvg docs/architecture/current-system.dot \
  -o docs/architecture/generated/current-system.svg
dot -Tpng -Gdpi=180 docs/architecture/current-system.dot \
  -o docs/architecture/generated/current-system.png
```

## Add or modify a diagram

1. Add a `.dot` source file in `docs/architecture/`.
2. Add its base name to `DIAGRAMS` in the root `Makefile`.
3. Use the shared SVG and PNG rules to generate both formats with `make diagrams`.
4. Keep implementation details in the current diagram tied to package code and documentation.
5. Label planned behavior and provisional contracts as planned or provisional in the future diagram.
6. Keep node labels short. Put detailed descriptions in this guide or the package documentation.

Both diagrams use charcoal backgrounds, bright node fills, and high-contrast labels. They use 20-point node labels and 17-point edge labels. Set Graphviz `fontsize`, `nodesep`, and `ranksep` values in the source to control label size and spacing. SVG is resolution-independent. The PNG target renders at 180 DPI.

## Diagram status

The future diagram leaves peer coordination topology and protocols open.

## Active command ownership

The file client sends geographic mission requests to `mission_execution`. The node serializes requests, handles explicit landing preemption, and dispatches to `vehicle_control`. Endpoint scoping expresses application ownership. The deployment's DDS security configuration governs access for external ROS participants. [Command contracts](../../src/mission_execution/README.md)

For file requests, `mission_execution` asks the planner to validate the sole matching assignment, then sequences the typed geographic steps. `vehicle_control` projects targets at the setpoint boundary. [GeoJSON handoff](JSON-FLIGHT-PLANS.md)

## Planned inputs and arbitration

Dynamic pathing requires an in-flight route replacement contract at mission admission. Admit a replacement against fresh vehicle state, validate the changed geographic route and its recovery path, and confirm that the active child has stopped before dispatching the replacement. The planner owns route validation. The executor owns the transition between routes.

The draft for swarm, operator, and perception inputs proposes this priority order.

1. Safety conditions that require landing.
2. Urgent special goals or instructions, including a swarm workload rebalance, an operator request,
   or a future detection result requesting a circle around a located person.
3. The normal planned flight path.

The draft leaves transport, source authorization, instruction expiry, detection confidence, equal-priority ordering, conflict resolution, and interrupted-route resume open. [Mission admission and arbitration draft](MISSION-ADMISSION-AND-ARBITRATION.md)
