# Swarm stages

The current vertical slice supports one PX4 vehicle. `swarm_coordination` is an empty buildable scaffold.

## Initial vehicle

Use `drone_bringup` to start `vehicle_control`, `mission_execution`, and `mission_planner`. Flight commands default to disabled. Set a stable `vehicle_id` and choose a ROS namespace for the application endpoints. [Solo GPS usage](../usage/SOLO-GPS.md)

## Future fleet plans

GeoJSON schema validation accepts multiple explicit assignments. The running solo application requires a single assignment matching its vehicle ID. The dual example exercises the schema and is rejected before flight output. [Solo and dual fixtures](../../tests/fixtures/gps_mission) · [Mission formats](../../src/mission_planner/README.md)

## Planned development order

1. Verify the single-vehicle mission in PX4 SITL.
2. Validate one physical vehicle with a controlled test plan and operator recovery controls.
3. Add PX4 DDS namespacing and bringup for multiple vehicles.
4. Add peer status and health monitoring.
5. Add search-area assignment and unfinished-task reassignment.

PX4 ROS namespaces and application ROS namespaces are configured independently. The default PX4 topic prefix is `/fmu`; namespaced PX4 instances use a prefix such as `/uav_1/fmu` when the DDS client publishes there.
