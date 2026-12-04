# Physical-flight commissioning

DroneSwarming installs one geographic site profile, `vip_windy_solo_v1`. Its pad coordinates, 0 m AMSL elevation, flight volume, and landing disk describe the simulator fixture. Keep flight commands disabled on a physical controller with this revision. A physical flight requires a separately implemented, surveyed and reviewed profile and airframe-specific qualification. [Profile definition](../../src/swarm_geometry/swarm_geometry/vip_windy_solo_v1.json) · [Current qualification evidence](../implementation/GPS-SOLO-INTEGRATION.md)

## Passive controller bench

After launching the passive application on a commissioned bench, select its namespace and inspect the state.

```bash
app_ns=/uav_1
ros2 param get "$app_ns/vehicle_control" enable_flight_commands
ros2 topic echo --once "$app_ns/vehicle_state"
```

Use a propeller-free bench with propulsion isolated. Record the airframe and board, firmware revision, sensor and actuator configuration, Pi image or source revision, and the configured PX4 system ID. PX4 owns flight control, health checks, and failsafes. Complete the board and airframe setup using the PX4 v1.17 guidance. [PX4 standard configuration](https://docs.px4.io/v1.17/en/config/)

Use the [native Pi startup](HITL-PI-SETUP.md#build-and-start-the-application) or the [Pi image startup](PI-DOCKER-DEPLOYMENT.md#startup-configuration) with flight commands disabled. A commissioned PX4 v1.17 controller uses a dedicated serial or supported Ethernet link to the external XRCE-DDS Agent. Verify the configured controller ID and versioned topic names under the actual PX4 prefix. Keep the bridge participant and ROS discovery scoped to the companion. [PX4 v1.17 uXRCE-DDS](https://docs.px4.io/v1.17/en/middleware/uxrce_dds)

Record a single matching controller, valid advancing position and status samples, correct geographic coordinates and altitude datum, and zero outgoing application commands, Offboard heartbeats, and position setpoints. Record what happens when the link drops and reconnects while the application is passive. Use the [HITL bench guide](HITL-PI-SETUP.md#commission-a-true-hitl-bench) when PX4 is running on hardware with simulated sensors.

## Evidence required for a future flight decision

- Record the surveyed pad, landing disk, flight volume, terrain and obstacle clearance, and recovery area. Reconcile the authored WGS84 positions and AMSL altitude with PX4's reference and independent measurement. Commission limits for the actual airframe, site, and wind range. [Geographic rebuild profile requirements](../implementation/GPS-SWARM-REBUILD.md#mission-file-contract)
- Record the effective PX4 parameters and readiness evidence for arming, RC and operator takeover, estimator loss, low battery, geofence, and Offboard loss. Validate the configured fallback with the actual board and approved test profile. Preserve the firmware checks and failsafes. [PX4 Offboard and signal loss](https://docs.px4.io/v1.17/en/flight_modes/offboard)
- Qualify arrival, speed, acceleration, braking, ground containment, guarded touchdown, and disarm using instrumented, bounded tests. Retain the application action timeline, independent position evidence, PX4 modes, and ULogs. [Project qualification matrix](../implementation/GPS-SWARM-QUALIFICATION.md#physical-scenario-matrix)
- Record the authorized operators, site approval, operating constraints, stop criteria, and an independent recovery procedure. Close the active DDS-only SITL readiness blocker and any hardware integration blockers before approving a field procedure. [Integration blockers](../implementation/GPS-SOLO-INTEGRATION.md#dds-only-px4-sitl)
