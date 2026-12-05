# Physical-flight commissioning

Keep flight commands disabled on a physical airframe. The installed `vip_windy_solo_v1` profile describes the simulator pad, altitude datum, flight volume, and landing disk. Physical flight requires a surveyed site profile and airframe-specific qualification. [Profile definition](../../src/swarm_geometry/swarm_geometry/vip_windy_solo_v1.json) · [Qualification evidence](../implementation/GPS-SOLO-INTEGRATION.md)

## Passive controller bench

Remove the propellers and isolate propulsion power. Start the [passive Pi container](HITL-PI-SETUP.md#inspect-ethernet-telemetry-from-the-container) with the PX4 controller running its real-sensor airframe configuration. Confirm that the controller is disarmed.

```bash
read -r -p 'Application namespace [/uav_1]: ' app_ns
app_ns=${app_ns:-/uav_1}
read -r -p 'PX4 topic prefix [/fmu]: ' px4_prefix
px4_prefix=${px4_prefix:-/fmu}
ros2 param get "$app_ns/vehicle_control" enable_flight_commands
ros2 topic echo --once "$app_ns/vehicle_state"
ros2 topic echo --once --qos-reliability best_effort "$px4_prefix/out/vehicle_status_v1"
```

Use `namespace` to select the app and `px4_prefix` to select the controller. Record the airframe, board, firmware revision, sensor and actuator configuration, Pi image or source revision, and PX4 system ID. [PX4 standard configuration](https://docs.px4.io/v1.17/en/config/)

Read the configured controller settings in the PX4 shell. Compare the effective values to the commissioned airframe configuration.

```text
ver all
param show SYS_AUTOSTART
param show MAV_SYS_ID
param show NAV_DLL_ACT
param show COM_OF_LOSS_T
param show COM_OBL_RC_ACT
uxrce_dds_client status
```

Record the app's disabled flight parameter, advancing position and status samples, correct coordinates and altitude datum, and zero outgoing flight commands, heartbeats, and setpoints. Repeat after a passive link disconnect and reconnect. Use the [SIH bench guide](HITL-PI-SETUP.md#commission-a-true-hitl-bench) for simulated sensors.

## Evidence required for a future flight decision

- Record the surveyed pad, landing disk, flight volume, terrain and obstacle clearance, and recovery area. Reconcile the authored WGS84 positions and AMSL altitude with PX4's reference and independent measurement. Commission limits for the actual airframe, site, and wind range. [Geographic rebuild profile requirements](../implementation/GPS-SWARM-REBUILD.md#mission-file-contract)
- Record the effective PX4 parameters and readiness evidence for arming, RC and operator takeover, estimator loss, low battery, geofence, and Offboard loss. Validate the configured fallback with the actual board and approved test profile. Preserve the firmware checks and failsafes. [PX4 Offboard and signal loss](https://docs.px4.io/v1.17/en/flight_modes/offboard)
- Qualify arrival, speed, acceleration, braking, ground containment, guarded touchdown, and disarm using instrumented, bounded tests. Retain the application action timeline, independent position evidence, PX4 modes, and ULogs. [Project qualification matrix](../implementation/GPS-SWARM-QUALIFICATION.md#physical-scenario-matrix)
- Record the authorized operators, site approval, operating constraints, stop criteria, and an independent recovery procedure. Close the active DDS-only SITL readiness blocker and any hardware integration blockers before approving a field procedure. [Integration blockers](../implementation/GPS-SOLO-INTEGRATION.md#dds-only-px4-sitl)
