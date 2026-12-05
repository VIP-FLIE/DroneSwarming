# Simulation

The pinned Linux development image runs Ubuntu 24.04, ROS 2 Jazzy, PX4 SITL v1.17.0, matching `px4_msgs`, Gazebo Harmonic, and Micro XRCE-DDS Agent v2.4.3. Run the [headless qualification workflow](../testing/GPS-SOLO-RUNNER.md) to check the simulation and DDS interfaces without a display.

```bash
docker compose build development
./scripts/test-workspace sitl passive
./scripts/test-workspace sitl GPS-10 sih
```

See the [solo GPS guide](../usage/SOLO-GPS.md) for mission file validation and submission. Use the [DDS qualification workflows](../testing/GPS-SOLO-RUNNER.md) to run the solo mission against synthetic PX4 traffic or real firmware in simulation.

## Processes and topics

| Process | Role |
| --- | --- |
| Gazebo Harmonic | Simulates the X500, sensors, physics, and world |
| PX4 SITL | Estimates vehicle state, controls flight, and enforces preflight checks and failsafes |
| Micro XRCE-DDS Agent | Connects the PX4 uXRCE-DDS client to ROS 2 |
| `vehicle_control` | Checks flight authority and sends Offboard heartbeats, setpoints, and vehicle commands to PX4 |
| `mission_planner` | Validates GeoJSON and compiles fixed geographic steps |
| `mission_execution` | Admits ROS action goals, sequences the mission, and coordinates guarded recovery |

`drone_bringup` launches the three ROS application nodes. The headless qualification wrapper also starts the other simulation processes and records their exits. The default PX4 state topics include `/fmu/out/vehicle_local_position_v1`, `/fmu/out/vehicle_status_v1`, `/fmu/out/battery_status_v1`, `/fmu/out/vehicle_land_detected`, and `/fmu/out/vehicle_command_ack`. PX4 receives Offboard control, trajectory setpoints, and vehicle commands below `/fmu/in/`.

The application launches with flight commands disabled by default. Geographic runs enter through `mission_execution/execute_flight_plan` in the configured namespace. Application actions request takeoff, navigation, hold, and landing through `vehicle_control`. The controller projects each fixed geographic destination against the current PX4 local reference. A guarded landing checks the approach to the pad and credits touchdown after PX4 confirms landed and disarmed outside Offboard.

## World and preflight

Pass `windy` for the project X500 in the `vip_windy` Gazebo world with 5 m/s wind or `calm` for zero wind. Pass `sih` for PX4's software quadrotor simulator at the same pad. Gazebo records world poses. SIH records simulated local position in the PX4 ULog. [Gazebo world resources](../../worlds/README.md)

The DDS-only PX4 startup omits the stock MAVLink link startup. The stock X500 profile still requires GCS readiness when `NAV_DLL_ACT=2`. The recorded DDS-only flights stopped at this preflight check. Passive startup and separate assignment rejection checks completed. [SITL evidence and status codes](../testing/GPS-SOLO-RUNNER.md#stock-firmware-readiness)

The desktop simulator wrappers share artifacts under `run-logs/<run-id>/`. `scripts/tmux-session` gives all panes the same run ID. In separate host terminals, export the same ID produced by `./scripts/new-run`. The PX4 wrapper starts ULog from boot through shutdown with `SDLOG_MODE=2` and exposes the logs under `px4/log/`. The headless runner writes its own ULog directory and process transcripts. [Desktop setup](../setup/LINUX.md)
