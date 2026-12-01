# First hover flight

`first_hover.py` runs one flight on the aircraft in the selected ROS namespace. PX4 arms and climbs vertically toward 1.5 meters above launch. The script starts the five-second timer in native Hold when the estimated height is within 0.25 meter of the target. It checks that the aircraft stays within that height tolerance and at most 1.0 meter horizontally from launch for the full hold. The Land action completes after PX4 reports touchdown and disarm.

## Aircraft setup

Use the commissioned multicopter with a valid fused position and verified DDS and MAVLink identities. Complete the [first-flight qualification checks](../docs/testing/SINGLE-DRONE-READINESS.md#g1-approve-one-restricted-autonomous-hardware-flight). Record the aircraft, site, operating limits, pilot takeover switch, and recovery procedure in the approved flight card.

Set and verify these parameters on the flight controller in QGroundControl.

| PX4 parameter | Value |
| --- | --- |
| `MIS_TAKEOFF_ALT` | `1.5` m |
| `MPC_TKO_SPEED` | `1.0` m/s, the lowest documented PX4 v1.17 setting |
| `COM_TAKEOFF_ACT` | `0` (Hold) |
| `COM_DISARM_LAND` | Approved positive delay in seconds |

The 1.5-meter target is relative to the launch position estimate. Verify that `NAV_MIN_LTR_ALT` permits Hold at the target height. Verify low-altitude position hold on the commissioned airframe as part of the pilot-controlled checkout. [PX4 v1.17 parameter reference](https://docs.px4.io/v1.17/en/advanced_config/parameter_reference)

## Run

Use the [commissioned Pi deployment](../docs/setup/HITL-PI-SETUP.md#record-the-aircraft-deployment) and its namespace, PX4 system ID, DDS prefix, and MAVLink endpoint. Start `single_vehicle.launch.py` with the following settings for the approved flight session.

```text
flight_capability_profile:=native
native_takeoff_altitude_m:=1.5
require_verified_px4_identity:=true
enable_flight_commands:=true
```

With the workspace overlay sourced and the pilot ready to take over, run from the repository root. Set `VEHICLE_NAMESPACE` to the commissioned aircraft's absolute ROS namespace.

```bash
python3 irl-flights/first_hover.py "$VEHICLE_NAMESPACE"
```

A failed action, lost telemetry, position-limit violation, mode change during Hold, or interrupted script ends the sequence. Use the independent pilot recovery procedure if the aircraft may still be armed. Confirm touchdown and disarm before approaching the aircraft.

## 5 mph simulation

In an isolated SITL workspace, set the Gazebo wind in the copy of [`vip_windy.sdf`](../worlds/vip_windy.sdf) to a steady eastward 5 mph (2.2352 m/s). Use the same PX4 takeoff parameters and native launch settings with the simulated aircraft's namespace.

```xml
<wind>
  <linear_velocity>2.2352 0 0</linear_velocity>
</wind>
```

Record the `vehicle_state` topic and flight console output. Measure height and horizontal drift relative to launch during the five-second hold. Confirm both touchdown and disarm.
