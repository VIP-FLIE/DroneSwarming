# Desktop SITL with a Raspberry Pi companion

In this topology, desktop PX4 SITL and Gazebo Harmonic simulate the controller, vehicle, and sensors. The Pi runs ROS 2 Jazzy and can host the XRCE-DDS Agent on a separately commissioned link. PX4 and `px4_msgs` use v1.17.0. The agent uses v2.4.3. [PX4 v1.17 uXRCE-DDS](https://docs.px4.io/v1.17/en/middleware/uxrce_dds)

| Task | Where to run it |
| --- | --- |
| DDS-only regression and SITL qualification | Run the [local qualification wrappers](../testing/GPS-SOLO-RUNNER.md) on the desktop. The runner uses one isolated container and its own loopback agent. |
| Passive application startup and inspection | Use the [Pi native build](HITL-PI-SETUP.md#build-and-start-the-application) or [arm64 image smoke](PI-DOCKER-DEPLOYMENT.md#check-passive-startup) on the Pi. |
| Remote desktop PX4 client to a Pi agent | Commission the separate desktop-to-Pi test link, PX4 profile, and observer configuration before using this topology for qualification. |
| PX4 on a physical controller with simulated sensors | Follow the [HITL bench prerequisites](HITL-PI-SETUP.md#commission-a-true-hitl-bench). |

## Run the current passive checks

On the desktop, run from the repository root.

```bash
scripts/test-workspace sitl passive
```

On the Pi, build and start the application with `enable_flight_commands:=false`. The passive Pi startup requires only the installed overlays or image. No PX4 process or external network connection is required. Check the three namespaced nodes, disabled flight parameter, and zero setpoint count using the native guide or the image smoke wrapper.

The desktop runner removes the stock simulator link startups that are outside the DDS qualification and preserves PX4 preflight checks and failsafes. The current stock profile blocks active DDS-only flight at its GCS preflight requirement. The standard GUI simulator and tmux wrappers are separate desktop workflows. The qualification runner starts its own PX4, Gazebo, XRCE-DDS Agent and application together. [Integration results](../implementation/GPS-SOLO-INTEGRATION.md#dds-only-px4-sitl)

## Inspect a separately commissioned desktop-to-Pi link

On each host, use `ip -4 -br addr` to find its assigned address. On the desktop, run `ip route get <pi-ip>` and `ping -c 3 <pi-ip>` with the address of the Pi's interface on the dedicated test link. On the Pi, run the same checks against the desktop address. A direct Ethernet pair can use desktop `192.168.50.1/24` and Pi `192.168.50.2/24` when that subnet is unused on both hosts. Assign the link no default gateway.

The remote PX4 client targets the Pi address and the agent's UDP listening port. The default port in the PX4 v1.17 simulator is `8888`. Check the configured port with `ss -lun` on the Pi and confirm a client session in the agent logs. Allow the commissioned port only on the test interface from the expected desktop peer. Keep the Pi DDS participant local using the PX4 participant setting and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` in the Pi ROS terminals. The Pi ROS domain must match the domain of the PX4 DDS participant. UDP XRCE transport and DDS discovery are separate settings. [PX4 v1.17 uXRCE-DDS configuration](https://docs.px4.io/v1.17/en/middleware/uxrce_dds)

With the Pi overlays sourced, run `ros2 topic list` to find the PX4 topics. The full path ending in `/fmu` is the `px4_topic_prefix`. For the unnamespaced PX4 publisher, the status example is:

```bash
ros2 topic echo --once --qos-reliability best_effort /fmu/out/vehicle_status_v1
```

Use the observed `system_id` as `px4_system_id`. Use `namespace` to place the application endpoints and `vehicle_id` to set the stable application identity. For example, the default PX4 prefix `/fmu` and application namespace `/uav_1` produce the application state topic `/uav_1/vehicle_state`. These two prefixes are independent. [Bringup arguments](../../src/drone_bringup/README.md)

Keep commands disabled for inspection. Record the PX4 topic names, controller identity, advancing position/status samples, and matching application state. The isolated qualification wrapper uses its local agent and cannot exercise this remote link. A working remote session establishes connectivity for that setup.
