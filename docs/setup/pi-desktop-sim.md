# Desktop SITL with a Raspberry Pi companion

In this topology, desktop PX4 SITL and Gazebo Harmonic simulate the controller, vehicle, and sensors. The Pi runs ROS 2 Jazzy and can host the XRCE-DDS Agent on a separately commissioned link. PX4 and `px4_msgs` use v1.17.0. The agent uses v2.4.3. [PX4 v1.17 uXRCE-DDS](https://docs.px4.io/v1.17/en/middleware/uxrce_dds)

| Task | Where to run it |
| --- | --- |
| DDS-only regression and SITL qualification | Run the [local qualification wrappers](../testing/GPS-SOLO-RUNNER.md) on the desktop. The runner uses one isolated container and its own loopback agent. |
| Passive application startup and inspection | Use the [Pi native build](HITL-PI-SETUP.md#build-and-start-the-application) or [arm64 image smoke](PI-DOCKER-DEPLOYMENT.md#check-passive-startup) on the Pi. |
| Remote desktop PX4 client to a Pi agent | Use the [passive link procedure](#connect-desktop-px4-to-the-pi-agent). |
| PX4 on a physical controller with simulated sensors | Follow the [HITL bench prerequisites](HITL-PI-SETUP.md#commission-a-true-hitl-bench). |

The recorded Pi tests passed passive Gazebo telemetry and a five-step SIH software flight through guarded touchdown. Both tests used a private relay between isolated containers. [Companion test evidence](../implementation/GPS-SOLO-INTEGRATION.md#pi-companion-with-desktop-px4)

## Run the current passive checks

On the desktop, run from the repository root. On the Pi, run the [image startup check](PI-DOCKER-DEPLOYMENT.md#check-passive-startup).

```bash
scripts/test-workspace sitl passive
```

The headless runner uses its own loopback agent and application. For interactive desktop shells, use the [tmux workflow](../development/TMUX.md). [Integration results](../implementation/GPS-SOLO-INTEGRATION.md#dds-only-px4-sitl)

## Connect desktop PX4 to the Pi agent

```bash
ip -4 -br addr
read -r -p 'Peer IPv4 address on the bench link: ' peer_ip
ip route get "$peer_ip"
ping -c 3 "$peer_ip"
```

Use the Pi address as the peer on the desktop and the desktop address as the peer on the Pi. A direct link uses distinct addresses on the same subnet and needs no default gateway.

Start the [Pi UDP agent](HITL-PI-SETUP.md#start-the-pi-udp-agent) and [passive application](HITL-PI-SETUP.md#inspect-ethernet-telemetry-from-the-container). Run `ss -lun` on the Pi and check its port. Restrict UDP access to the bench link and desktop peer.

In the desktop PX4 shell, restart the client with the Pi address. Use the same DDS domain as the Pi. The route to the Pi must be available inside the desktop simulator's network namespace.

For the interactive desktop container, open `./scripts/tmux-session` and run `./scripts/px4-sitl` in the PX4 pane. Use that pane for the PX4 shell commands. [Desktop tmux session](../development/TMUX.md)

```text
uxrce_dds_client stop
uxrce_dds_client start -t udp -h PI_IP -p AGENT_PORT
uxrce_dds_client status
```

Replace `PI_IP` with the Pi address and `AGENT_PORT` with the configured port, usually `8888`. Omit a local XRCE-DDS Agent on the desktop for this check. [PX4 v1.17 uXRCE-DDS configuration](https://docs.px4.io/v1.17/en/middleware/uxrce_dds)

With the Pi overlays sourced, inspect PX4 and application state.

```bash
ros2 topic list
read -r -p 'PX4 topic prefix [/fmu]: ' px4_prefix
read -r -p 'Application namespace [/uav_1]: ' app_ns
ros2 topic echo --once --qos-reliability best_effort "${px4_prefix:-/fmu}/out/vehicle_status_v1"
ros2 topic echo --once "${app_ns:-/uav_1}/vehicle_state"
```

Record the agent session, observed `system_id`, advancing position and status timestamps, and matching application state. Leave flight commands disabled. [Bringup arguments](../../src/drone_bringup/README.md)
