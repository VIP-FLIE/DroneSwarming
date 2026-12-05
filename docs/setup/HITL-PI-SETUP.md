# Raspberry Pi native setup and flight-controller bench testing

Use Ubuntu 24.04 on arm64, ROS 2 Jazzy, PX4 and `px4_msgs` v1.17.0, and Micro XRCE-DDS Agent v2.4.3. For a built image, start at [Ethernet telemetry](#inspect-ethernet-telemetry-from-the-container). [Build the Pi image](PI-DOCKER-DEPLOYMENT.md)

Desktop PX4 SITL runs the flight stack and simulator on the desktop. Moving the ROS application to a Pi leaves PX4 in SITL. A hardware-in-the-loop (HITL) bench runs PX4 on the physical flight controller with simulated sensor input. [Desktop SITL with a Pi](pi-desktop-sim.md) · [PX4 v1.17 HITL](https://docs.px4.io/v1.17/en/simulation/hitl)

## Install the native build dependencies

Install ROS Base for Jazzy, then run the remaining commands on the Pi. Confirm `uname -m` prints `aarch64`. Start from the root of a copy of the reviewed application revision. [ROS 2 Jazzy Ubuntu packages](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)

```bash
read -r -p 'Path to the DroneSwarming checkout: ' repo_dir
cd -- "$repo_dir"
uname -m
git rev-parse HEAD
sudo apt update
sudo apt install build-essential cmake git python3-colcon-common-extensions python3-rosdep
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
source ./.env
export CC CXX
source /opt/ros/jazzy/setup.bash
```

The repository's `.env` supplies the compiler names and version pins. Run `rosdep update` as the regular user. This passive build uses `BUILD_TESTING=OFF`. The [qualification guide](../testing/GPS-SOLO-RUNNER.md) covers test dependencies and execution separately.

## Build the message overlay

Choose a new workspace for the pinned messages. [PX4 v1.17 ROS 2 guide](https://docs.px4.io/v1.17/en/ros2/user_guide)

```bash
read -r -p 'Path for the PX4 message workspace: ' px4_workspace
mkdir -p "$px4_workspace/src"
git clone --depth 1 --branch "$PX4_MSGS_VERSION" \
  https://github.com/PX4/px4_msgs.git "$px4_workspace/src/px4_msgs"
(
  cd -- "$px4_workspace" || exit 1
  test "$(git -C src/px4_msgs rev-parse HEAD)" = 86d8239e962f6939e05c3737784f60c02fa884db &&
    rosdep install --from-paths src --ignore-src --rosdistro jazzy -y \
      --dependency-types build --dependency-types build_export \
      --dependency-types buildtool --dependency-types buildtool_export \
      --dependency-types exec &&
    colcon build --executor sequential --cmake-args -DBUILD_TESTING=OFF
)
```

## Build and start the application

Run from the same application checkout. Use the selected package paths for `rosdep` and `--packages-up-to drone_bringup` for colcon. The launch package pulls in the planner, executor, controller, shared geometry, and interfaces. The explicit build, install, and log paths keep this build separate from existing overlays.

```bash
source "$px4_workspace/install/setup.bash"
rosdep install --from-paths src/drone_bringup src/mission_planner \
  src/mission_execution src/vehicle_control src/swarm_geometry src/swarm_interfaces \
  --ignore-src --skip-keys px4_msgs --rosdistro jazzy -y \
  --dependency-types build --dependency-types build_export \
  --dependency-types buildtool --dependency-types buildtool_export \
  --dependency-types exec
colcon --log-base log/pi-native build --executor sequential \
  --build-base build/pi-native --install-base install/pi-native \
  --packages-up-to drone_bringup --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
source install/pi-native/setup.bash
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch drone_bringup single_vehicle.launch.py \
  namespace:=/uav_1 vehicle_id:=uav_1 px4_topic_prefix:=/fmu px4_system_id:=1 \
  enable_flight_commands:=false
```

The launch starts three nodes with no controller attached. In a second Pi terminal, run from the same checkout and source the same overlays and discovery settings.

```bash
read -r -p 'Path to the PX4 message workspace: ' px4_workspace
source /opt/ros/jazzy/setup.bash
source "$px4_workspace/install/setup.bash"
source install/pi-native/setup.bash
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 node list
ros2 param get /uav_1/vehicle_control enable_flight_commands
ros2 topic echo --once /uav_1/vehicle_state
```

Expect `/uav_1/vehicle_control`, `/uav_1/mission_execution`, and `/uav_1/mission_planner`. The flight parameter is `false`. Without controller telemetry, the state reports invalid position and zero setpoint publications. Press Ctrl+C in the launch terminal to stop all three nodes. The [image smoke probe](PI-DOCKER-DEPLOYMENT.md#check-passive-startup) independently observes commands, setpoints, heartbeats, and process exit for a built image.

## Commission a true HITL bench

For a DDS bench with a Pixhawk 6X, use PX4 v1.17.0 and its Simulation-in-Hardware (SIH) Quadcopter X airframe. Remove the propellers and isolate propulsion power. External HITL with jMAVSim or Gazebo Classic requires a separate MAVLink sensor link outside this qualification path. A Pixhawk 6X SIH run is pending. [PX4 v1.17 SIH](https://docs.px4.io/v1.17/en/sim_sih/) · [PX4 v1.17 HITL](https://docs.px4.io/v1.17/en/simulation/hitl)

In the PX4 shell, check the firmware version, simulated devices, and client settings. Use the PX4 SIH airframe setup for your board, then check module status again after reboot.

```text
ver all
pwm_out_sim status
sensor_baro_sim status
sensor_gps_sim status
sensor_mag_sim status
param show SYS_AUTOSTART
param show UXRCE_DDS_CFG
param show UXRCE_DDS_AG_IP
param show UXRCE_DDS_PRT
param show UXRCE_DDS_DOM_ID
param show UXRCE_DDS_PTCFG
uxrce_dds_client status
```

Assign unique IPv4 addresses on a dedicated subnet. Configure the controller's address using the PX4 Ethernet procedure. [PX4 v1.17 Ethernet setup](https://docs.px4.io/v1.17/en/advanced_config/ethernet_setup.html)

On a Pi with no address assigned on the bench interface, set a temporary address for this session. Use the dedicated Ethernet interface and an unused IPv4 address with the subnet prefix.

```bash
ip -br link
read -r -p 'Dedicated Pi Ethernet interface: ' pi_interface
read -r -p 'Pi IPv4 address with prefix length: ' pi_cidr
sudo ip link set dev "$pi_interface" up
sudo ip address add "$pi_cidr" dev "$pi_interface"
```

Use the Pi's Ethernet address as the controller's destination. Verify that the route to the Pixhawk uses the bench interface.

```bash
ip -4 -br addr
read -r -p 'Pixhawk Ethernet IPv4 address: ' px4_ip
ip route get "$px4_ip"
read -r -p 'Pi Ethernet IPv4 address: ' pi_ip
python3 -c 'import ipaddress, sys; print(int.from_bytes(ipaddress.IPv4Address(sys.argv[1]).packed, "big", signed=True))' "$pi_ip"
```

Set the Ethernet source configuration on the board using the values below. Use `param set NAME VALUE` in the PX4 shell and reboot after changes. Preserve the board's commissioned arming and failsafe settings. [PX4 v1.17 uXRCE-DDS](https://docs.px4.io/v1.17/en/middleware/uxrce_dds)

| Parameter | Value |
| --- | --- |
| `UXRCE_DDS_CFG` | `1000` for Ethernet |
| `UXRCE_DDS_AG_IP` | Signed integer printed for the Pi Ethernet address |
| `UXRCE_DDS_PRT` | Agent UDP port, default `8888` |
| `UXRCE_DDS_DOM_ID` | DDS domain shared by PX4, the application, and inspection commands |
| `UXRCE_DDS_PTCFG` | `1` restricts DDS messages to the Pi |

## Start the Pi UDP agent

Use the installed Micro XRCE-DDS Agent v2.4.3. For a Pi without the agent, build the standalone release outside the application image. [eProsima v2.4.3 installation](https://micro-xrce-dds.docs.eprosima.com/en/v2.4.3/installation.html#installing-the-agent-standalone)

```bash
sudo apt install build-essential cmake git libssl-dev
read -r -p 'New path for the XRCE Agent checkout: ' agent_source
git clone --depth 1 --branch v2.4.3 \
  https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$agent_source"
cmake -S "$agent_source" -B "$agent_source/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$agent_source/build" --parallel 2
sudo cmake --install "$agent_source/build"
sudo ldconfig /usr/local/lib
```

Restrict UDP access to the commissioned link. Confirm one client session in the agent output.

```bash
read -r -p 'XRCE agent UDP port [8888]: ' agent_port
agent_port=${agent_port:-8888}
MicroXRCEAgent udp4 -p "$agent_port"
```

## Inspect Ethernet telemetry from the container

In a second Pi terminal, launch the image with the host agent's network and shared memory. Pass the commissioned domain and controller identity. The entrypoint disables flight commands.

```bash
read -r -p 'Loaded Pi image tag: ' image
read -r -p 'Application namespace [/uav_1]: ' app_ns
read -r -p 'PX4 topic prefix [/fmu]: ' px4_prefix
read -r -p 'PX4 system ID [1]: ' px4_system_id
read -r -p 'PX4 DDS domain [0]: ' ros_domain
docker run -d --rm --init --name drone-pi-bench --network host --ipc host \
  -e "DRONE_NAMESPACE=${app_ns:-/uav_1}" -e DRONE_VEHICLE_ID=uav_1 \
  -e "DRONE_PX4_TOPIC_PREFIX=${px4_prefix:-/fmu}" \
  -e "DRONE_PX4_SYSTEM_ID=${px4_system_id:-1}" \
  -e "ROS_DOMAIN_ID=${ros_domain:-0}" -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp "$image"
```

In the same Pi terminal, use Jazzy and the [native overlays](#build-and-start-the-application) for ROS CLI inspection. The runtime image includes `ros2 launch`. The host CLI supplies the topic and parameter commands.

```bash
read -r -p 'Path to the PX4 message workspace: ' px4_workspace
read -r -p 'Path to the DroneSwarming checkout: ' repo_dir
source /opt/ros/jazzy/setup.bash
source "$px4_workspace/install/setup.bash"
source "$repo_dir/install/pi-native/setup.bash"
export ROS_DOMAIN_ID=${ros_domain:-0} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 topic list
ros2 topic echo --once --qos-reliability best_effort "${px4_prefix:-/fmu}/out/vehicle_status_v1"
ros2 topic echo --qos-reliability best_effort --field timestamp \
  "${px4_prefix:-/fmu}/out/vehicle_local_position_v1"
```

Press Ctrl+C after observing fresh position samples. Inspect the application and close the bench from the Pi host.

```bash
ros2 param get "${app_ns:-/uav_1}/vehicle_control" enable_flight_commands
ros2 topic echo --once "${app_ns:-/uav_1}/vehicle_state"
```

```bash
docker stop drone-pi-bench
```

Record the firmware revision, SIH sensor and estimator status, client session, advancing timestamps, matching system ID, and passive app state. Use the [physical-flight commissioning gates](PHYSICAL-FLIGHT.md) for an airframe with real sensors and actuators.
