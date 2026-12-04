# Raspberry Pi native setup and flight-controller bench testing

Use Ubuntu 24.04 on arm64, ROS 2 Jazzy, PX4 and `px4_msgs` v1.17.0, and Micro XRCE-DDS Agent v2.4.3. This guide builds the native application and starts it with flight commands disabled. The [Pi runtime image](PI-DOCKER-DEPLOYMENT.md) provides the container alternative.

Desktop PX4 SITL runs the flight stack and simulator on the desktop. Moving the ROS application to a Pi leaves PX4 in SITL. A hardware-in-the-loop (HITL) bench runs PX4 on the physical flight controller with simulated sensor input. [Desktop SITL with a Pi](pi-desktop-sim.md) · [PX4 v1.17 HITL](https://docs.px4.io/v1.17/en/simulation/hitl)

## Install the native build dependencies

Install ROS Base for Jazzy, then run the remaining commands on the Pi. Confirm `uname -m` prints `aarch64`. Start from the root of a copy of the reviewed application revision. [ROS 2 Jazzy Ubuntu packages](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)

```bash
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

Use a fresh `"$HOME/px4_ros2/src/px4_msgs"` directory for the clone. Check the revision against the pin before building. PX4 and ROS must use the same message definitions. [PX4 v1.17 ROS 2 guide](https://docs.px4.io/v1.17/en/ros2/user_guide)

```bash
mkdir -p "$HOME/px4_ros2/src"
git clone --depth 1 --branch "$PX4_MSGS_VERSION" \
  https://github.com/PX4/px4_msgs.git "$HOME/px4_ros2/src/px4_msgs"
(
  cd "$HOME/px4_ros2"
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
source "$HOME/px4_ros2/install/setup.bash"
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
source /opt/ros/jazzy/setup.bash
source "$HOME/px4_ros2/install/setup.bash"
source install/pi-native/setup.bash
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 node list
ros2 param get /uav_1/vehicle_control enable_flight_commands
ros2 topic echo --once /uav_1/vehicle_state
```

Expect `/uav_1/vehicle_control`, `/uav_1/mission_execution`, and `/uav_1/mission_planner`. The flight parameter is `false`. Without controller telemetry, the state reports invalid position and zero setpoint publications. Press Ctrl+C in the launch terminal to stop all three nodes. The [image smoke probe](PI-DOCKER-DEPLOYMENT.md#check-passive-startup) independently observes commands, setpoints, heartbeats, and process exit for a built image.

## Commission a true HITL bench

Use a supported PX4 board, a simulated sensor configuration, and a propeller-free bench with propulsion isolated. Record the board and firmware build, simulator, sensor inputs, timestamp source, and recovery procedure. PX4 v1.17 documents external HITL with jMAVSim or Gazebo Classic. Their simulator link uses MAVLink HIL outside DroneSwarming and falls outside the project's DDS-only qualification. PX4 also documents Simulation-In-Hardware (SIH), which generates simulated sensor data on the flight controller and is a candidate for a DDS-only bench. This project has no qualified configuration for either hardware simulation mode. [PX4 v1.17 HITL](https://docs.px4.io/v1.17/en/simulation/hitl) · [PX4 v1.17 SIH](https://docs.px4.io/v1.17/en/sim_sih/)

For a passive bench connection, the PX4 client and Pi agent must share a commissioned serial link or supported dedicated Ethernet link. Build the standalone v2.4.3 agent separately using the version pinned in `.env` and the PX4 source build instructions. For serial, derive the device name from the Pi's configured controller interface and match the configured baud rate at both ends. For Ethernet, match the destination Pi IP address and agent UDP port. Determine the ROS domain, PX4 topic prefix, and system ID from the actual bench configuration. [PX4 v1.17 uXRCE-DDS](https://docs.px4.io/v1.17/en/middleware/uxrce_dds)

Keep the application launch passive. Record a single agent session, fresh advancing `/fmu/out/vehicle_status_v1` and `/fmu/out/vehicle_local_position_v1` samples under the actual prefix, expected `system_id`, and the namespaced application state. Check that the simulated sensors reach the estimator and that application command, setpoint, and heartbeat counts stay zero. Apply the [physical-flight commissioning gates](PHYSICAL-FLIGHT.md) before proposing any flight-enabled hardware procedure.
