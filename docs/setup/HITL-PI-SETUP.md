# Raspberry Pi native build

The native build uses Ubuntu 24.04 on arm64 with ROS 2 Jazzy.

## Install from a terminal

From a DroneSwarming checkout on the Pi, run the installer as the account that will use the workspace. Use a terminal with no ROS workspaces sourced. The installer requires Internet access and prompts for `sudo` credentials when needed.

```bash
./scripts/install-pi
```

The installer configures the required apt repositories, installs ROS Base and build tools, builds the pinned MAVSDK and Micro XRCE-DDS Agent releases, and builds the PX4 message and DroneSwarming workspaces. The deployment build uses one package at a time with two compiler jobs and excludes application tests. The installer checks package discovery and shared libraries without starting any flight processes.

Each run writes a transcript to `run-logs/pi-setup-*.log`. If a stage fails, follow its recovery message and rerun the same command. Reruns check installed packages and reuse successful builds when their inputs and required outputs match. Existing dependency checkouts must match the project pins. Builds made before the installer recorded their inputs run once to establish those records.

Load the workspace in a fresh terminal from the checkout root:

```bash
source install/setup.bash
```

Controller links and aircraft settings require the [deployment record](#record-the-aircraft-deployment). Use the [qualification workspace](#build-and-test-the-qualification-workspace) for the test-enabled build.

## Manual setup

Before installing packages, add `noble-updates noble-backports` to the `Suites:` line in `/etc/apt/sources.list.d/ubuntu.sources`. Then update and upgrade the Ubuntu packages:

```bash
sudo apt update
sudo apt upgrade
```

Install [ROS 2 Jazzy Base](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), `colcon`, Git, CMake, and Make before building the overlays.

## Install GCC

Install the GNU C and C++ compilers. The project uses `gcc` for C and `g++` for C++.

```bash
sudo apt install -y g++
gcc --version
g++ --version
```

Run DroneSwarming build commands from the root of the checkout you want to build. Source `.env` in each build terminal:

```bash
source ./.env
export CC CXX
source /opt/ros/jazzy/setup.bash
```

The `.env` file sets `CC=gcc` and `CXX=g++`. Export both variables before building so CMake selects GCC.

## Install and initialize `rosdep`

`rosdep` reads ROS package manifests and installs missing system and ROS dependencies. Install the Ubuntu package, initialize the default rosdep sources list, and download the dependency rules:

```bash
sudo apt install -y python3-rosdep
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
rosdep --version
```

Run `sudo rosdep init` once on the Raspberry Pi. The file check skips initialization when the default sources list already exists. Run `rosdep update` as the regular user, without `sudo`.

`rosdep install` must run from a workspace directory and use that workspace's `src` directory. It reads each package's `package.xml`, skips packages found in source with `--ignore-src`, and installs the external dependencies listed by the manifests. It does not build ROS packages.

## Build `px4_msgs`

PX4 firmware and `px4_msgs` must use matching releases. The project pins both to v1.17.0 in `.env`. PX4 documents this requirement in the [v1.17 ROS 2 guide](https://docs.px4.io/v1.17/en/ros2/user_guide).

```bash
mkdir -p "$HOME/px4_ros2/src"
cd "$HOME/px4_ros2/src"
git clone --depth 1 --branch "$PX4_MSGS_VERSION" \
  https://github.com/PX4/px4_msgs.git
cd "$HOME/px4_ros2"
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y \
  --dependency-types build --dependency-types build_export \
  --dependency-types buildtool --dependency-types buildtool_export \
  --dependency-types exec
MAKEFLAGS=-j2 colcon build --symlink-install --executor sequential \
  --cmake-args -DBUILD_TESTING=OFF
```

Source the PX4 message overlay before building DroneSwarming:

```bash
source "$HOME/px4_ros2/install/setup.bash"
```

## Build Micro XRCE-DDS Agent

The PX4 v1.17 client requires Micro XRCE-DDS Agent v2.4.3. PX4 documents the standalone source build in the [uXRCE-DDS guide](https://docs.px4.io/v1.17/en/middleware/uxrce_dds).

```bash
mkdir -p "$HOME/src"
cd "$HOME/src"
git clone --depth 1 --branch "$MICRO_XRCE_DDS_AGENT_VERSION" \
  https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent
cmake -S . -B build
cmake --build build --parallel 2
sudo cmake --install build
sudo ldconfig
```

## Install MAVSDK for onboard missions

Vehicle control requires MAVSDK 4.2.0 and the Ubuntu `libjsoncpp-dev` package in addition to the DDS dependencies. Run the Pi-only native installer from the DroneSwarming checkout before building the application:

```bash
source ./.env
sudo env CC="$CC" CXX="$CXX" bash ./scripts/install-mavsdk-pi \
  "$MAVSDK_VERSION" "$MAVSDK_SOURCE_REVISION"
```

The installer requires native arm64 Ubuntu 24.04 and rejects containers. It installs `libjsoncpp-dev` and builds MAVSDK from the source commit pinned in `.env`, with two compiler jobs and MAVSDK's server and test targets disabled. The source build installs under `/usr/local` and updates the linker cache. Mac and x86 development environments install MAVSDK during the Docker image build. The native arm64 build and hardware/HITL flight remain unvalidated; this guide defines the build environment.

Native missions require both DDS and MAVLink. Configure a flight-controller MAVLink telemetry link to the Pi and pass its URL as `mission_connection_url`. For a dedicated serial MAVLink port, use `serial:///dev/ttyAMA0:921600` with the actual device and configured baud rate. DDS and MAVLink cannot independently open the same serial device; use separate ports or a configured router. Verify `px4_system_id` matches on both links. See the [mission connection contract](../architecture/PX4-ONBOARD-MISSIONS.md).

## Build the deployment workspace

Use the same reviewed DroneSwarming commit as the desktop container. Start from a fresh checkout and run the build from its root in a terminal with only the ROS and PX4 message underlays sourced. The build runs one package at a time with two Make jobs.

```bash
source ./.env
export CC CXX
source /opt/ros/jazzy/setup.bash
source "$HOME/px4_ros2/install/setup.bash"

rosdep install --from-paths src --ignore-src --rosdistro jazzy -y \
  --dependency-types build --dependency-types build_export \
  --dependency-types buildtool --dependency-types buildtool_export \
  --dependency-types exec
MAKEFLAGS=-j2 colcon build --symlink-install --executor sequential \
  --cmake-args -DBUILD_TESTING=OFF
```

This build excludes application test targets and application test dependency types. The Jazzy underlay's `ament_cmake_ros` package still requires GoogleTest support during ROS interface generation.

## Build and test the qualification workspace

Run this build on a qualification Pi installation from the same checkout and in a fresh terminal. Keep the commissioned runtime on the deployment install prefix.

```bash
source ./.env
export CC CXX
source /opt/ros/jazzy/setup.bash
source "$HOME/px4_ros2/install/setup.bash"

sudo apt install -y python3-venv
python3 -m venv "$HOME/.venvs/drone-swarming-ruff"
"$HOME/.venvs/drone-swarming-ruff/bin/python" -m pip install "ruff==${RUFF_VERSION}"
export PATH="$HOME/.venvs/drone-swarming-ruff/bin:$PATH"
ruff --version

rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
MAKEFLAGS=-j2 colcon --log-base log/qualification build \
  --build-base build/qualification --install-base install/qualification \
  --symlink-install --executor sequential --cmake-args -DBUILD_TESTING=ON
source install/qualification/setup.bash
colcon --log-base log/qualification-test test \
  --build-base build/qualification --install-base install/qualification --executor sequential
colcon test-result --test-result-base build/qualification --verbose
```

## Record the deployment build

Source the deployment overlay in a fresh terminal. Save the build logs and the following outputs with the [qualification record](../testing/SINGLE-DRONE-READINESS.md#qualification-sequence-and-acceptance-evidence).

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/px4_ros2/install/setup.bash"
source install/setup.bash

git rev-parse HEAD
git -C "$HOME/px4_ros2/src/px4_msgs" rev-parse HEAD
git -C "$HOME/src/Micro-XRCE-DDS-Agent" rev-parse HEAD
cat .env
dpkg --print-architecture
gcc --version
grep '^MAVSDK_DIR:' build/vehicle_control/CMakeCache.txt
ldconfig -p | grep 'libmavsdk\.so'
for package in vehicle_control mission_execution; do
  executable="install/$package/lib/$package/${package}_node"
  readelf -h "$executable"
  ldd "$executable"
done
```

Require an arm64 installation, AArch64 ELF headers, and no unresolved shared libraries. Confirm that `vehicle_control_node` uses the MAVSDK library from the pinned native install and record the effective PX4 release from the connected controller during supervised bench qualification.

Record the effective `px4_topic_prefix` and `px4_system_id` during supervised bench qualification with
flight commands disabled. Save the resolved DDS command and acknowledgment endpoints. Substitute the
configured prefix for `/fmu` in these commands.

```bash
ros2 topic info /fmu/in/vehicle_command --verbose
ros2 topic info /fmu/out/vehicle_command_ack --verbose
```

Record the startup value of `px4_command_transport`. It defaults to `topic`. For a separately
qualified service deployment, record discovery of `<px4_topic_prefix>/vehicle_command` with
`ros2 service list -t` while flight commands are disabled.
[PX4 command exchanges](../implementation/03-px4-command-transactions.md)

## Record the aircraft deployment

The Pi deployment starts the Micro XRCE-DDS Agent and the `vehicle_control_node`,
`mission_execution_node`, and `mission_planner` processes through
`single_vehicle.launch.py`. Start the application with the `native` profile and
`enable_flight_commands:=false`. Use the deployment overlay for every service. Configure service
restarts with the same disabled startup setting. Preserve PX4 mode and require a new authorization
and a fresh goal after an application restart. Keep the independent pilot link available during
companion or ROS loss.

Attach one record per airframe to its flight card. Save the build record, effective launch
arguments, PX4 parameter export, and measured workload together.

| Record | Required fields |
| --- | --- |
| Aircraft identity | Airframe and flight-controller serials, application namespace and vehicle ID, PX4 system ID, XRCE client key and DDS prefix, MAVLink endpoint and physical interface. |
| Link qualification | DDS endpoint and expected controller, MAVLink endpoint and expected controller, reconnect result for each link, independent pilot recovery channel. |
| Process configuration | Node and Agent commands, service restart policy, working directories, effective permissions, release revision, and build and configuration hashes. |
| Resource budget | Measured peak RSS/PSS, CPU, scheduling and publication gaps, storage use and I/O, network traffic, temperature, throttling, and power during prolonged workload and reconnects. |
| Log retention | Actual log directories, space budget, retention or rotation policy, timestamps, and link to the latest revision and parameter export. |
| Operating envelope | Surveyed landing/recovery areas and altitude datum, tested payload and weather, battery reserve, expected recovery mode, landed/disarmed evidence, and operator observations. |

The [headless recovery profile](../testing/README.md#px4-recovery-scenarios) uses
simulation-only parameters and deadlines. Record the approved values from the commissioned aircraft
and apply the [qualification gates](../testing/SINGLE-DRONE-READINESS.md#qualification-sequence-and-acceptance-evidence).
