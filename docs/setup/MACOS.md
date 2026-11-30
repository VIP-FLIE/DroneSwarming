# Apple Silicon GUI simulation

This workflow runs the full Gazebo GUI, PX4 SITL, Micro XRCE-DDS Agent, and ROS application in a Linux ARM64 container. Open the container desktop in a Mac browser. Gazebo uses Mesa software rendering inside Docker Desktop. The desktop displays the interactive Gazebo window and the project simulation.

The Mac Compose file extends the Linux simulation service. It uses the same pinned base image, source releases, world, model, server plugins, and launch-time PX4 configuration. Native macOS Gazebo is not required. The container retains the Linux versions of the PX4 simulation plugins.

| Component | Version or configuration |
| --- | --- |
| Ubuntu | 24.04, pinned PX4 image digest from `.env` |
| ROS 2 | Jazzy from the pinned base image |
| Gazebo | Harmonic, Gazebo Sim 8.15.0 from the pinned base image |
| PX4 / `px4_msgs` | v1.17.0 / v1.17.0 |
| Micro XRCE-DDS Agent | v2.4.3, checked during the image build |
| MAVSDK | 4.2.0, source commit verified against `.env` |
| Ruff | 0.17.1 |
| World / vehicle | `vip_windy` / `vip_x500` |
| Wind / simulated battery drain | 5 m/s / 900 armed seconds |

The Mac image adds TigerVNC, noVNC, Openbox, and Mesa display tools. Existing packages are held while those display dependencies are installed, so the desktop layer cannot upgrade the simulation stack. The default Linux image excludes that layer. The Raspberry Pi workflow remains native Ubuntu 24.04.

The Dockerfile builds the pinned MAVSDK source for ARM64. The checksum-verified upstream 4.2.0 Debian 12 ARM64 asset reports a zero-valued CMake package version and fails the repository's `find_package(MAVSDK 4.2.0 EXACT REQUIRED)` check. The Docker build retains that exact version requirement. ROS 2, PX4, Gazebo, and MAVSDK are installed inside Docker on the Mac; the native installer is reserved for the Raspberry Pi.

## Requirements

- Apple Silicon Mac with [Docker Desktop for Mac](https://docs.docker.com/desktop/setup/install/mac-install/) running Linux containers. Select the Apple Silicon installer, complete its first-run setup, and start Docker Desktop before running project commands.
- Docker Compose 2.24.4 or newer. The Mac file uses Compose `!reset` and `!override` tags.
- Git and a browser.
- Native QGroundControl for a flight-enabled SITL session. Follow the [official installation guide](https://docs.qgroundcontrol.com/Stable_V5.1/en/qgc-user-guide/getting_started/download_and_install.html).

Allocate CPU, memory, and disk to Docker Desktop before building. PX4 compilation and software rendering share those resources. Eight CPU cores, 12 GB of memory, and 30 GB of free Docker disk space are starting allocations. Reduce build parallelism or increase memory if a compiler is killed. Gazebo frame rate and simulation real-time factor depend on the Mac and Docker resource limits.

Check Gazebo's real-time factor during mission validation. The application retains its existing mission deadlines; slow simulation can reach a deadline before the vehicle completes the simulated maneuver.

## Build and open the desktop

Run these commands from the repository root in a Mac terminal:

```bash
docker compose version
./scripts/mac-sim up --build
open 'http://localhost:6080/vnc.html?autoconnect=1&resize=scale'
```

The build selects `linux/arm64`, builds MAVSDK from the pinned source commit, and builds the application packages. The desktop starts before PX4 and Gazebo. A blank Openbox desktop is expected until Gazebo starts. The browser receives the actual Linux application windows through noVNC. CPU software rendering is enabled only in the Mac service.

The desktop HTTP port is published on Mac loopback only. The VNC server listens on container loopback and has no published port. Keep the Mac Compose port bindings as written.

## Build the workspace and start a run

Create one run ID and print the export command:

```bash
export DRONE_RUN_ID="$(./scripts/new-run)"
printf 'export DRONE_RUN_ID=%q\n' "$DRONE_RUN_ID"
./scripts/mac-sim shell colcon build --symlink-install --cmake-args -DBUILD_TESTING=ON
```

Copy the printed export command into each additional Mac terminal. Run the commands below in separate terminals with that same ID.

Terminal 1 starts the DDS Agent:

```bash
./scripts/mac-sim shell /workspace/scripts/xrce-agent
```

Terminal 2 starts PX4 and the full Gazebo GUI:

```bash
./scripts/mac-sim shell /workspace/scripts/px4-sitl
```

Open the browser desktop and confirm that Gazebo displays the grid, sky, and project X500. The default world retains 5 m/s wind. The model, physics, sensors, world plugins, and PX4 failsafes use the existing configuration. The Mac service retains the Ogre 2 renderer and starts Gazebo with its GUI enabled.

The existing world, model, and battery environment overrides also apply to `mac-sim shell`. Select the stock PX4 world and X500 for a separate run with:

```bash
PX4_GZ_WORLD=default PX4_GZ_MODEL=x500 \
  ./scripts/mac-sim shell /workspace/scripts/px4-sitl
```

## Connect native QGroundControl

Start QGroundControl on the Mac. In **Application Settings > Comm Links**, add a UDP link with these settings:

| Setting | Value |
| --- | --- |
| Name | `DroneSwarming Docker` |
| Type | UDP |
| Listening port | `14551` |
| Target host | `127.0.0.1` |
| Target port | `18570` |

Connect that link. A separate listening port avoids a conflict with QGroundControl's default UDP auto-connect listener on 14550. The Mac service publishes UDP 18570 on loopback. PX4 learns the ground-station address and port from incoming packets and replies over that link. Its existing stream configuration remains active. The [QGroundControl communication-link guide](https://docs.qgroundcontrol.com/Stable_V5.1/en/qgc-user-guide/settings_view/comm_links.html) describes manual link creation.

The application mission link remains inside the container on UDP 14540, and the DDS Agent remains inside the container on UDP 8888. Confirm that QGroundControl displays the simulated vehicle and updating telemetry before enabling application flight commands. Run `mavlink status` in the PX4 console to inspect the ground-station connection.

## Launch the application and submit missions

Terminal 3 starts the application with flight commands disabled for inspection:

```bash
./scripts/mac-sim shell ros2 launch drone_bringup single_vehicle.launch.py \
  enable_flight_commands:=false
```

Terminal 4 inspects the graph:

```bash
./scripts/mac-sim shell ros2 topic echo --once /vehicle_state
./scripts/mac-sim shell ros2 action list
```

For a controlled SITL mission, stop the flight-disabled launch and start the flight-enabled application in terminal 3:

```bash
./scripts/mac-sim shell ros2 launch drone_bringup single_vehicle.launch.py \
  enable_flight_commands:=true
```

Open a sourced shell in terminal 4:

```bash
./scripts/mac-sim shell
```

Run the mission command from the root [simulation flight procedure](../../README.md#simulation-flight-procedure) in that shell. The application namespace, PX4 topic prefix, mission endpoint, flight limits, and cancellation behavior use the existing application defaults. Follow the [landing procedure](LINUX.md#stop-a-flight) before stopping ROS or the container.

## Tests, logs, and lifecycle

Run the workspace tests from the Mac terminal:

```bash
./scripts/mac-sim shell colcon test
./scripts/mac-sim shell colcon test-result --verbose
```

`scripts/mac-sim shell` sources ROS 2, the PX4 message overlay, and the application overlay. It records terminal transcripts and exit statuses inside `run-logs/<run-id>/console`. ROS logs and PX4 ULogs use the existing run directory layout.

| Command | Action |
| --- | --- |
| `./scripts/mac-sim up` | Start the desktop and wait for display and HTTP readiness. |
| `./scripts/mac-sim up --build` | Rebuild the image and start the desktop. |
| `./scripts/mac-sim build` | Rebuild the Mac image without starting it. |
| `./scripts/mac-sim shell` | Open a sourced container shell after `up`. |
| `./scripts/mac-sim logs` | Read desktop service logs. |
| `./scripts/mac-sim stop` | Stop the Mac container. |
| `./scripts/mac-sim down` | Remove the Mac container and network. |

The Mac service has its own Compose project, image tag, container name, and ARM64 build volumes. It does not use the Linux NVIDIA service or its build outputs. After rebuilding an image with changed dependencies or interfaces, rebuild the workspace with `./scripts/mac-sim shell colcon build --symlink-install` to refresh the persistent build volumes.

## Rendering and connection checks

Inspect the renderer with:

```bash
./scripts/mac-sim shell glxinfo -B
```

Mesa software rendering should report an OpenGL core profile compatible with Ogre 2. Gazebo documents its OpenGL requirements and [software rendering settings](https://gazebosim.org/docs/harmonic/troubleshooting/#unable-to-create-the-rendering-window). Do not change the shared world or server configuration to work around a Mac display issue. Read `./scripts/mac-sim logs` for desktop failures and the PX4 terminal for Gazebo errors.

If QGroundControl shows no vehicle, check that the manual UDP link is connected to `127.0.0.1:18570`, that its listening port is free, and that PX4's `mavlink status` reports a partner. All ROS nodes, Gazebo processes, PX4, and the DDS Agent share the container network. They do not require Docker Desktop host networking or cross-host ROS discovery.

## Validation status

Validation on November 20, 2026 used an x86 host with the Mac desktop image built for `linux/amd64`:

| Check | Result |
| --- | --- |
| Workspace tests | 154 passed, zero failures or skips |
| Existing Debian package versions | All 1,546 versions matched the normal image |
| GUI renderer | Mesa 25.2.8 software rendering, OpenGL core profile 4.5 |
| Project simulation | Full Gazebo window displayed `vip_windy` and the project X500 |
| DDS integration | Valid position, velocity, battery, and geographic telemetry with flight commands disabled |
| Ground-station routing | A test heartbeat through the published UDP port received PX4 system 1 telemetry |
| Mac launcher | Configuration overrides, run metadata, transcripts, and child exit status passed |
| Desktop lifecycle | Display failure stopped the container; restart returned to healthy status |
| Pi installer | Container execution rejected before package installation |

The pinned ARM64 base image independently reported Gazebo Sim 8.15.0 and DDS Agent 2.4.3 under emulation. The complete Apple Silicon GUI flight workflow and native Raspberry Pi workspace build require validation on those machines. Opening native Gazebo demo worlds establishes native rendering availability; it does not validate the container renderer, project plugins, or PX4 links.


## Isolated test containers

The [verification tiers](../testing/README.md#isolated-verification-tiers) run package tests,
synthetic ROS cases, and headless PX4 SITL in separate containers. The headless tier uses software
rendering and writes reports, telemetry and ULogs to the checkout's ignored `run-logs/` directory.
