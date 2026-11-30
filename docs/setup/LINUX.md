# Linux setup

The primary workflow targets Ubuntu 24.04. ROS 2 Jazzy, PX4 SITL, Gazebo Harmonic, the XRCE-DDS Agent, and `px4_msgs` run inside the project container. QGroundControl runs on the host.

Apple Silicon Macs use the separate [Mac GUI simulation setup](MACOS.md). Windows Docker Desktop/WSL2 workflows are untested. This guide uses Ubuntu 24.04 with Docker Engine and QGroundControl.

The native companion-computer workflow targets 64-bit Raspberry Pi systems running Ubuntu 24.04. Follow the [Raspberry Pi guide](HITL-PI-SETUP.md) for the native deployment and qualification builds.

## Requirements

- Ubuntu 24.04 desktop
- Docker Engine and the Docker Compose plugin
- The `script` command from `util-linux` for host terminal transcripts
- NVIDIA Container Toolkit configured for Docker
- QGroundControl
- An X11 desktop session, or a Wayland session with XWayland enabled

The simulation container uses the host NVIDIA GPU for Gazebo rendering. Install the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html), then configure Docker and restart its daemon:

```bash
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

The NVIDIA display driver remains installed on the host; ROS 2, PX4, Gazebo, and the XRCE-DDS Agent run in the container.

Install Docker Engine with the [Ubuntu instructions](https://docs.docker.com/engine/install/ubuntu/). The host does not need ROS 2 or PX4.

Install `util-linux` if the `script` command is missing:

```bash
sudo apt install util-linux
```

## Install QGroundControl

QGroundControl runs on the Ubuntu host and receives simulated PX4 telemetry over MAVLink UDP port 14550. Download the stable Linux AppImage for your architecture from the [official QGroundControl installation guide](https://docs.qgroundcontrol.com/Stable_V5.1/en/qgc-user-guide/getting_started/download_and_install.html).

Install the AppImage runtime dependencies listed by QGroundControl:

```bash
sudo apt install libfuse2 libxcb-xinerama0 libxkbcommon-x11-0 libxcb-cursor0
```

Save the downloaded file as `~/Downloads/QGroundControl.AppImage`, then make it executable and run it:

```bash
chmod +x ~/Downloads/QGroundControl.AppImage
~/Downloads/QGroundControl.AppImage
```

For USB or serial telemetry on a physical vehicle, follow the guide's additional serial-port and ModemManager instructions.

## Enable Gazebo display access

Gazebo Harmonic uses Qt's `xcb` backend to display its GUI. On Wayland, the GUI connects through XWayland. This uses the same container setup on Wayland and X11 sessions. Gazebo documents `xcb` as the workaround for Wayland GUI issues ([Gazebo Harmonic troubleshooting](https://gazebosim.org/docs/harmonic/troubleshooting/#wayland-issues)).

The container runs as root. `scripts/sim` grants the root user display access before starting the container and revokes it after `stop` or `down`. It queries the X access list after each change to confirm the `SI:localuser:root` entry. If X access control is disabled, the script reports that display access remains open to all clients. Use `scripts/sim` for container lifecycle commands. Direct Docker or Docker Compose stop and removal commands bypass the display access cleanup.

The script uses `xhost` from Ubuntu's `x11-xserver-utils` package. Install the package if `xhost` is missing:

```bash
sudo apt install x11-xserver-utils
```

## Build the image

The shell and process wrappers start the simulation service and build its image when the image is missing. They do not rebuild an existing image automatically. To rebuild after Dockerfile or container dependency changes, run this from the repository root:

```bash
./scripts/sim up --build -d simulation
```

### Optional useful flags

- `--progress=plain` prints full build output, including Dockerfile command traces. Example: `./scripts/sim --progress=plain up --build -d simulation`.

The build uses PX4's Ubuntu 24.04, ROS 2 Jazzy, and Gazebo Harmonic toolchain image, pinned by OCI digest. It builds PX4 SITL and `px4_msgs` from matching `v1.17.0` tags. The Dockerfile installs the checksum-verified MAVSDK 4.2.0 package on amd64 and builds the pinned source commit inside arm64 images before building the application packages with `colcon`.

The container is named `swarm-sim`.

Docker Compose mounts the host `src/` directory at `/workspace/src`. Edit source files with the host editor. Existing Python modules and launch files are available to new processes without rebuilding the image. Rebuild C++ packages in the container after C++ changes:

```bash
colcon build --symlink-install
```

## Container lifecycle

Run these commands from the repository root.

| Action | Command | Effect |
|---|---|---|
| Stop | `./scripts/sim stop` | Stops the container and revokes display access. |
| Start | `./scripts/sim start` | Starts a stopped container and grants display access. |
| Restart | `./scripts/sim restart` | Restarts the container and grants display access. |
| Rebuild | `./scripts/sim up --build -d simulation` | Rebuilds the image and starts the simulation container. Use after Dockerfile or container dependency changes. |
| Shut down | `./scripts/sim down` | Stops and removes the container, then revokes display access. The image and source files remain. |

## Start the application and simulation

Start QGroundControl on the host and leave it open. PX4 sends its ground-station link on UDP port 14550, and QGroundControl listens on that port by default when UDP auto-connect is enabled. If no vehicle appears, check QGroundControl's [UDP auto-connect setting](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/settings_view/comm_links.html). After PX4 starts, confirm that QGroundControl shows the simulated vehicle and updating telemetry.

Run `./scripts/tmux-session start` from a host terminal to build the workspace and start the simulation service, XRCE-DDS Agent, and PX4 SITL with Gazebo in the four-pane session. Run `./scripts/tmux-session` to build the workspace and open four sourced container Bash shells for manual startup. Pane 3 accepts ROS 2 CLI and flight-test commands. Each new session builds every workspace package, including `flight_test`. Follow the [tmux simulation session guide](../development/TMUX.md) for pane controls and the [simulation flight procedure](../../README.md#simulation-flight-procedure) for launch and mission commands. The container uses host networking for the PX4 MAVLink connection to QGroundControl.

## Stop a flight

Request landing from a sourced container shell while the application is running:

```bash
ros2 action send_goal /mission_execution/land swarm_interfaces/action/Land \
  "{timeout_sec: 60.0}" --feedback
ros2 topic echo /vehicle_state --once
```

Use the application namespace in both endpoint paths when namespaced. Confirm a successful landing result and fresh state with `landed: true` and `armed: false`. If the application cannot confirm landing, use QGroundControl's landing control and verify touchdown and disarming there.

After landing, press Ctrl-C in the launch shell and use [Container lifecycle](#container-lifecycle) to stop the container. Ctrl-C stops ROS processes; an uploaded PX4 mission can continue after those processes exit.


## Isolated test containers

The [verification tiers](../testing/README.md#isolated-verification-tiers) run package tests,
synthetic ROS cases, and headless PX4 SITL in separate containers. The headless tier uses software
rendering and writes reports, telemetry and ULogs to the checkout's ignored `run-logs/` directory.
