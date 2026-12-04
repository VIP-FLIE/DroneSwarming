# Linux setup

The development environment targets Ubuntu 24.04 with Docker Engine and the Docker Compose plugin. The image contains ROS 2 Jazzy, PX4 SITL and matching `px4_msgs` v1.17.0, Gazebo Harmonic, and Micro XRCE-DDS Agent v2.4.3. Install Docker Engine and Compose on the host. [Docker Ubuntu installation guide](https://docs.docker.com/engine/install/ubuntu/)

## Build the image

Run commands from the repository root. Build the `development` service to create the project image using the pins in `.env`. Both Compose services use that same image.

```bash
docker compose build development
```

Use `docker compose up -d development` to start a persistent shell service. `up` creates or starts the named service, and `-d` returns control to the host terminal. The `development` service mounts the checkout at `/workspace` and keeps build, install, and log directories in Compose volumes. Use `docker compose exec development bash` to open another shell in that service. Replace `bash` with a command to execute one program there. [Build and launch the passive app](../usage/SOLO-GPS.md#start-docker-and-inspect-a-passive-app)

Run `docker compose up --build -d development` after changing the Dockerfile or image inputs. For source-only changes, rebuild the overlay in the container with `colcon build --symlink-install` and source `/workspace/install/setup.bash` before restarting the nodes.

## Select a Linux workflow

| Workflow | Entry point | Host requirements |
| --- | --- | --- |
| Development and passive application startup | `docker compose up -d development` | Docker and Compose |
| Isolated package tests, synthetic DDS, and headless SITL | `./scripts/test-workspace` and `./scripts/test-torture` | Docker and the locally built project image |
| Interactive desktop Gazebo and tmux panes | `./scripts/tmux-session` or `./scripts/sim up -d simulation` | Linux desktop session, X11 or XWayland, NVIDIA Container Toolkit, and `xhost`. The tmux workflow also uses `tmux` and the util-linux `script` command. |

The headless runner creates a disposable container and records the exact test inputs. [Qualification commands](../testing/GPS-SOLO-RUNNER.md)

## Start the desktop container

Configure the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html) for Docker. Install the host shell tools with `sudo apt install tmux util-linux x11-xserver-utils`.

```bash
./scripts/sim up -d simulation
./scripts/sim-shell
```

The `simulation` service is named `swarm-sim`. The `sim` wrapper grants root display access for the desktop container. Use it for desktop container lifecycle commands so it can verify the display grant and revoke access after shutdown.

The form is `./scripts/sim [--progress=plain] ACTION [COMPOSE-OPTIONS-AND-SERVICE]`. For example, `./scripts/sim --progress=plain up --build -d simulation` rebuilds and starts the desktop service with plain build output. `./scripts/sim ps simulation` inspects it, and `./scripts/sim stop simulation` stops it and revokes the display grant.

With no arguments, `sim-shell` opens a sourced container shell. With arguments, it runs them in the sourced shell, such as `./scripts/sim-shell ros2 action list -t`. [Desktop session and panes](../development/TMUX.md)

The desktop `px4-sitl` wrapper uses the stock PX4 startup profile. Use the isolated runner for DDS-only qualification. [Simulation workflows](../simulation/HOW-IT-WORKS.md)
