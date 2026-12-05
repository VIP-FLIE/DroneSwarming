# Raspberry Pi runtime image

`deploy/pi/Dockerfile` builds one ROS 2 Jazzy application instance for 64-bit Ubuntu 24.04 on Raspberry Pi. The entrypoint runs the planner, executor and vehicle control under one namespace as UID 10001. It passes `enable_flight_commands:=false` and submits no mission. It relays container SIGTERM as SIGINT to the Jazzy launcher and waits for its exit. SIGINT triggers the launcher’s child shutdown.

The XRCE-DDS agent and PX4 run outside the image.

## Build on the Pi from a workstation

Run these commands in Bash on a Linux workstation with Docker Buildx and SSH access to a 64-bit Pi running Docker. The SSH account needs permission to use Docker on the Pi.

```bash
read -r -p 'Path to the DroneSwarming checkout: ' repo_dir
cd -- "$repo_dir"
git status --short --branch
read -r -p 'Pi SSH target (user@hostname): ' pi_ssh
read -r -p 'New Docker context name [pi-arm64]: ' pi_context
pi_context=${pi_context:-pi-arm64}
docker context create "$pi_context" --docker "host=ssh://$pi_ssh"
docker --context "$pi_context" version --format '{{.Server.Arch}}'
```

Reuse an existing context by setting `pi_context` to its name. Expect `arm64` from the last command. The workstation reads the build context. The Pi runs the build and stores the resulting image. [Docker contexts](https://docs.docker.com/engine/manage-resources/contexts/) · [Docker over SSH](https://docs.docker.com/engine/security/protect-access/)

```bash
read -r -p 'Local image tag on the Pi [drone-swarming-pi:local]: ' image
image=${image:-drone-swarming-pi:local}
revision=$(git rev-parse HEAD)
test -z "$(git status --porcelain -- src deploy/pi)" &&
  docker --context "$pi_context" buildx build --builder "$pi_context" --platform linux/arm64 --load \
    --build-arg "APP_REVISION=$revision" -f deploy/pi/Dockerfile -t "$image" .
```

| Argument | How to choose it |
| --- | --- |
| `--context` | Selects the Pi Docker engine. To use the current engine and its selected builder, omit both `--context` and `--builder`. |
| `--builder` | Selects the builder for that context, independent of the workstation's previous Buildx selection. |
| `--platform` | Use `linux/arm64` for the Pi image. An amd64 builder uses emulation. |
| `--load` | Loads the built image into the selected Docker engine. |
| `APP_REVISION` | Use the commit for a clean checkout. The test wrapper retrieves the image's source snapshot from Git. |
| `-t` | Assigns the tag used in later commands. |
| `.` | Sends the current checkout as the build context. |

## Build inputs

The builder needs Ubuntu Ports, the Jazzy apt repository, and access to the pinned ROS apt-source and `px4_msgs` sources.

| Input | Pin or evidence |
| --- | --- |
| Ubuntu 24.04 index | `sha256:261d8cb462e9e7dba34577fd5e443220b1d9cc650157958bbab4523a5c5124e2` |
| Ubuntu arm64 manifest | `sha256:0441d7a15b4d567b3e581c598cea45bd2f38cb2834c3b706550c8bebf075064f` |
| Noble ROS apt source | `ros2-apt-source` 1.3.0, SHA-256 `f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296` |
| PX4 ROS interfaces | v1.17.0, Git `86d8239e962f6939e05c3737784f60c02fa884db` |
| Compiler and package manifests | `/usr/share/drone-swarming/build/` in the finished image |
| Application commit | OCI label `org.opencontainers.image.revision` from `APP_REVISION` |

The builder compiles the PX4 interfaces first, then the application dependency closure through `drone_bringup`. Both colcon builds are sequential Release builds with `BUILD_TESTING=OFF` and copied installs.

The runtime uses a fresh copy of the pinned Ubuntu image. `ubuntu-runtime-packages.tsv` pins its direct OS runtime packages. `ros-runtime-packages.tsv` fixes the resolved versions that supply the Jazzy launch and middleware files.

The build copies the selected ROS shared libraries, launch commands, Python modules and resources into the final image with their original paths. `ros-files.sha256` records those files. The two colcon overlays supply the application and PX4 message types.

## Check passive startup

```bash
DOCKER_CONTEXT="$pi_context" ./scripts/test-pi-startup "$image"
DOCKER_CONTEXT="$pi_context" ./scripts/test-pi-torture "$image" --case normal_file_cli
DOCKER_CONTEXT="$pi_context" ./scripts/test-pi-torture "$image"
```

Omit `DOCKER_CONTEXT=...` to use the current Docker engine. Run the checks outside image construction and normal startup.

- Startup checks the three nodes, non-root execution, identity, disabled flight, zero actuation, runtime manifests, and clean SIGTERM shutdown.
- Torture uses the installed runtime and a synthetic DDS peer in a disposable loopback-only container. Omit `--case` for all scenarios. Repeat `--case` to select more than one.
- The torture wrapper uses the committed tests from the current checkout. Check `test-revision.txt` and `cases/replay.json` for the test and image source commits. Read `console.log` and `cases/results.json` for outcomes.
- The native Pi covers execution on arm64. An amd64 host with emulation covers packaging compatibility.

Extract build metadata without starting ROS.

```bash
docker --context "$pi_context" run --rm --network none --platform linux/arm64 \
  --entrypoint cat "$image" \
  /usr/share/drone-swarming/build/{compiler.txt,px4-msgs.tsv,source-packages.tsv,builder-packages.tsv,runtime-packages.tsv,ros-runtime-packages.tsv,ros-files.sha256}
```

## Startup configuration

On the Pi, select the loaded image and run a passive instance with no controller connection.

```bash
read -r -p 'Loaded Pi image tag [drone-swarming-pi:local]: ' image
image=${image:-drone-swarming-pi:local}
docker run --rm --init --network none \
  -e DRONE_NAMESPACE=/bench -e DRONE_VEHICLE_ID=uav_1 "$image"
```

Press Ctrl+C to stop the foreground launch. Set each option as `-e NAME=value` before the image tag.

| Environment variable | Default |
| --- | --- |
| `DRONE_NAMESPACE` | `/uav_1` |
| `DRONE_VEHICLE_ID` | `uav_1` |
| `DRONE_PX4_TOPIC_PREFIX` | `/fmu` |
| `DRONE_PX4_SYSTEM_ID` | `1` |

The entrypoint keeps flight commands disabled for every value of these variables. For telemetry from a Pi-hosted agent, use the [passive Ethernet bench launch](HITL-PI-SETUP.md#inspect-ethernet-telemetry-from-the-container).
