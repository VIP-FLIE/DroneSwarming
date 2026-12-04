# Raspberry Pi runtime image

`deploy/pi/Dockerfile` builds one ROS 2 Jazzy application instance for 64-bit Ubuntu 24.04 on Raspberry Pi. The entrypoint runs the planner, executor and vehicle control under one namespace as UID 10001. It passes `enable_flight_commands:=false` and submits no mission. The XRCE-DDS agent and PX4 run outside the image.

## Build

Build from the repository root at the reviewed integration commit. Docker Buildx needs access to Ubuntu Ports, the Jazzy apt repository, and the pinned ROS apt-source and `px4_msgs` sources. An amd64 builder needs arm64 emulation.

```bash
git status --short --branch
docker buildx build --platform linux/arm64 --load \
  --build-arg APP_REVISION="$(git rev-parse HEAD)" \
  -f deploy/pi/Dockerfile -t drone-swarming-pi:local .
```

| Input | Pin or evidence |
| --- | --- |
| Ubuntu 24.04 index | `sha256:261d8cb462e9e7dba34577fd5e443220b1d9cc650157958bbab4523a5c5124e2` |
| Ubuntu arm64 manifest | `sha256:0441d7a15b4d567b3e581c598cea45bd2f38cb2834c3b706550c8bebf075064f` |
| Noble ROS apt source | `ros2-apt-source` 1.3.0, SHA-256 `f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296` |
| PX4 ROS interfaces | v1.17.0, Git `86d8239e962f6939e05c3737784f60c02fa884db` |
| Compiler and builder and runtime packages | `/usr/share/drone-swarming/build/` in the finished image |
| Application commit | OCI label `org.opencontainers.image.revision` from `APP_REVISION` |

The builder compiles the PX4 interfaces first, then the application dependency closure through `drone_bringup`. Both colcon builds are sequential Release builds with `BUILD_TESTING=OFF` and copied installs. The runtime contains the installed Jazzy dependencies, the two colcon overlays and build metadata.

## Check passive startup

Run the smoke check outside image construction. It starts one container on an isolated network namespace with loopback DDS discovery. The probe checks the arm64 platform, exact node set, non-root runtime, disabled flight commands, requested identity and DDS prefix, passive state samples, zero observed flight output, package manifest, ELF dependencies and SIGTERM exit. It prints the image ID, size, labels and layers. An arm64 host tests startup without emulation. An amd64 host with emulation tests packaging compatibility.

```bash
./scripts/test-pi-startup drone-swarming-pi:local
```

Extract build metadata without starting ROS.

```bash
docker run --rm --network none --platform linux/arm64 \
  --entrypoint cat drone-swarming-pi:local \
  /usr/share/drone-swarming/build/{runtime-packages.tsv,builder-packages.tsv,compiler.txt,px4-msgs.tsv}
```

## Startup configuration

| Environment variable | Default |
| --- | --- |
| `DRONE_NAMESPACE` | `/uav_1` |
| `DRONE_VEHICLE_ID` | `uav_1` |
| `DRONE_PX4_TOPIC_PREFIX` | `/fmu` |
| `DRONE_PX4_SYSTEM_ID` | `1` |

The entrypoint keeps flight commands disabled for every value of these variables. Startup needs no PX4 telemetry, hardware mounts or host network provisioning. An Ethernet UDP XRCE-DDS link requires separate flight-controller and bridge commissioning. [PX4 XRCE-DDS](https://docs.px4.io/v1.17/en/middleware/uxrce_dds)
