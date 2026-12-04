# Raspberry Pi runtime image

`deploy/pi/Dockerfile` builds one ROS 2 Jazzy application instance for 64-bit Ubuntu 24.04 on Raspberry Pi. The entrypoint runs the planner, executor and vehicle control under one namespace as UID 10001. It passes `enable_flight_commands:=false` and submits no mission. It relays container SIGTERM as SIGINT to the Jazzy launcher and waits for its exit. SIGINT triggers the launcher’s child shutdown.

The XRCE-DDS agent and PX4 run outside the image.

The arm64 dependency and stripped ROS probes passed. The full emulated image build was stopped during PX4 message generation. Full arm64 application startup remains pending. [Verification handoff](../implementation/agents/06-PI-STARTUP-VERIFICATION.md)

## Build

Build from the repository root at the reviewed integration commit. Choose one image tag and reuse it for the build, startup test and metadata commands. `--platform` selects the output architecture, `--load` imports the result into local Docker, and `APP_REVISION` identifies the input checkout.

Docker Buildx needs access to Ubuntu Ports, the Jazzy apt repository, and the pinned ROS apt-source and `px4_msgs` sources. An amd64 builder needs arm64 emulation.

```bash
git status --short --branch
image=drone-swarming-pi:local
docker buildx build --platform linux/arm64 --load \
  --build-arg APP_REVISION="$(git rev-parse HEAD)" \
  -f deploy/pi/Dockerfile -t "$image" .
```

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

Run the smoke check outside image construction. It starts one container on an isolated network namespace with loopback DDS discovery. The probe checks the arm64 platform, exact node set, non-root runtime, disabled flight commands, requested identity and DDS prefix, passive state samples, zero observed flight output, package manifest, ELF dependencies and SIGTERM exit. It prints the image ID, size, labels and layers.

An arm64 host tests startup without emulation. An amd64 host with emulation tests packaging compatibility.

```bash
./scripts/test-pi-startup "$image"
```

Extract build metadata without starting ROS.

```bash
docker run --rm --network none --platform linux/arm64 \
  --entrypoint cat "$image" \
  /usr/share/drone-swarming/build/{compiler.txt,px4-msgs.tsv,source-packages.tsv,builder-packages.tsv,runtime-packages.tsv,ros-runtime-packages.tsv,ros-files.sha256}
```

## Startup configuration

| Environment variable | Default |
| --- | --- |
| `DRONE_NAMESPACE` | `/uav_1` |
| `DRONE_VEHICLE_ID` | `uav_1` |
| `DRONE_PX4_TOPIC_PREFIX` | `/fmu` |
| `DRONE_PX4_SYSTEM_ID` | `1` |

The entrypoint keeps flight commands disabled for every value of these variables. Startup needs no PX4 telemetry, hardware mounts or host network provisioning. An Ethernet UDP XRCE-DDS link requires separate flight-controller and bridge commissioning. [PX4 XRCE-DDS](https://docs.px4.io/v1.17/en/middleware/uxrce_dds)
