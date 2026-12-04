# Solo GPS rebuild integration record

`codex/gps-solo-rebuild` descends from `77468b6c8bebfc4613257e7e6ddfcae28b16ecc1` and includes the design documentation at `1b6115e`. The shared interface revision is `40e09cb58f8a96c6ceccfd2e7365c6163fc1441c`. Its clean baseline build finished eight packages and reported 125 test entries with zero failures.

| Workstream | Reviewed commit |
| --- | --- |
| Planner and legacy conversion | `57741a52aba6fa147e7fcfac6cd07ac2f4eb49aa` |
| DDS vehicle control | `1322246d0694bd46046d3ec2c11d1a65c4d3b79c` |
| Mission execution | `9c825dcae9b753f667921f4c70a5f77324415f8e` |
| Qualification | `5aa34f56a7047126eaad14ef3f0780b6a2f015f7` |
| Pi image and smoke runner | `60432caab688b9cd07d3f6c9292060295ad10f44` |

## Clean workspace build and tests

The application and qualification revision was `cebc2f6e3864af37528e8713dd7d9c6b34f534ae`. The build used the isolated Jazzy image `sha256:cc5ca5037f4ad316e67d2c0c6ffac47b4959cdfdf48222d37a1e11a1bbf0003b`. ROS and the pinned PX4 message overlay were sourced before the build. The application source and qualification fixtures use the same Git trees at the Pi merge.

```sh
colcon build --symlink-install --executor sequential --base-paths /workspace/src
colcon test --executor sequential --base-paths /workspace/src --return-code-on-test-failure
colcon test-result --verbose
```

Eight packages built. Colcon reported 172 test entries, zero errors, zero failures, and zero skips. The installation listed the expected geographic interfaces and default-disabled launch argument. `ldd` resolved the executable libraries with zero MAVLink or MAVSDK dependencies. The static audit found zero mission-transfer clients, native mission backends or PX4 Mission-mode commands in the application or its build and launch inputs.

Local evidence is in `run-logs/gps-integration-B1ui43/`.

## Synthetic DDS qualification

The merged application passed 13 case replays against the synthetic PX4 peer. The installed `submit_flight_plan` client read `solo.geojson`. The peer observed takeoff, outbound navigation, hold, return and guarded landing in order, including one landing command addressed to PX4 system 1. The final state was landed, disarmed and outside Offboard. Both the dual fixture and wrong vehicle assignment returned zero progress and emitted zero flight commands, Offboard heartbeats and position setpoints.

The passive restart, stale/frozen/reordered telemetry, nonarrival, cancel and controller-loss cases passed. The separate parser replays at seeds 20261119 and 42 passed with 64 and 512 generated inputs respectively. Synthetic results cover the application and DDS contracts.

The exact commands, scenario inputs, overlays, peer traces and JUnit results are in the qualification evidence directory. The maintained wrapper commands are in the [qualification runner guide](../testing/GPS-SOLO-RUNNER.md).

## DDS-only PX4 SITL

`tests/run-headless-sitl passive`, `tests/run-headless-sitl dual`, and `tests/run-headless-sitl wrong-id` passed on one PX4 v1.17.0 instance in the windy world. XRCE-DDS connected over loopback UDP, PX4 reported zero active MAVLink links, and all three runs observed zero application actuation. The installed CLI returned validation codes 2 and 3 and zero completed steps for the dual and wrong-ID documents.

`tests/run-headless-sitl GPS-10` exited 2 before flight submission. The aircraft reported coherent geographic state while landed and disarmed. PX4 reported `pre_flight_checks_pass=false`, `gcs_connection_lost=true`, and `Preflight Fail: No connection to the GCS` with stock `NAV_DLL_ACT=2`. The firmware profile retained its preflight checks and failsafes. Physical takeoff, waypoint visits and touchdown remain unqualified.

`tests/run-headless-sitl FT-06` and `tests/run-headless-sitl GPS-11` stopped at the same readiness gate. `tests/run-headless-sitl GPS-08` and `tests/run-headless-sitl GPS-09` recorded unsupported simulator injections. All five scenarios exited 2 and completed teardown.

Local evidence is in `run-logs/gps-qualification-cebc2f6/`. The directory contains the one-overlay runner, commands, input hashes, DDS and Gazebo timelines, ULogs, verdicts, and JUnit results.

## Pi runtime packaging

The Pi packaging merge `8372809e1f36670cd6703bdc217f7fdbc90905a5` has the same Git tree as image build input `60432caab688b9cd07d3f6c9292060295ad10f44`. Its normal Release build with `BUILD_TESTING=OFF` installed the six application packages through `drone_bringup` on the cached amd64 underlay. The projected Jazzy runtime launched the three deployed nodes under UID 10001 in an isolated network namespace. The observer received 34 passive state messages and zero flight-output messages in three seconds. The entrypoint relayed SIGTERM through the Jazzy launcher's SIGINT shutdown path, and all three processes and the container exited cleanly.

[Pi image build inputs and startup check](../setup/PI-DOCKER-DEPLOYMENT.md)

### Arm64 dependency and ROS runtime checks

The amd64 Docker host verified the pinned Ubuntu image under arm64 emulation. The locked native runtime layer reported `linux/arm64` at `sha256:d53c8e472a1060d784de0ea3f6d3a655b43729dc3df351e8db8480c869667119`. Its package manifest matched the installation. Python imported NumPy, YAML, Lark and psutil, and the compiler, CMake, colcon and Git executables were absent.

The stripped Jazzy runtime probe reported `linux/arm64` at `sha256:a0092b0b39e3fb686dd3820d2d7082a0e63aef15603234a287b2cef17a39298e`. The non-root probe verified the package and ROS file manifests, `ros2 launch --help`, rclpy geometry type support and resolution of all 174 staged ELF files.

The full application image build uses the tree-equivalent packaging commit as its revision label. The external smoke wrapper bounds the emulated ELF audit separately from node discovery, passive observation and shutdown.

```sh
docker buildx build --platform linux/arm64 --load --progress plain \
  --build-arg APP_REVISION=60432caab688b9cd07d3f6c9292060295ad10f44 \
  -f deploy/pi/Dockerfile -t drone-swarming-pi:gps-integrated .
./scripts/test-pi-startup drone-swarming-pi:gps-integrated
```

Local Pi evidence is in `run-logs/gps-pi-60432ca/`.

The full build was interrupted at the user’s direction. Docker Buildx exited 130 during PX4 interface generation and did not export the application image. The completed arm64 layers, probe images and logs were retained. The full arm64 startup smoke and native Pi startup remain pending. [Agent verification prompt](agents/06-PI-STARTUP-VERIFICATION.md)

## Usage examples

The installed CLI accepted the edited solo and dual schema examples and converted the documented legacy relative-ENU file. The documented passive launch exposed the three namespaced nodes and file-submission action. The application reported invalid position without telemetry, zero setpoints, and clean shutdown. Command output is in `run-logs/gps-integration-B1ui43/usage-cli.log` and `run-logs/gps-integration-B1ui43/usage-passive.log`.
