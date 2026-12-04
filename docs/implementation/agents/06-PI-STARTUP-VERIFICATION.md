# Agent prompt 06. Finish Pi startup verification

Verify the full arm64 Raspberry Pi container for the DroneSwarming solo GPS rebuild. Work locally on `codex/gps-solo-rebuild` in `/home/dan/school/vip/DroneSwarming` or an isolated worktree from the reviewed tip. Check branch, SHA, worktree status, and source differences before beginning. Preserve existing changes. Read `AGENTS.md`, `CONTRIBUTING.md`, `docs/REPOSITORY_RULES.md`, both repository skills, the [integration record](../GPS-SOLO-INTEGRATION.md), and the [Pi deployment guide](../../setup/PI-DOCKER-DEPLOYMENT.md).

## Starting evidence

- The Pi packaging at `60432caab688b9cd07d3f6c9292060295ad10f44` was merged at `8372809e1f36670cd6703bdc217f7fdbc90905a5`. The merge tree matched the build input. The external smoke watchdog update is `65b817ad315a6f20419ed839e6aad859d6d2675f`.
- The previous full build on amd64 with QEMU exited 130 after the user directed a stop. Buildx logged `Canceled: context canceled` in the pinned PX4 message layer during Rust and type-description generation. It did not export `drone-swarming-pi:gps-integrated`. The application image startup remains untested on arm64.
- The completed local layers and probe images were retained. Tags are `drone-swarming-pi:gps-runtime-deps`, `drone-swarming-pi:gps-native-runtime`, and `drone-swarming-pi:gps-ros-runtime-probe`. The lean arm64 projection passed its package/file manifests, rclpy geometry and 174 ELF dependency checks. The full application overlay passed the amd64 compatibility startup probe with zero flight output and clean shutdown.
- Logs are under `run-logs/gps-pi-60432ca/`. Inspect the local Buildx cache before building. A canceled layer may rebuild from its previous completed dependency layers.

## Build and test

1. Use a native arm64 Linux Docker host when available. Record Docker host architecture and whether the run uses emulation. Keep build context, artifacts, and image local.
2. Build the reviewed application revision and keep the exact command and log. Set the revision label to the actual checkout SHA. Keep Ubuntu 24.04, Jazzy, the checked Noble apt-source package, and PX4 messages v1.17.0 aligned with the Dockerfile.
3. Run the external smoke after the resulting image is loaded. Verify its architecture, image ID, size, labels and layers. Record the launcher and package/ELF audit output. Require three nodes under one namespace, non-root execution, disabled flight commands, zero observed actuation, resolved libraries, and clean SIGTERM shutdown.
4. Inspect the runtime package and file manifests, compiler metadata and PX4 source revision. Confirm that the frame of reference for any bench verification is passive startup. Hardware-in-the-loop and physical flight have separate commissioning requirements.
5. If a check fails, record the exact failing command and stage, preserve evidence, and run the independent checks that remain. Report branch/SHA, any changed files, exact commands, results and blockers. Record the final evidence in the integration record.

```bash
git status --short --branch
docker info --format '{{.Architecture}}'
docker buildx ls
image=drone-swarming-pi:gps-integrated
revision="$(git rev-parse HEAD)"
docker buildx build --platform linux/arm64 --load --progress plain \
  --build-arg "APP_REVISION=$revision" -f deploy/pi/Dockerfile -t "$image" .
./scripts/test-pi-startup "$image"
```

Keep the image entrypoint passive and the smoke external. Preserve the runtime exclusion of build tools, flight/torture tests, Gazebo, PX4 firmware tooling, the XRCE-DDS agent, and MAVLink/MAVSDK. Pushes or pull requests require explicit user authorization.
