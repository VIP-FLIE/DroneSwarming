# Agent prompt 06. Repeat Pi runtime verification

Verify the full arm64 Raspberry Pi container for the DroneSwarming solo GPS rebuild. Work from the `codex/gps-solo-rebuild` checkout or a local worktree at the reviewed tip. Check branch, SHA, worktree status, and source differences before beginning. Preserve existing changes. Read `AGENTS.md`, `CONTRIBUTING.md`, `docs/REPOSITORY_RULES.md`, both repository skills, the [integration record](../GPS-SOLO-INTEGRATION.md), and the [Pi deployment guide](../../setup/PI-DOCKER-DEPLOYMENT.md).

## Starting evidence

- The native arm64 image at `d7283cb70d165cc3264dc8502736832f6e0beae4` passed isolated startup. The Pi also passed the passive desktop Gazebo connection and the desktop SIH mission. [Native evidence](../GPS-SOLO-INTEGRATION.md#native-pi-image)
- The Pi packaging at `60432caab688b9cd07d3f6c9292060295ad10f44` was merged at `8372809e1f36670cd6703bdc217f7fdbc90905a5`. The merge tree matched the build input. The external smoke watchdog update is `65b817ad315a6f20419ed839e6aad859d6d2675f`.
- The earlier amd64/QEMU build exited 130 during pinned PX4 message generation and did not export `drone-swarming-pi:gps-integrated`. Retained evidence is in `run-logs/gps-pi-60432ca/`. Use a native Pi engine for a new build.
- The completed local layers and probe images were retained. Tags are `drone-swarming-pi:gps-runtime-deps`, `drone-swarming-pi:gps-native-runtime`, and `drone-swarming-pi:gps-ros-runtime-probe`. The lean arm64 projection passed its package/file manifests, rclpy geometry and 174 ELF dependency checks. The full application overlay passed the amd64 compatibility startup probe with zero flight output and clean shutdown.
- Logs are under `run-logs/gps-pi-60432ca/`. Inspect the local Buildx cache before building. A canceled layer may rebuild from its previous completed dependency layers.

## Build and test

Use the [native Pi Buildx steps](../../setup/PI-DOCKER-DEPLOYMENT.md#build-on-the-pi-from-a-workstation). Run the external checks against the resulting image on the selected engine.

```bash
read -r -p 'Existing Docker context for the Pi: ' pi_context
read -r -p 'Image tag on the Pi: ' image
DOCKER_CONTEXT="$pi_context" ./scripts/test-pi-startup "$image"
DOCKER_CONTEXT="$pi_context" ./scripts/test-pi-torture "$image" --case normal_file_cli --case dual_rejected
DOCKER_CONTEXT="$pi_context" ./scripts/test-pi-torture "$image"
```

1. Use a native arm64 Linux Docker host when available. Record Docker host architecture and whether the run uses emulation. Keep build context, artifacts, and image local.
2. Build the reviewed application revision and keep the exact command and log. Set the revision label to the actual checkout SHA. Keep Ubuntu 24.04, Jazzy, the checked Noble apt-source package, and PX4 messages v1.17.0 aligned with the Dockerfile.
3. Run the external smoke after the resulting image is loaded. Verify its architecture, image ID, size, labels and layers. Record the launcher and package/ELF audit output. Require three nodes under one namespace, non-root execution, disabled flight commands, zero observed actuation, resolved libraries, and clean SIGTERM shutdown.
4. Inspect the runtime package and file manifests, compiler metadata and PX4 source revision. Confirm that the frame of reference for any bench verification is passive startup. Hardware-in-the-loop and physical flight have separate commissioning requirements.
5. If a check fails, record the exact failing command and stage, preserve evidence, and run the independent checks that remain. Report branch/SHA, any changed files, exact commands, results and blockers. Record the final evidence in the integration record.

## Verify a Pixhawk Ethernet bench

- Use the [Pixhawk 6X SIH bench procedure](../../setup/HITL-PI-SETUP.md#commission-a-true-hitl-bench) with PX4 v1.17.0, an isolated propulsion system and the propellers removed.
- Capture the board and firmware versions, SIH modules, DDS connection, advancing position and status timestamps, and zero flight traffic while passive.
- Record a disconnected controller as a hardware blocker. Desktop PX4 and a physical Pi form a SITL companion test.

Keep the image entrypoint passive and the smoke external. Preserve the runtime exclusion of build tools, flight/torture tests, Gazebo, PX4 firmware tooling, the XRCE-DDS agent, and MAVLink/MAVSDK. Pushes or pull requests require explicit user authorization.
