# Solo GPS qualification commands

Use the Jazzy development image pinned by the repository. The test wrappers start disposable containers with private IPC, no external network, a fresh source snapshot and overlays, and one writable artifact directory. Override the installed image tag with `DRONE_TEST_IMAGE`. The wrappers do not pull images.

## Synthetic DDS replay

```bash
scripts/test-torture --list
scripts/test-torture --case normal_file_cli --case dual_rejected
scripts/test-torture --case strict_parser --seed 20261119 --fuzz-count 64
scripts/test-torture --case strict_parser --seed 42 --fuzz-count 512
python3 -B tests/test_torture_runner.py
python3 -B tests/test_sitl_pose.py
scripts/test-workspace packages
```

Each replay uses installed application nodes and a synthetic PX4 DDS peer. The peer preserves command, setpoint, position, mode, land state and action timelines. Synthetic motion does not establish aircraft dynamics or firmware fallback performance. The CLI and typed-action cases submit the same tracked GeoJSON fixture.

The supervisor writes a JUnit report, per-case verdict, case command, overlay metadata, source and fixture digests, and separate assertion, setup, runtime, teardown, and timeout outcomes. Supervisor controls execute without ROS and include intentional failures.

## PX4 SITL

```bash
scripts/test-workspace sitl passive
scripts/test-workspace sitl dual
scripts/test-workspace sitl wrong-id
scripts/test-workspace sitl GPS-10 calm
scripts/test-workspace sitl GPS-10 windy
scripts/test-workspace sitl FT-06 windy
scripts/test-workspace sitl GPS-11 windy
```

The SITL wrapper runs one PX4 v1.17.0 instance, the pinned XRCE-DDS agent, Gazebo and one namespaced application. The generated PX4 startup script omits the two stock MAVLink startup invocations and retains the stock health checks and failsafe parameters. The simulation records PX4 link status, UDP sockets, configured motion-loss parameters, Gazebo pose and world-stat streams, ROS action feedback, DDS commands, PX4 modes, and ULogs.
The independent recorder selects the `x500_0` model from the Gazebo world pose stream and retains its simulator timestamps.

An active flight case requires a preflight-ready, disarmed and landed vehicle with valid geographic telemetry. The stock Gazebo x500 profile requires a GCS connection with its default `NAV_DLL_ACT=2`. Missing readiness is an infrastructure error. These runs leave the PX4 check and profile intact.

`GPS-08` and `GPS-09` record unsupported simulator injections. `GPS-11` requires a commissioned fallback profile to qualify recovery. The expected verdict and evidence for these cases are defined in the [qualification plan](../implementation/GPS-SWARM-QUALIFICATION.md).
