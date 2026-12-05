# Headless solo GPS qualification

Run the qualification commands from the repository root. They use the local `drone-swarming:px4-v1.17.0` development image. If it is missing, build it from the pinned inputs.

```bash
docker compose build development
```

Use `DRONE_TEST_IMAGE` to select another locally built image with the same ROS, PX4, and message versions. `test-workspace` starts a disposable container with private IPC, loopback-only networking, ROS domain 41, and Fast DDS. It copies the checkout into a fresh build workspace, sources the Jazzy and PX4 message overlays, builds with `colcon build --symlink-install`, and sources the result.

The wrapper uses the local image without pulling it. This path runs without tmux, a display, or a host GCS.

## Build and run package tests

```bash
./scripts/test-workspace packages
```

The `packages` tier takes no additional arguments. It runs `colcon test` and `colcon test-result --verbose` after the build. Inspect `build.log`, `test.log`, and `test-result.log` in the directory printed by the wrapper.

## Replay synthetic DDS cases

```bash
./scripts/test-torture --help
./scripts/test-torture --list
./scripts/test-workspace torture --case normal_file_cli --case dual_rejected
./scripts/test-torture --case strict_parser --seed 20261119 --fuzz-count 64
./scripts/test-torture --case strict_parser --seed 42 --fuzz-count 512
```

`test-torture` forwards scenario runs to `test-workspace torture`. Run without `--case` to replay all cases. Repeat `--case` to select a subset. The default seed is `1731`, the default fuzz count is `64`, and the default timeout is `125` seconds per case. Use `--timeout-sec` with an integer from 1 to 300 to change the case watchdog. `--fuzz-count` accepts 1 to 512 inputs.

The synthetic DDS peer drives the real application nodes and records commands, setpoints, position, mode, land state, and action results. The file-client canary submits the tracked `solo.geojson` through the installed command. Its simulated motion covers the application and DDS contracts. Physical motion and firmware fallback require SITL measurements.

Run the same cases against the installed arm64 Pi runtime. Select a tag on the current Docker engine or prefix the command with `DOCKER_CONTEXT` for the Pi engine. [Build and load the Pi image](../setup/PI-DOCKER-DEPLOYMENT.md#build-on-the-pi-from-a-workstation)

```bash
read -r -p 'Loaded Pi image tag: ' image
./scripts/test-pi-torture "$image" --case normal_file_cli --case dual_rejected
./scripts/test-pi-torture "$image"
```

Discovery, help, and intentional supervisor controls run on the host without ROS, using Python 3.12 or later. Run the supervisor and pose parser self-tests with the following commands.

```bash
./scripts/test-torture --control healthy
python3 -B tests/test_torture_runner.py
python3 -B tests/test_sitl_pose.py
```

Use `--artifact-dir` with a new path to keep a host control run at a known location. The full synthetic run writes `cases/replay.json`, `cases/results.json`, `cases/junit.xml`, and each case's `result.json`, console, and event timeline. Check setup, scenario assertions, and teardown separately in each result.

## Run PX4 SITL

The syntax is `./scripts/test-workspace sitl [scenario] [calm|windy|sih]`. Defaults are `GPS-10` and `windy`. Run each case with its own wrapper invocation.

```bash
./scripts/test-workspace sitl passive
./scripts/test-workspace sitl dual
./scripts/test-workspace sitl wrong-id
./scripts/test-workspace sitl GPS-10 sih
./scripts/test-workspace sitl GPS-10 calm
./scripts/test-workspace sitl GPS-10 windy
```

| Profile | Simulator and motion evidence |
| --- | --- |
| `sih` | Stock PX4 v1.17.0 `sihsim_quadx` on the desktop. The PX4 ULog contains independent simulated position. |
| `calm` | Gazebo X500 in the project world with zero wind. Gazebo publishes independent model poses. |
| `windy` | Gazebo X500 in the project world with 5 m/s wind. Gazebo publishes independent model poses. |

| Scenario | Expected evidence |
| --- | --- |
| `passive` | Three application nodes, a connected DDS link, PX4 state, and zero commands, heartbeats, or setpoints with flight disabled |
| `dual` | The installed file client rejects the two-assignment fixture with validation code 2, zero completed steps, and zero actuation |
| `wrong-id` | The file client rejects an assignment for another vehicle with validation code 3, zero completed steps, and zero actuation |
| `GPS-10` | The solo route reaches the outbound point, holds, returns, and lands in order, with independent simulator pose and matching PX4 state |
| `FT-06` and `GPS-11` | Diagnostic cancellation and application-loss paths after active outbound navigation. Firmware fallback requires an approved recovery profile |
| `GPS-08` and `GPS-09` | An unsupported verdict until there are validated simulator-only delay and nonarrival injections |

The runner starts one PX4 instance and one application in `/solo_test`. It binds the application to `uav_1`, PX4 system ID 1, and `/fmu`. Its generated PX4 startup profile omits the two MAVLink startup invocations. PX4 preflight and failsafe settings retain their stock values.

### Stock firmware readiness

The runner waits for fresh geographic position and a landed, disarmed, preflight-ready controller. The `sih` profile uses the stock SIH quadrotor settings and runs without a flight-controller board. [PX4 v1.17 SIH as SITL](https://docs.px4.io/v1.17/en/sim_sih/#sih-as-sitl-no-fc)

SIH has completed the five-step mission through guarded touchdown. Its `GPS-10` verdict also requires independent position and dwell checks. Recorded runs failed the independent dwell checks or the application's hold deadline. [SIH evidence](../implementation/GPS-SOLO-INTEGRATION.md#px4-117-software-sih)

The stock v1.17.0 Gazebo X500 profiles use `NAV_DLL_ACT=2` and require a GCS connection. In recorded DDS-only runs, PX4 reported `pre_flight_checks_pass=false`, `gcs_connection_lost=true`, and `Preflight Fail: No connection to the GCS`. Gazebo `GPS-10`, `FT-06`, and `GPS-11` exited 2 at readiness without actuation.

Use `passive`, `dual`, and `wrong-id` for the headless Gazebo smoke checks. Preserve preflight checks and failsafes. [Integrated results](../implementation/GPS-SOLO-INTEGRATION.md)

### Read a run

Use the directory printed as `Test artifacts` under `run-logs/`.

| File | What to inspect |
| --- | --- |
| `run-info.txt`, `snapshot.sha256`, `scenario-inputs.sha256` | Checkout revision, image, exact command, sources, fixture, world, and firmware hashes |
| `verdict.json`, `junit.xml`, `qualification.status` | Case outcome, wrapper exit code, and separate teardown errors |
| `console/px4.log`, `console/file-submission.log` | Preflight checks and, when a file was submitted, its terminal action result |
| `start-transport.json`, `finish-transport.json`, `*-udp.txt` | PX4 modes, effective parameters, XRCE connection, active link status, and UDP sockets |
| `dds-timeline.jsonl`, `independent-visits.json`, `px4-log/` | Application and PX4 events, scored simulator arrivals, and firmware ULogs |
| `console/independent-pose.log`, `console/world-stats.log` | Gazebo model poses and simulator time for `calm` and `windy` |

`PASS` exits 0. A case assertion exits 1. Infrastructure failures and unsupported scenarios exit 2 and carry their classification in the verdict. Review `cleanup_errors` before accepting a result. [Qualification criteria](../implementation/GPS-SWARM-QUALIFICATION.md)
