# Seeing headless fault scenarios

The seeing suite exercises real planner, mission executor, and vehicle-control nodes with synthetic ROS
and PX4 peers. The [testing guide](../../docs/testing/README.md) describes the separate PX4 SITL tier.

Build the project image with `docker compose build development`. Run from the checkout:

```bash
./scripts/test-seeing-torture --list
./scripts/test-seeing-torture --case positive_control
./scripts/test-seeing-torture --case test_takeoff --repeat 3
./scripts/test-seeing-torture --case test_telemetry_loss_during_child_prevents_success
./scripts/test-seeing-torture --case test_planner_sig --repeat 3
./scripts/test-seeing-torture --case test_orbit_
```

The launcher uses a new Docker container with disabled networking, private IPC, and Fast DDS domain 83.
The worker launches only nodes required by its scenario. Synthetic PX4 endpoints and simulated command
receivers remain inside the container.

```bash
./scripts/test-seeing-torture --control healthy
./scripts/test-seeing-torture --control assertion
```

The healthy control exits 0. The intentional assertion exits 1. A watchdog timeout or harness fault exits
2. SIGINT and SIGTERM return 130 and 143. Controls and case discovery require the image and skip the
workspace build. `python3 tests/test_torture_runner.py -v` checks both runners without Docker or ROS.

Run artifacts appear under `run-logs/seeing-test-<timestamp>-<suffix>/`. `run-info.txt` identifies the
source revision, dirty state, image ID, and command. `snapshot.sha256` hashes the source snapshot.
The `cases/` directory contains a manifest, JSON and Markdown reports, JUnit XML, and one directory
per case. A case's `result.json` records assertion verdict, scenario completion, worker exit, setup,
teardown, watchdog and collection outcomes. Per-case node logs and wire events include launch
arguments, executable hashes, and node exit codes.

## Workload and RMW traces

Run the bounded pacing tests and the unpaced characterization separately:

```bash
./scripts/test-seeing-torture --trace-rmw --case supported_load --repeat 3
./scripts/test-seeing-torture --trace-rmw --case flood --repeat 2
```

The first command requires a timely reply for every paced request and a successful canary. The
second command retains the original unpaced five-second deadline assertions. The
[measurement record](../../docs/testing/OVERLOAD-VALIDATION.md) lists request and response
coverage, effective QoS and measured limits.

`--trace-rmw` compiles the observer in the disposable test container. Each traced case writes
`rmw.tsv`. For a case with one client on an endpoint, summarize the sequence IDs with:

```bash
python3 tests/seeing_torture/rmw_summary.py /path/to/rmw.tsv /seeing/mission_planner/plan_flight
```
