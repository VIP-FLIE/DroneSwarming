# Synthetic request load validation

The November 30, 2026 runs used production source revision
`3d6c0b906d25fa3a7c41519413b7aeae71dd8b67`, ROS 2 Jazzy, and Fast DDS from image
`sha256:cc5ca5037f4ad316e67d2c0c6ffac47b4959cdfdf48222d37a1e11a1bbf0003b`.
The host was Linux amd64. The test container used private IPC, no external network, and limits of
2 CPUs, 3 GiB of memory and 256 process IDs. The seeing mutation seed was `20261119`. The load
scenarios used fixed input sequences. The recorded source revision and dirty flag refer to the
launcher checkout. Each artifact directory has `snapshot.sha256` from the source and test files
copied into the container.

## Unpaced characterization

```bash
./scripts/test-seeing-torture --case flood --repeat 2
./scripts/test-seeing-torture --trace-rmw --case flood --repeat 2
```

The original five-second assertions failed in both repetitions. The traced runs recorded these
successful RMW calls, grouped by the test's public goal or service endpoint.

| Endpoint | Run | Client sent | Server took | Server sent | Client took |
| --- | ---: | ---: | ---: | ---: | ---: |
| Vehicle NavigateTo | 1 | 48 | 48 | 48 | 19 |
| Vehicle NavigateTo | 2 | 48 | 31 | 31 | 21 |
| Executor NavigateTo | 1 | 48 | 22 | 22 | 20 |
| Executor NavigateTo | 2 | 48 | 37 | 37 | 20 |
| Planner PlanFlight | 1 | 128 | 54 | 54 | 18 |
| Planner PlanFlight | 2 | 128 | 10 | 10 | 10 |

All request and response readers and writers reported reliable, volatile, KEEP_LAST depth 10.
Each request taken by the server produced a successful response submission. The largest measured
time from server take to response submission was 3.27 ms. Missing sequences occurred before server
take and before client take. Both intervals include middleware history and the time until the
receiving executor drains it. RMW acceptance of a response submission establishes successful
submission to middleware. The test observed no server response-publication failures.

The uninstrumented client completed 12 and 17 of 48 vehicle goals, 10 and 12 of 48 executor goals,
and 15 and 13 of 128 planner requests. The traces retain separate submissions, takes, application
assertions, and process exits. The test observer adds file I/O and timing overhead, so exact loss
counts vary between the instrumented and uninstrumented runs.

Local artifacts are under `run-logs/seeing-test-20261130T220631Z-dwxh1M/` for the uninstrumented
run and `run-logs/seeing-test-20261130T220900Z-SBSU7x/` for the traced run. Each traced case's
`rmw.tsv` records monotonic timestamps, per-endpoint sequences, process IDs, return codes and
resolved QoS. The [historical issue record](torture-findings/13-request-burst-reply-loss.md) covers
earlier burst evidence.

## Paced synthetic acceptance

```bash
./scripts/test-seeing-torture --trace-rmw --case supported_load --repeat 3
```

The test client caps outstanding requests at eight and drains replies throughout the offer period.
The client expires an outstanding request after one second and cancels any unresolved futures
during cleanup. The workload exercised up to two concurrent requests in the measured runs.
Production queue depths and executor settings were unchanged.

| Case | Configured workload | Per-run coverage across all three repetitions |
| --- | --- | --- |
| Planner | 128 malformed requests at each combination of 50 or 200 Hz and 2 or 60,000 JSON bytes | 512 explicit rejections and 4 successful valid canaries |
| Vehicle control | 48 non-finite navigation goals offered at 200 Hz | 48 explicit rejections and one successful navigation canary |
| Mission execution | 16 valid duplicates, then 48 non-finite navigation goals at 200 Hz | All 64 rejections, one ordinary navigation dispatch and one Land dispatch |

The planner offered the 128-request groups in 2.62–2.63 seconds at the 50 Hz setting and
0.72–0.73 seconds at the 200 Hz setting. The maximum observed client reply time across all paced
cases was 10.29 ms. Land was requested while invalid navigation goals were still arriving. It
finished in 0.263–0.269 seconds against a 3-second budget after the synthetic navigation child
canceled. The sampled process-group maxima were 156,925,952 bytes resident memory and 42
threads. These bounds apply to the synthetic x86-64 container, fixed payloads and one client per
tested endpoint. Raspberry Pi warm-up and steady-state load, hardware links, and reproductions
with multiple simultaneous clients remain unverified.

Local artifacts are under `run-logs/seeing-test-20261130T221607Z-7AukPB/`. Each case's
`events.jsonl` includes configured workload, observed request creation and client completion,
sampled concurrency and Land timestamps.
