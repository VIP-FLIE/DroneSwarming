# Reproducible tests and overload behavior

## Issue and evidence

The repository has unit tests, package integration tests, blind and seeing synthetic peers, and a flight
runner. The reported request bursts missed response budgets. The tests cannot distinguish node scheduling,
DDS history, callback delay, or client delivery. Some retained runs include both contract assertion failures
and cleanup errors. The current checkout lacks raw November 19 reports cited by the readiness review.
Preserve available evidence, qualify the harness, and measure the source of each failure before changing
queues or executors. [Blind flood results](../../tests/blind_torture/FINDINGS.md#flood-reply-deadlines) ·
[Burst finding](../testing/torture-findings/13-request-burst-reply-loss.md) ·
[Provenance finding](../testing/torture-findings/21-test-evidence-provenance.md)

## Implementation

1. Keep the current focused C++ and Python tests. Register deterministic node and process regressions with
   ROS 2 Jazzy `launch_testing` under the owning package's test build. Assign an isolated ROS domain per
   parallel run using the standard ROS test isolation facilities where supported. Use ROS graph readiness
   and explicit fixture state instead of fixed sleeps where possible. Leave subprocess fuzzing and
   multi-process load tests in controlled jobs. Keep a headless real-PX4 job distinct from synthetic-peer
   jobs.
   [ROS 2 Jazzy integration testing](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Intermediate/Testing/Integration.rst)
2. Repair existing harness controls before claiming new regressions. Run a healthy action, an intentional
   assertion failure, a timeout with descendants, and a normal shutdown for each runner. Separate assertion
   verdict, scenario completion, teardown, process exit and collection errors. Reconcile the obsolete
   planner snapshot corpus against the exact recorded test bytes where available. Preserve missing evidence
   and unresolved historical classifications.
3. Record source hashes and dirty state, image digest, executable and overlay hashes, resolved RMW and ROS
   package versions, effective parameters and QoS, seeds, clocks, timestamps, and actual command lines.
   Record operation IDs, telemetry, application results, PX4 ULogs, fault times and test verdicts. Use
   `rosbag2` for targeted repeatable topic capture where supported and keep it outside critical control
   callbacks. Write artifacts via the existing per-run layout and publish CI artifacts separately from Git.
   [Jazzy rosbag2](https://github.com/ros2/rosbag2/tree/jazzy)
4. Instrument burst tests at request creation, server receipt/admission, response publication and client
   receipt. Record effective DDS endpoint QoS and callback queue behavior. Vary arrival rate and payload in
   reproducible steps on the same pinned RMW. Distinguish saturated offered load from application rejection
   and middleware loss. Define the supported operating range per client and per aircraft from measured
   results.
5. Keep planner and action callbacks bounded. Preserve one ordinary flight operation and a landing response
   budget under offered load. Limit client concurrency and retries, bound queues and ROS message sizes where
   required, and give each outstanding operation a timeout and cleanup path. Use separate callback groups or
   execution contexts only when tracing shows that isolation is needed. Document the chosen timer, I/O, and
   planner scheduling. Increase DDS history only after verifying need, memory cost, and endpoint
   compatibility. Check warm-up and steady state on the Pi.
   [Jazzy QoS](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst)
   ·
   [Jazzy callback groups](https://github.com/ros2/ros2_documentation/blob/jazzy/source/How-To-Guides/Using-callback-groups.rst)
6. Provide reproducible container entry points for package tests, synthetic regressions, and isolated
   headless SITL qualification. Keep the interactive Linux and macOS simulation paths working. Use the
   existing pinned image and compose settings first, and add test dependencies under the appropriate CMake
   or package test conditions. Add CI for build, package tests, headless regressions and docs links.
   Schedule heavier SITL runs separately with explicit job resources and artifact retention. Never pass
   unexplained failures, harness errors or skips as evidence of correctness.
7. Use separate diagnostic builds for AddressSanitizer and UBSan when investigating teardown or conversions.
   Enable the applicable GCC conversion sanitizer explicitly, preserve per-process stderr and symbolized
   traces, and verify instrumentation with an intentional control. Add deterministic tests for narrowing
   that the sanitizer does not cover. Keep sanitizers and stress tools out of the onboard deployment.
   [GCC instrumentation options](https://gcc.gnu.org/onlinedocs/gcc/Instrumentation-Options.html)

## Acceptance tests

- A clean pinned image builds and runs `colcon test` and `colcon test-result --verbose`. A second fresh
  checkout can locate and reproduce the archived scenario from its recorded revision and configuration.
- Under the declared supported load, every request has a bounded result or explicit rejection. One ordinary
  action owns control, the Land response meets its budget, the post-burst canary passes, and memory and
  thread counts stay within the recorded bounds. Report behavior above the supported rate separately.
- A registered test fails for each retained regression before its fix and passes with the intended fix. A
  real-SITL result verifies physical postconditions for arming, cancellation and landing where the synthetic
  peer only verifies ROS behavior.
- Parallel tests cannot discover a live vehicle or another fixture's ROS graph. SIGINT, SIGTERM and watchdog
  cleanup leave no surviving child processes or flight-control output.
- Each CI tier preserves an actionable report for a forced failure and marks absent or incomplete SITL or
  hardware evidence explicitly.

## Verification record

- The clean isolated package tier built eight packages and reported 193 passed results with zero
  errors, failures, or skips. The run used application source revision
  `3d6c0b906d25fa3a7c41519413b7aeae71dd8b67` and the launch registration delivered in
  `1c64b3b79565f2aec918a5603783695874b165ea`. Run `./scripts/test-workspace packages`.
  Artifacts are under `run-logs/packages-test-20261130T221915Z-96F06W/`.
- Both headless ROS runners preserved separate verdicts for intentional assertion, teardown,
  process exit, watchdog timeout, SIGINT and SIGTERM controls. Run
  `python3 tests/test_torture_runner.py -v`.
- The original unpaced flood missed its response deadlines. All nine bounded workload scenarios
  passed across three repetitions. The measured Linux amd64 workload, exact commands and artifact
  directories are in the [synthetic load record](../testing/OVERLOAD-VALIDATION.md).
- The headless FT-01 tier passed at clean revision
  `09fc2be3d87fb33945461fd2a938ad4c6d2749bb` with image
  `sha256:cc5ca5037f4ad316e67d2c0c6ffac47b4959cdfdf48222d37a1e11a1bbf0003b`. Run
  `./scripts/test-workspace sitl`. PX4 armed, visited all four waypoints and landed disarmed.
  The case and qualification both returned status 0. The run captured 513 `/vehicle_state`
  messages, a 12,109,704-byte PX4 ULog and exit statuses for all owned processes.
  Artifacts are under `run-logs/sitl-test-20261130T222426Z-jkXaYp/runs/20261130T222644Z/`.
- GitHub Actions defines package, synthetic and documentation checks and a separate scheduled
  native-mission tier. The local entry points ran in the project image. Hosted execution and
  artifact upload remain unverified.
- The November 19 planner snapshot discrepancy remains open. The current tracked corpus passed
  against historical buildable revision `7b805e74a948a520777263ab709ed31e14b1700f`.
  The original raw bundle and its executed test bytes remain unavailable.
- The isolated tier verifies desktop behavior. Pi steady-state and warm-up load, physical links,
  and hardware qualification require the evidence in [Plan 09](09-pi-deployment-and-recovery.md).

## Repository changes

- Update `tests/blind_torture/`, `tests/seeing_torture/`, `scripts/test-seeing-torture`,
  `scripts/test-flights`, and affected package test metadata. Add launch tests and CI configuration in the
  repository. Keep test instrumentation in dedicated test targets or contexts.
- Update [testing guide](../testing/README.md), [flight-test README](../../src/flight_test/README.md),
  [readiness](../testing/SINGLE-DRONE-READINESS.md), and both runner usage examples. Record archived run
  locations and use relative links to versioned evidence. Include one passing and one failing invocation or
  report example.
- Update `Dockerfile`, Compose overrides or test entry-point scripts where required by the test tier. Keep
  dependencies pinned, the normal Linux and Mac simulator targets usable, and test-only tools absent from
  the native deployment path. Document artifact mounts and headless prerequisites in
  [Linux setup](../setup/LINUX.md) and [macOS setup](../setup/MACOS.md) if those workflows change.
