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
