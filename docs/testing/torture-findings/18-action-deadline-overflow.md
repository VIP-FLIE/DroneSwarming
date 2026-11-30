# Action deadline conversion requires bounds before clock arithmetic

## Issue

An old vehicle-control build accepted a finite navigation timeout that overflowed conversion to the steady clock’s integral duration. The current navigation path rejects that input. Public orbit duration checks remain inconsistent across layers, and the raw mission-tail path can defer invalid input until after the native prefix starts.

## Failure mode and location

The November 13 UBSan case submitted `3e38` seconds, recorded an out-of-range intermediate value of `3e47`, and identified `deadline_after` and `execute_navigation` in the stack. The current vehicle and public navigation goal validators cap durations at 3,600 seconds. Current standalone orbit in `mission_execution` checks only finite and positive before calculating its public result deadline. That executor helper saturates very large values at `steady_clock::time_point::max()`. The old sanitizer overflow is therefore a historical vehicle-control result. The current executor finding is early admission of an invalid duration and an oversized waiting budget. Vehicle control independently rejects standalone orbit above 3,600 seconds. [UBSan trace](../../../run-logs/torture/ubsan-file-logging-20261113-s1731/000-test_unrepresentable_timeout_is_rejected-s1731/vehicle_control/ubsan.64#L1) · [Vehicle navigation admission](../../../src/vehicle_control/src/vehicle_control_node.cpp#L274) · [Executor orbit admission and saturation](../../../src/mission_execution/src/mission_execution_node.cpp#L304)

## Root cause

The historical code used finite input as a proxy for representable integer clock ticks. Duration conversion can scale the numeric value before an integral cast. Current differences arise because a duration's application bounds are attached to individual paths, and saturation in one helper hides an invalid input contract. A representable deadline by itself can still be operationally unreasonable. [C++ duration conversion](https://eel.is/c++draft/time.duration.cast) · [C++ floating-to-integer conversion](https://eel.is/c++draft/conv.fpint)

## Proposed fix

1. Validate each external duration once at admission using its operation-specific domain. Preserve zero-as-default where the interface documents it. Require a positive bounded orbit timeout for both standalone and raw mission tails. Apply the separate existing planner or waypoint limit where it is narrower. Reject invalid input as part of [whole mission preflight](09-whole-mission-preflight.md).
2. Use the validated effective duration for every worker deadline. For composed budgets, check addition and multiplication before converting. Bound waypoint counts and make response, tracking, retry, cancellation, and landing grace budgets explicit. A legitimate long route budget can exceed a per-waypoint limit.
3. Use a checked deadline constructor at the remaining steady-clock boundaries. Require finite nonnegative input, enforce the domain bound, and prove conversion and addition are representable before casting. Report an invalid duration or configuration as an explicit error with the operation name. Remove reliance on saturation as a normal handling path for goal values.
4. Pass one absolute outer deadline through wait and transition helpers. Intersect the remaining time with each stage budget so retries, prestream, and cleanup cannot multiply an advertised bound. If recovery requires a separate grace period, publish its separate contract and outcome.

## Verification

- Rerun the historical navigation sanitizer case as a rejected-goal regression, with the compiler’s `float-cast-overflow` check explicitly enabled.
- Exercise each duration at its exact limit, the next representable value above it, zero with and without a default, a negative value, NaN, infinity, and a finite value far outside the supported range. Assert zero flight child or arming side effects for invalid mission tails.
- Test composed budgets and retries near the outer deadline with a controlled monotonic clock. Verify the actual error and terminal state. [GCC conversion instrumentation](https://gcc.gnu.org/onlinedocs/gcc/Instrumentation-Options.html)
