# Torture-test evidence can mix harness errors with application findings

## Issue

The test result, cleanup outcome, run provenance, and simulator or flight validation level are independent. An aggregate verdict can hide which assertion failed and which node exited. For the November 19 suites, the checkout contains summaries and source but lacks the original per-case reports cited by the readiness review.

## Failure mode and location

The retained November 13 run has 17 cases with contract assertion failures and 16 cases with shutdown errors. Eight cases have both. The later review records two takeoff harness errors that passed after correction and an out-of-range planner snapshot probe whose saved log disagrees with the current suite corpus. The planner discrepancy remains unresolved and does not establish acceptance of NaN input. An initial combined-sanitizer run also lacked expected UBSan file output, which a separate UBSan run recovered. [November 13 report](../../../run-logs/torture/verified-20261113-s1731/report.md) · [Readiness evidence](../SINGLE-DRONE-READINESS.md#what-the-existing-evidence-establishes) · [Combined instrumentation report](../../../run-logs/torture/sanitized-20261113-s1731/report.md) · [Separate UBSan report](../../../run-logs/torture/ubsan-file-logging-20261113-s1731/report.md)

The blind runner hashes the suite files and records seed, limits, and results. The seeing runner hashes its test and source inputs. The older retained runner also records command arguments and executable hashes in case event traces. Current repository ignore rules intentionally keep `run-logs/` out of tracked source. [Blind runner](../../../tests/blind_torture/run.py#L184) · [Seeing runner](../../../tests/seeing_torture/run.py#L117) · [Ignore rules](../../../.gitignore)

## Root cause

Input-file hashes alone cannot identify which installed executable, shared library, or Python module a case ran. An aggregate report also loses information if it forces an assertion failure and a cleanup error into one classification. The cause of the particular snapshot discrepancy remains unresolved without the raw bundle and exact executed source. The November 13 evidence ties the duration conversion defect to direct sanitizer output.

## Proposed fix

1. Build and execute from an immutable input snapshot in the existing isolated harness. Save the commit, patch for any dirty tracked inputs, exact test snapshot, effective node parameters, image digest, ROS and PX4 versions, binary hashes, and resolved Python module paths. Record the seed, case filter, node CLI, sanitizer options, and start and end times.
2. Record assertion results and teardown results as separate fields. Include explicit harness error, watchdog timeout, intended process signal, unexpected process exit, and missing output classifications. Keep the short report, machine-readable summary, JUnit, and raw evidence joined by case ID. [JUnit XML output guidance](https://docs.pytest.org/en/stable/how-to/output.html#creating-junitxml-format-files)
3. Store each complete run bundle under a stable release or CI artifact identifier with a manifest and checksums. Keep synthetic peer, SITL, and hardware records identifiable from the manifest. Preserve earlier reports alongside corrections and link to an immutable reference after retention is established.
4. Use separate AddressSanitizer and UBSan runs with a known diagnostic control for each tool. Require the control to produce its expected artifact and confirm the report indexes it before treating empty sanitizer files as evidence. [GCC instrumentation](https://gcc.gnu.org/onlinedocs/gcc/Instrumentation-Options.html)

## Verification

- Rebuild and rerun the corrected takeoff controls and the planner snapshot case. Verify the archived corpus matches every logged probe label and input.
- Exercise an intentional assertion failure, a teardown failure, an injected process death, and a harness timeout. Confirm reports retain both failures when a case has both. Check that the configured supervisor kills only its owned processes.
- Restore a completed bundle in a fresh checkout, validate file hashes and the report schema, and follow each result to its raw evidence. Record any missing historical files as missing in the corresponding review.
