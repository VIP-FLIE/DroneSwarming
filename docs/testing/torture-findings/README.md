# Torture-test findings and proposed fixes

The write-ups use the November 13 raw runs and November 19 blind and seeing observations. Current source references use commit `149d788` and the project's pinned ROS 2 Jazzy, PX4 v1.17.0, and MAVSDK 4.2.0 stack. Proposed verification includes synthetic-peer and SITL checks. It records no new runtime or physical-flight result. [Retained raw report](../../../run-logs/torture/verified-20261113-s1731/report.md) · [Blind findings](../../../tests/blind_torture/FINDINGS.md) · [Seeing-suite review](../SINGLE-DRONE-READINESS.md#what-the-existing-evidence-establishes)

The raw November 13 reports are local ignored artifacts. The raw November 19 reports were absent from the reviewed checkout. The checked-in summaries provide the available November 19 evidence. A fresh clone can open the source and summary links. Raw-run links require the matching local artifact directory.

## Control and mission behavior

| Finding | Primary implementation boundary |
| --- | --- |
| [01. Success after PX4 or pilot takeover](01-flight-authority-on-mode-exit.md) | Vehicle action phase checks and executor result acceptance |
| [02. Heartbeat after telemetry or executor loss](02-offboard-heartbeat-after-loss.md) | Application supervision and PX4 setpoint publisher |
| [03. Timed trajectory skips intermediate targets](03-timed-trajectory-skips-targets.md) | Trajectory schedule and measured route progress |
| [04. Local targets survive an estimator reset](04-local-estimator-resets.md) | PX4 adapter snapshot, local target revision, and publication |
| [05. Unsolicited Offboard targets](05-unsolicited-offboard-setpoints.md) | Vehicle-control ownership and publisher |
| [06. Trajectory cancellation reports hold early](06-trajectory-cancellation-hold.md) | Vehicle action result and measured settle checks |
| [07. Landing blocked by an unconfirmed child](07-landing-behind-unconfirmed-child.md) | Executor cancellation, dispatch, and independent recovery |
| [08. Old or unknown telemetry appears current](08-telemetry-freshness-and-validity.md) | PX4 sample ordering and application state contract |
| [09. Invalid mission tail discovered after dispatch](09-whole-mission-preflight.md) | Mission preflight and shared launch limits |
| [10. Orbit recovery after takeover](10-orbit-recovery-after-takeover.md) | Vehicle mode acquisition and recovery authorization |
| [11. Runtime flight disable is ineffective](11-runtime-flight-enable-parameter.md) | Startup parameter descriptors and effective enablement |
| [12. Expected command acknowledgment is lost](12-command-acknowledgment-correlation.md) | PX4 adapter command exchange and DDS history |
| [13. Request bursts exceed reply budgets](13-request-burst-reply-loss.md) | ROS client pacing, admission, and callback scheduling |
| [14. Impossible onboard mission progress](14-native-mission-progress-validation.md) | Executor result validation and MAVLink mission identity |
| [15. Local navigation bypasses the command envelope](15-local-navigation-envelope.md) | Resolved geometry and vehicle admission |
| [16. Position overflow and planner scalar underflow](16-numeric-conversion-boundaries.md) | ROS and PX4 field encoding |
| [17. Implausible orbit progress](17-orbit-estimator-progress.md) | Source samples and measured revolution accounting |
| [18. Deadline overflow and inconsistent duration bounds](18-action-deadline-overflow.md) | Public admission and steady-clock deadlines |

## Shutdown and test evidence

| Finding | Evidence status |
| --- | --- |
| [19. Planner signal shutdown](19-planner-signal-shutdown.md) | Historical traceback identifies an invalid ROS context during wait-set construction |
| [20. Controller teardown and action lifetime](20-controller-teardown-and-action-lifetime.md) | Historical controller abort cause unresolved. The worker's missing terminal-result path is visible in source |
| [21. Test evidence and provenance](21-test-evidence-provenance.md) | Missing raw reports, confirmed harness errors, and an unreconciled snapshot probe |

## Implementation dependencies

- Establish [setpoint ownership](05-unsolicited-offboard-setpoints.md) and [telemetry validity](08-telemetry-freshness-and-validity.md) before changing [heartbeat supervision](02-offboard-heartbeat-after-loss.md), [mode-exit handling](01-flight-authority-on-mode-exit.md), [reset handling](04-local-estimator-resets.md), or [orbit recovery](10-orbit-recovery-after-takeover.md).
- Share [settled hold](06-trajectory-cancellation-hold.md) between local actions. Keep [child reconciliation and landing](07-landing-behind-unconfirmed-child.md) at the executor boundary and confirm native PX4 postconditions separately.
- Apply [whole-mission preflight](09-whole-mission-preflight.md) with [deadline validation](18-action-deadline-overflow.md). Keep [resolved geometry](15-local-navigation-envelope.md) and [wire encoding](16-numeric-conversion-boundaries.md) as consecutive checks at their owning boundaries.
- Validate [native mission progress](14-native-mission-progress-validation.md) before scheduling dependent stages. Apply [observed-route progress](03-timed-trajectory-skips-targets.md) and [measured orbit progress](17-orbit-estimator-progress.md) to their respective local operations.
- Preserve the [evidence bundle](21-test-evidence-provenance.md) for shutdown, acknowledgment, and overload regressions. The [single-drone readiness review](../SINGLE-DRONE-READINESS.md) records the project acceptance gates.
