# Orbit progress can count implausible estimator jumps

## Issue

The controller estimates completed revolutions from changes in observed position around the orbit center. Repeated angular jumps that remain below the current per-sample threshold can contribute distance without evidence the aircraft moved that far in the elapsed time. This is a source-confirmed gap in progress validation.

## Failure mode and location

The later test injected repeated 45-degree changes around a 2 m radius with reported zero velocity. It timed out waiting for the action result. The saved review establishes the timeout and leaves false completed revolution unconfirmed. `OrbitProgress::update` increments a signed angular sum without a timestamp or velocity input. `execute_orbit` calls it when companion receipt time changes, then rejects only a large angular step. [Seeing review](../SINGLE-DRONE-READINESS.md#what-the-existing-evidence-establishes) · [Orbit accumulator](../../../src/vehicle_control/src/orbit_progress.cpp#L24) · [Vehicle orbit monitoring](../../../src/vehicle_control/src/vehicle_control_node.cpp#L1873)

## Root cause

A fixed maximum angle treats an angle step as equally credible regardless of sampling interval and radius. Repeated packets can also count as distinct samples if only local receipt time changes. PX4 native Orbit controls the maneuver. The companion independently decides whether the requested finite revolution count has been observed. That check needs temporal and kinematic evidence. [PX4 multicopter Orbit](https://docs.px4.io/v1.17/en/flight_modes_mc/orbit.html) · [PX4 position and velocity fields](https://raw.githubusercontent.com/PX4/px4_msgs/release/1.17/msg/VehicleLocalPosition.msg)

## Proposed fix

1. Observe advancing source samples in the same estimator revision. Establish a baseline on the first in-band sample. Re-establish a baseline after an allowed gap or out-of-band interval without crediting the gap. Abort on a known local-reference reset or a lapse beyond the degree of observation allowed by the action contract.
2. Before changing the accumulated angle, check elapsed source time, observed displacement, and the maximum plausible travel. A speed envelope times elapsed time plus a measured position-error allowance supplies a distance bound. Use the commanded orbit speed, validated configuration, velocity quality, and measured aircraft tracking to select it. Apply a matching angular bound derived from radius and interval. Keep a cap below the angle where wrapping makes the direction ambiguous.
3. Where velocity is valid, compare tangential motion and displacement with a tolerance for noise and update rate. Isolated position or velocity noise should avoid earning progress. Define a bounded discontinuity policy that resets the sample baseline or aborts after repeated invalid evidence. Preserve signed progress for legitimate reversals. Evaluate radial, altitude, and requested yaw criteria separately.
4. Record accepted sample times, displacement, angle, and the reason for rejected evidence in test artifacts. Report completion only after valid observed progress reaches the request and the documented hold or handoff is confirmed. Use the [authority-aware recovery policy](10-orbit-recovery-after-takeover.md).

## Verification

- Give the teleport case a separate result budget that covers the configured orbit deadline plus hold confirmation. Record pre-recovery progress so action timeout and false completion can be distinguished.
- Unit test clockwise and counterclockwise travel, angular wraparound, reverse movement, timestamp duplicates, lost samples, radial exits, near-zero elapsed time, and repeated subthreshold jumps. Check that invalid steps never change accumulated progress.
- Run a healthy SITL orbit at minimum and maximum supported radius and representative speed. Compare measured angular progress with position, velocity, estimator revisions, and a separate physical or simulation ground-truth trace.
