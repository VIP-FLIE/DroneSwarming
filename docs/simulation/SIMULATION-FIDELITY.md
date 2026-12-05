# Simulation fidelity

Use the [headless qualification runner](../testing/GPS-SOLO-RUNNER.md) to exercise one PX4 SITL instance with Gazebo Harmonic. Both the `calm` and `windy` variants use the project's X500 model and simulated sensors over a flat world. The `windy` variant applies 5 m/s of wind. Gazebo supplies an independent world pose for `x500_0`. The runner records firmware state, ROS action progress, DDS actuation, simulator time, and world pose for comparison.

| Evidence source | Use |
| --- | --- |
| Workspace package tests | Verify deterministic logic, launch graph, and application interfaces |
| Synthetic DDS peer | Verify admission, sequencing, cancellation, source-time handling, and zero-actuation rejection against controlled telemetry |
| PX4 SITL and Gazebo | Verify mode changes, motion, containment, timed hold, touchdown, and firmware fallback when the corresponding scenario reaches its physical preconditions |
| Hardware commissioning | Verify the real estimator, airframe, radios, sensors, deployment, and operator recovery |

Run `./scripts/test-workspace sitl passive` to verify the live simulator, XRCE-DDS connection, and passive startup. Use `dual` or `wrong-id` to verify assignment rejection on the same firmware path. The recorded physical flight scenarios stopped at the stock PX4 profile's GCS preflight check. Synthetic completion establishes action order and guarded landing behavior against the peer model. Flight dynamics and firmware fallback still require measured SITL evidence. [Solo integration record](../implementation/GPS-SOLO-INTEGRATION.md)

The headless world has a flat ground plane and no aerial obstacles. The solo application scope covers local command authority and bounded geographic execution. Perception, collision avoidance, and coordination require separate implementations and acceptance cases. Real radio and sensor faults require hardware commissioning.
