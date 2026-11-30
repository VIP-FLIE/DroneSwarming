# Raspberry Pi deployment and PX4 recovery

## Issue and evidence

The branch adds a pinned native ARM64 MAVSDK build and a Mac ARM64 simulator target. The Pi guide still
records native build, bench link and hardware qualification as open. Both C++ packages discover
`ament_cmake_gtest` unconditionally while the documented Pi runtime build excludes test dependencies. The
existing process-loss evidence covers one killed application process with other links available. It gives no
result for Pi power loss, combined link failure, invalid GNSS or simultaneous failsafes.
[Pi build](../setup/HITL-PI-SETUP.md) · [Vehicle build](../../src/vehicle_control/CMakeLists.txt#L7) ·
[Executor build](../../src/mission_execution/CMakeLists.txt#L7) ·
[Readiness evidence](../testing/SINGLE-DRONE-READINESS.md#what-the-existing-evidence-establishes)

## Implementation

1. Move test-only discovery into the applicable build condition and install dependencies through declared
   package metadata wherever rosdep provides them. Maintain matching PX4/ROS/MAVSDK releases. Build the same
   revision in Linux amd64 Docker, Mac ARM64 simulation, and a clean Ubuntu 24.04 ARM64 Pi 4 environment.
   Record intended ABI and `ldconfig` resolution. Retain a test-enabled Pi configuration separate from the
   deployed runtime build. Keep Gazebo, QGroundControl, build tools where removable, and CI instrumentation
   off the commissioned flight runtime.
2. Document one deployable profile with effective process list, memory and storage footprint, startup
   settings and aircraft binding. Run the agent locally on the Pi and verify the actual flight-controller
   DDS and MAVLink link independently. Use separate links or the documented, verified routing arrangement.
   Use local process supervision if needed and preserve disabled startup and explicit re-admission after a
   process restart. A restart has no authority to re-arm or resume an existing goal. Record how logs rotate
   and how an operator identifies the latest effective profile and build.
3. Commission PX4's existing safety functions on the actual aircraft. Record effective preflight checks and
   parameter exports for Offboard loss where applicable, RC or manual-control loss, ground data-link loss,
   lost position, battery, fence, Return or recovery behavior, land detection and disarm. Distinguish
   continued stored mission, verified Hold, Return, landed and unconfirmed outcomes. Validate recovery
   geometry and altitude references against site and measured clearance. The base case must function with
   the ground station absent after any authorized request. Data-link failsafe and ground station heartbeat
   are separate from peer liveness and local Pi health.
   [PX4 v1.17.0 failsafe configuration](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/docs/en/config/safety.md)
   · [PX4 failsafe simulation](https://docs.px4.io/v1.17/en/simulation/failsafes)
4. Establish the independent pilot recovery path and record it in the flight card. Demonstrate availability
   on the commissioned link when ROS, the Pi, or a network path is unavailable. Use independent telemetry or
   observation for claimed touchdown and stopping behavior. Keep the aircraft in its existing PX4 failsafe
   or pilot-selected mode when the application loses authority.
   [Existing qualification gates](../testing/SINGLE-DRONE-READINESS.md#qualification-sequence-and-acceptance-evidence)
5. Run the intended process and payload workload on the 4 GB Pi. Record peak resident and proportional
   memory where available, CPU utilization, scheduler latency, maximum publication gaps where enabled,
   command and telemetry response distributions, storage I/O, link rates, temperature, throttling, and
   undervoltage. Include logging, boot and shutdown, prolonged nominal load, and reconnect bursts. Use the
   existing Pi-to-desktop SITL split before hardware flight. Set acceptance limits from measured resource
   headroom and PX4 deadlines. Evaluate process or dependency consolidation only if results identify a
   bottleneck and verify that fault isolation survives the change.
6. Establish the usable duration and reserve for the actual battery, payload, wind and route geometry.
   Record energy estimates and measure launch, route, recovery and landing time. Feed approved limits into
   04 and the flight card. Survey departure and landing coordinates, confirm AMSL versus other vertical
   datums, and compare measured landing dispersion against the declared safe area.

## Acceptance tests

| Test | Required assertion |
| --- | --- |
| Clean native build with and without tests and matching container targets | Effective binaries and libraries resolve against the declared versions. Runtime build needs no gtest package. All applicable tests and the Mac ARM64 build path report their actual outcomes |
| Props-off DDS and MAVLink identity, service availability, and reconnect | Both links bind to the same physical flight controller. Build and configuration snapshots identify the airframe and pin set |
| SITL fault matrix with Pi application and link losses, ground station present and absent, RC and position loss, battery and fence | Recorded PX4 state follows the approved profile and remains within the approved recovery area. The app does not defeat PX4 recovery |
| Actual Pi soak with workload for the duration required by the readiness checklist | Measured timing and resources fit documented limits, without resource exhaustion or loss of control health |
| Independent operator recovery and staged native qualification | Perform props-off and applicable supervised gate checks in the existing order. Record measured stop and landing conditions, logs, profile hash and operator observations |

## Repository changes

- Update `vehicle_control` and `mission_execution` CMake conditions, package metadata, `.env`, `Dockerfile`,
  `compose.yaml`, `compose.macos.yaml` and `scripts/install-mavsdk-pi` where the build changes. Keep builds
  repeatable and preserve GUI and headless developer workflows.
- Update [native Pi setup](../setup/HITL-PI-SETUP.md), [Pi-to-SITL setup](../setup/pi-desktop-sim.md),
  [Linux setup](../setup/LINUX.md), [Mac setup](../setup/MACOS.md), and root operating instructions. Include
  the manifest and an explicitly simulated recovery-profile example. Label aircraft-specific parameter
  evidence and any unverified profile.
- Extend the 08 harness or existing `flight_test` to capture link loss and recovery evidence. Link the
  static test, log and parameter artifacts from [readiness](../testing/SINGLE-DRONE-READINESS.md). Keep the
  original historical run records.
