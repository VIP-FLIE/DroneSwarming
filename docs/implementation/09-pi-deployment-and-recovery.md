# Raspberry Pi deployment and PX4 recovery

## Issue and evidence

The branch adds a pinned native ARM64 MAVSDK build and a Mac ARM64 simulator target. The Pi guide still
records native build, bench link and hardware qualification as open. At `6040ccb`, both C++ packages
required `ament_cmake_gtest` even when the Pi deployment build excluded application test dependencies. The
existing process-loss evidence covers one killed application process with other links available. It gives no
result for Pi power loss, combined link failure, invalid GNSS or simultaneous failsafes.
[Pi build](../setup/HITL-PI-SETUP.md) · [Vehicle build](../../src/vehicle_control/CMakeLists.txt) ·
[Executor build](../../src/mission_execution/CMakeLists.txt) ·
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

## Build preparation checkpoint

The deployment and qualification procedures use separate CMake build and install prefixes. The
`vehicle_control` and `mission_execution` manifests declare `ament_cmake_gtest` as a test dependency.
Package-owned discovery runs only with `BUILD_TESTING=ON`. The pinned Jazzy `ament_cmake_ros` underlay
requires `ament_cmake_gtest` when generating ROS interfaces, including with `BUILD_TESTING=OFF`. A
workspace build with global GoogleTest discovery disabled stopped in `swarm_interfaces`.

The November 30, 2026 build used Linux amd64 Docker Engine 29.8.2 and project image
`sha256:cc5ca5037f4ad316e67d2c0c6ffac47b4959cdfdf48222d37a1e11a1bbf0003b`. The container reported
Ubuntu 24.04, GCC 13.3, CMake 3.28.3, ROS 2 Jazzy, PX4 and `px4_msgs` v1.17.0, Micro XRCE-DDS Agent
2.4.3, MAVSDK 4.2.0, and Ruff 0.17.1. The workspace was built in fresh directories with
`colcon build --symlink-install --executor sequential --cmake-args -DBUILD_TESTING=OFF` and its
testing-enabled counterpart. The tests used `colcon test` and `colcon test-result --verbose`.

| Check | Result |
| --- | --- |
| amd64 deployment build | Eight packages built. Both affected packages registered zero tests. Both ELF64 x86-64 nodes resolved their shared libraries without GoogleTest linkage. Vehicle control resolved `/lib/libmavsdk.so.4`. |
| amd64 qualification build | Eight packages built with `BUILD_TESTING=ON`. |
| Baseline tests at `6040ccb8ec66d1140d1dfebebb5cdeb162613b4a` | The full build passed. The cache-disabled rerun reported 154 tests and three failure entries from two `test_px4_adapter` fixtures and their CTest wrapper. An earlier run also encountered a planner-flow timeout and two Ruff errors on the read-only source mount. |
| CMake discovery | Package-level traces show direct GoogleTest discovery on the baseline with testing disabled and on the changed source with testing enabled. The changed source with testing disabled omits direct discovery in both packages. |
| Native Raspberry Pi 4 | Pending clean arm64 deployment and qualification builds, ABI and linker evidence, link and recovery qualification, and resource measurements. |
| Apple Silicon Mac | Compose resolves the matching pins and `mac-simulation` target for `linux/arm64`. The native Mac build remains unverified. |

The build transcripts, source patch, image versions, linker output, CMake traces, and test-result XML
are recorded under `run-logs/qualification/plan-09-20261130/`.

## SITL recovery evidence

The [recovery runner](../../tests/sitl_recovery.py) observed PX4 over a loopback MAVLink link
separate from the application and the Micro XRCE-DDS Agent. The November 30, 2026 runs built
the application at `87db3856f3f763dcdd3fa66d3f54f8bfa58011db` with `BUILD_TESTING=OFF` in
the pinned Linux amd64 image. PX4 and `px4_msgs` were v1.17.0. The simulator used `vip_x500`
in `vip_windy`. The headless tier kept preflight checks enabled and ran each case in a fresh
container with only the loopback interface.

| Case | Observed recovery |
| --- | --- |
| RECOVERY-01, `20261130T231414Z` | PX4 stayed in Mission after the application stopped. Independent Hold settled with 0.258 m maximum horizontal drift over 3 s. After DDS discovery removed the killed process, startup with flight commands disabled rejected a fresh ROS Land goal and preserved Hold. Independent MAVLink Land ended in disarm. Maximum distance from the start was 14.202 m. |
| RECOVERY-02, `20261130T231209Z` | Terminating the XRCE agent invalidated application PX4 status after 0.670 s. PX4 stayed in Mission until independent Hold. Maximum Hold drift was 0.178 m over 3 s. MAVLink Land ended in disarm. Maximum distance from the start was 17.032 m. |
| RECOVERY-03, `20261130T231310Z` | Terminating the application and withdrawing ground-station heartbeats activated the data-link failsafe. PX4 entered Hold before Land. MAVLink reported armed Land with the failsafe active after 13.029 s and ground detection and disarm after 26.064 s. The ULog confirmed ground-station loss and failsafe activation. Maximum distance from the start was 36.090 m. A repeat, `20261130T232054Z`, passed the automated ULog assertion. |
| RECOVERY-04, `20261130T231840Z` | The accelerated battery reached the critical warning in armed Mission. The ULog recorded armed failsafe Land 5.016 PX4 seconds after the warning. Independent telemetry confirmed ground detection and disarm. Maximum distance from the start was 43.511 m. |
| RECOVERY-05, `20261130T231950Z` | PX4 accepted and read back the 22 m horizontal fence in airborne Mission. The ULog recorded a fence breach, then armed failsafe Land 5.016 PX4 seconds later. Independent telemetry confirmed ground detection and disarm. Maximum distance from the start was 31.352 m. |
| RECOVERY-06, `20261130T232109Z` | PX4 detected loss of the simulated MAVLink manual control input while ground-station heartbeats continued. The ULog recorded armed failsafe Land 5.016 PX4 seconds after manual-control loss. Independent telemetry confirmed ground detection and disarm. Maximum distance from the start was 4.244 m. |

RECOVERY-03 read back `COM_DL_LOSS_T=5`, `NAV_DLL_ACT=3`, `COM_FAIL_ACT_T=5`, and
`COM_DISARM_LAND=2`. Those values and the 75 m test containment radius apply to isolated
simulation. The timed observations use the harness monotonic clock. The evidence includes a
restart attempt that timed out while the old DDS endpoint was still discoverable.

Run commands and simulation limits are in [PX4 recovery scenarios](../testing/README.md#px4-recovery-scenarios).
Raw evidence is under `run-logs/qualification/plan-09-recovery-87db385/`. Open checks include
Additional position-loss profiles, simultaneous failsafes, physical RC, commissioned link behavior,
and verification of the physical recovery areas. The local Docker cache did not contain the pinned ARM64 base. The host is amd64
with QEMU AArch64 8.2.2 available.

### Gazebo position-estimate loss

In PX4 v1.17.0, `SimulatorMavlink` handles the GNSS fault emitted by `failure gps off`.
The pinned Gazebo bridge reads live parameter updates and publishes GNSS without a fix
when `SIM_GPS_USED` is below 4.
[PX4 failure injection guide](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/docs/en/simulation/failsafes.md#sensorsystem-failure) · [Gazebo GNSS callback](https://github.com/PX4/PX4-Autopilot/blob/d6f12ad1c4f70ad3230afd7d86e971421e02fef4/src/modules/simulation/gz_bridge/GZBridge.cpp#L713)

In the isolated `20261130T235946Z` probe, a native mission was armed and airborne in
Gazebo Sim 8.15.0 with the pinned PX4 binary. The probe set the simulation-only
`SIM_GPS_USED` parameter from 10 to 0 over the loopback MAVLink connection.
`EKF2_NOAID_TOUT=5000000` µs and `COM_POS_FS_EPH=5` m retained their effective defaults.
Ground-station heartbeats continued. The application used the verified `87db385`
deployment overlay with `BUILD_TESTING=OFF`. The observation harness was from `af43003`.

| PX4 observation | Time after setting the simulation parameter |
| --- | --- |
| Firmware GNSS fix type 0 | 0.004 s |
| Global and local position invalid | 5.056 s |
| Armed failsafe in native Descend mode | 5.068 s |
| Land detector reported ground | 13.756 s |
| PX4 disarmed | 15.772 s |

Times use the ULog clock. Independent MAVLink also confirmed the loss of fix, reported the
fallback as Land, and confirmed ground detection and disarm. Gazebo ground truth measured a
40.410 m maximum horizontal distance from the pre-arm position, within the 75 m simulation
containment radius. The probe, ULog, parameter readback, and independent observations are under
`run-logs/qualification/plan-09-position-87db385/`.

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
