# GPS solo rebuild history audit

[Design and implementation plan](GPS-SWARM-REBUILD.md) · [Test recovery and qualification](GPS-SWARM-QUALIFICATION.md)

## Integration base and refs

The checkout was clean at the start of the first audit on December 4, 2026, Eastern time. The handoff's `preserved-pre-mavlink-dev` corresponds to local `preserved_premavlink_dev` at `d8c2b17a9c983da696db32cbdb13876870bc8b0d`. Its first parent `77468b6c8bebfc4613257e7e6ddfcae28b16ecc1` is the newest reachable integration commit before `fec930a` entered the integration history. It has the same tree as `66c6bb8` and contains the pre-upload application-controlled route. `codex/gps-solo-rebuild` starts at `77468b6`. Keep the preserved branch as a historical reference. The GitHub branch list returned `dev`, `docker-pi`, `gh-pages`, and `main`. Direct commit lookups matched the first three relevant local tracking tips for `dev`, `docker-pi`, and `main`. The full-depth clone has zero local tags.

| Local branch | Tracking or historical ref | Tip | Relationship and audit result |
| --- | --- | --- | --- |
| `codex/gps-solo-rebuild` | | `77468b6` (base) | Selected base, pre-upload first parent of merge PR #44. |
| `preserved_premavlink_dev`, `dev` | | `d8c2b17` | Historical preserved tip. Includes MAVSDK and PX4 mission upload. Local `dev` is 175 commits behind `origin/dev`. |
| | `origin/dev` | `cdd9a4a20b3fd08c449325c80dba9a5ba74fbc68` | Selected base is an ancestor, 177 later commits. Source for test isolation, telemetry, recovery and fleet experiments. |
| `docker-pi` | `origin/docker-pi` | `d44e42cedce47c0df1dec8dd51e436395d0c80d8` | “Docker Py.” Selected base is an ancestor, 179 later commits. |
| `main` | | `0a555ae` | 27 commits behind `origin/main`. |
| | `origin/main`, `origin/HEAD` | `40b3874` | Baseline ancestor. Supplies the release-side parent of PR #43. |
| `px4-offload` | `origin/px4-offload` | `fec930a` | Second parent of the preserved tip. GPS migration and actual MAVSDK introduction. |
| `torture-test` | `origin/torture-test` | `feeef9e` | One commit after the preserved tip. Its tree matches merge `cbf22b1` on both newer branches. |
| | `origin/issues` | `44734561582e93bdc895c6b8599e0480cc2a2fcd` | One unique commit from `66c6bb8`. Neither newer branch contains it. |
| `test-suite` | `origin/test-suite` | `0b0e58a` | Baseline ancestor. Physical flight runner and Offboard state machine. |
| `learn` | `origin/learn` | `54c8f5a` | Baseline ancestor via PR #40. Planner, public command boundary, and windy X500 world. |
| `pi-running` | `origin/pi-running` | `89f4386` | Baseline ancestor. Pi access and Wi-Fi AP setup documentation. |
| `tmux` | `origin/tmux` | `6273d99` | Baseline ancestor. Native Pi HITL and development setup documentation. |
| `codex/px4-ack-logging` | `origin/codex/px4-ack-logging` | `8c87ce9` | Baseline ancestor. Early DDS command and ACK fixes. |
| `getting-flying` | | `9d85843` | Baseline ancestor via PR #27. Early flight integration. |
| | `origin/dmihovch-patch-1`, `origin/dmihovch-patch-2` | `f4aad95`, `a283308` | Baseline ancestors. Jazzy setup links in the HITL guide. |
| | `origin/Docker-v1-Playground`, `origin/Pre-Docker-Playground` | `0dc0c1a`, `ff51e0f` | Baseline ancestors. Earlier development container and documentation history. |
| `gh-pages` | `origin/gh-pages` | `e481f80` | Website files only at the tip. Exclude from application recovery. |

The merge base of `origin/dev` and `docker-pi` is `ab4e3e04707c184fcaa9e93bafb5454a17f94536`. `git rev-list --left-right --count origin/dev...docker-pi` returns `2 4`. The left side contains the native Pi installer update `f46d737` and merge `cdd9a4a`. The right side contains `e0c9d9e`, `b135bb2`, `ec1ba4f`, and `d44e42c`. The selected base is the merge base with both newer tips. `origin/issues` contains one commit after `66c6bb80f905d2ad9a730566ef3749f6678f9fb4`, with two commits on the selected-base side. `40b3874` and `77468b6` are newer than `4473456` and have the same tree as its parent. The clean base and test-source commits serve different purposes.

## Introduction and dependency sequence

| Commit and source | File-level evidence |
| --- | --- |
| `71fd48b` in the Docker playground ancestry | Adds the development `Dockerfile` and `compose.yaml`. This container lineage is distinct from the production Pi target. |
| `0bdbcf7`, `6273d99`, `89f4386` in baseline ancestry | Native Pi/HITL setup in `docs/setup/HITL-PI-SETUP.md`, with a Jazzy/PX4 environment and later AP notes. Reuse version and setup evidence. Hardware transport and network provisioning belong to later work. |
| `f19b7d2` → `178a12c` → `0b0e58a` on `test-suite` | Physical test evolution in `scripts/test-flights` and `src/flight_test/flight_test/runner.py`. `0b0e58a` revises trajectory scoring and the Offboard state machine. |
| `54c8f5a` → `66c6bb8` | `mission_planner` compiles its own JSON. The executor's `execute_mission` runs application takeoff, navigation, optional orbit, and land children. `ExecuteWaypointMission.action` already exists here as an application interface. The source sends individual ROS actions through the Offboard backend. |
| `4473456` on `origin/issues` | Adds `scripts/torture-tests`, `src/vehicle_control/test/torture/`, documentation, and test registration to `66c6bb8`. Changes are limited to the harness and its wiring. |
| `fec930a7e65cdea7d733afc885dc0e91fedd6744` → `d8c2b17` | `Dockerfile` installs MAVSDK 4.2.0 for amd64. `vehicle_control/CMakeLists.txt` finds and links it. New `src/onboard_mission.cpp` builds and transfers MAVLink mission items through `MissionRaw`. `src/onboard_mission_execution.cpp` enters PX4 Mission, uses native progress and requests Hold on interruption. `FlyMission.action` joins this backend to the executor. The same commit adds `GeographicPosition.msg`, the GPS planner outputs, and shared geodesy. Preserve the geographic work and unwind the backend-specific paths. |
| `feeef9e` → `cbf22b1a7b9b4a5fc931510abe51f34a802d5aab` | Adds both `tests/blind_torture/` and `tests/seeing_torture/` after native mission offload and before the arm64/macOS expansion. These suites inherit the baseline MAVSDK link even for cases that exercise Offboard. |
| `149d788d665e13189c245357faca13024659b1a0` → `d9ec667` | Expands MAVSDK to arm64 builds and macOS simulation. Changes `Dockerfile`, `.env`, Compose and host scripts. `cf4ff01` adds native Pi installers on the same merge side. These rely on the mission backend introduced by `fec930a`. |
| `e0c9d9eec8b366ac595f55aa11386ea3ca47335c` → `b135bb2` → `ec1ba4f` → `d44e42c` | Adds arm64 `pi-base`, `pi-build`, `pi-runtime`, Compose, launch supervisor and host provisioning. Later commits narrow build dependencies, set copy permissions and simplify `scripts/pi`. The Pi image still compiles MAVSDK mission plugins, installs the XRCE agent, and copies an application that links MAVSDK. |

The project-level introduction is `fec930a`. Earlier trees contain references to QGroundControl and the PX4 system ID, and upstream PX4 can contain MAVLink firmware modules. The earlier ROS application, build and synthetic harness use ROS 2/PX4 messages for command transport without a MAVLink library or mission-transfer client.

## Pre-migration test snapshot

`origin/issues` at `44734561582e93bdc895c6b8599e0480cc2a2fcd` is the most complete recorded torture snapshot preceding both project MAVSDK and PX4 mission execution. Its parent is `66c6bb8`, also the parent of `fec930a`. The source diff adds 36 `TortureTests` methods. `scripts/torture-tests` invokes `src/vehicle_control/test/torture/run.py` in a sourced Jazzy environment or re-enters through the Compose `development` service. `suite.py` runs the installed planner, executor and control nodes using a synthetic `px4_msgs` peer. `vehicle_control/package.xml` declares ROS Python and interface test dependencies, and its CMake registers the three report-integrity tests. The snapshot lacks `FlyMission.action`, onboard mission sources, MAVSDK build arguments or linkage, and a MAVLink listener in the harness.

The tracked November 13 report narrative records 11 passing cases, nine contract-failure verdicts and 16 error verdicts, with zero watchdog timeouts at seed 1731. The healthy operation assertions completed. Planner shutdown errors affected overall verdicts. This audit ran `bash -n` on the archived wrapper, confirmed the case count from Python source, and ran all three standalone report-integrity tests from an archive under `/tmp`. All three passed. The host Docker socket denied access, leaving the ROS cases, SITL and Pi image unverified in this audit.

`git log --all` by the `tests/blind_torture/` path locates its introduction at `feeef9e`. Its planner/executor tests call installed nodes through the public ROS interfaces. The vehicle tests use a synthetic PX4 peer and the enabled fixture opens a loopback MAVLink listener. The tracked seed-20261119 result was 27/34. The earliest available pre-migration equivalents for validation, cancellation, dispatch ordering and absence of unsolicited output are in `4473456`. Port the independently authored blind assertions where their contracts apply. Rebuild upload-specific fixtures and add physical coverage through the [qualification plan](GPS-SWARM-QUALIFICATION.md).

## Recovery decisions

“Applies” in this table refers to `git apply --check` against the selected base worktree with documentation edits only. Runtime compatibility requires the target checks in the implementation plan. The audit performed patch checks without applying a patch to the checkout.

| Treatment | Source ref and commit | Paths or behavior | Dependency and port method |
| --- | --- | --- | --- |
| Adapt | Selected base `77468b6`, `px4-offload` `fec930a` | Baseline planner parser and DDS adapter, later `src/swarm_geometry/`, `GeographicPosition.msg`, geographic `VehicleState`, `NavigateTo` GPS branch | Extract geodesy, wire types and eligible projection changes from `fec930a`. The selected base exposes the geographic reference and local-frame revision. Add current geography and GPS targets while excluding all PX4 upload and mode changes. |
| Adapt | `origin/learn` `54c8f5a`, merge `66c6bb8` | `src/mission_execution/src/mission_execution_node.cpp`, old `execute_mission` child sequencing, `docs/architecture/MISSION-ADMISSION-AND-ARBITRATION.md` | Reconstruct action handoffs from the old executor. Preserve the newer geographic interfaces. Historical `waypoint_offsets` were local. |
| Adapt | `origin/issues` `4473456` | `scripts/torture-tests`, `src/vehicle_control/test/torture/{run,peer,python_node,suite,test_reports}.py`, package test wiring | The whole patch passes `git apply --check` against the selected base. Import the supervisor, evidence helpers and applicable tests. Coordinate CMake wiring with the control owner and review the large historical issue report before importing it. Update local-frame goals, clock and peer models, endpoint types and bounds. Exclude unverified issue conclusions from acceptance criteria. |
| Adapt | `origin/torture-test` `feeef9e`, `origin/dev` `c743245`, `4f1bc9b` | `tests/{blind_torture,seeing_torture}/`, `scripts/test-seeing-torture`, `tests/{torture_runner,torture_provenance,test_torture_runner}.py` | The whole `feeef9e` patch conflicts with the selected base README and imports native-specific tests. Use it as a source tree. Keep black-box assertions, scenario isolation, provenance and independent verdicts. `c743245` applies to the imported wrapper, creates its missing artifact parent and isolates IPC. The three named helper/test files from `4f1bc9b` apply as additions. Its whole patch requires the imported suites and later workspace runner. Both ROS-independent runner-control tests passed from the archived `4f1bc9b` test tree. |
| Adapt | `origin/dev` `0ac71d3`, `b7badfe`, `60de298`, `8d69c92` | `src/vehicle_control/src/{px4_adapter,vehicle_control_node,command_transition}.cpp` and synthetic telemetry/ACK tests | Extract ordered freshness, epoch reset, checked conversion and ACK plus observed-mode transitions for DDS. Full changes touch evolved/native control paths. Use `8c87ce9` in ancestry as context for the older ACK implementation. |
| Adapt | `origin/dev` `413978d`, `d3d3b33`, `1f8f4c2`, `9978f39`, `69e3927` | Planner shutdown in `node.py`, executor lifecycle and `child_lifecycle.hpp`, control worker shutdown, command-authority fixtures | Extract bounded shutdown, child correlation and checked deadline behavior. The `1f8f4c2` patch fails at the fixture context on the baseline. Mission deadline and child code require the new step/result contract. |
| Adapt | `test-suite` `0b0e58a`, base `d8c2b17`, `origin/dev` `16d83cc`, `6cfe8e0`, `a8ec2fe`, `51beac2` | `src/flight_test/flight_test/{runner,metrics}.py`, `scripts/test-flights`, trajectory scorer tests | Keep aircraft namespacing, measured intermediate visits, evidence and feasible schedule references. `51beac2` conflicts with the baseline script and references later docs. Retarget the runner to the GPS mission endpoint. |
| Adapt | `origin/dev` `09fc2be`, `8ad8d4a`, `b083a72`, `5a09d4c`, `f4df099`, `ab1bf47` | `tests/run-headless-sitl`, `tests/sitl_recovery*.py`, `tests/run-fleet-sitl` and `tests/fleet_sitl_checks.py` | Extract isolated single-aircraft launch, ULog evidence, namespaced routing and independent pose observations. Retain the dual harness as future reference. Remove the GCS-heartbeat, MAVLink dialect, native-progress and native-recovery assumptions from required checks. Verify effective failsafe configuration with the GCS path absent. |
| Defer | `origin/dev` `d210a72`, `bfb7e59`, `1869c82` | `src/swarm_coordination/` peer observations, readiness, fleet identity and admission | Preserve only the stable local vehicle-ID and result contract. These commits assume a later native fleet coordinator. No fleet runtime port belongs in the solo phase. |
| Omit | `px4-offload` `fec930a`, `origin/dev` `149d788`, `65e700b`, `f96dc79`, `67c207d`, `7e438b8` | Native mission sources and tests, MAVSDK transfer/install, macOS MAVSDK build, plan identity/replacement/competing upload cases | Keep the selected base before the upload path. Exclude later upload and PX4 Mission progress patches and tests. Preserve equivalent application-level route identity, cancellation and late-result tests. |
| Adapt | `origin/dev` `444d812`, `docker-pi` `e0c9d9e`, `b135bb2`, `ec1ba4f`, `d44e42c` | CMake testing gates, Pi Docker stages, `compose.pi-build.yaml`, `deploy/pi/entrypoint`, `scripts/pi` | Extract arm64/Ubuntu/Jazzy inputs, non-symlink overlays, sourced exec, copy modes and resource bounds. `444d812` and `e0c9d9e` fail whole-patch checks. Use neither their native libraries nor build/start qualification hooks. A one-service launch needs only the reduced subset described in the plan. |
| Omit or defer | `origin/dev` `cf4ff01`, `f46d737`, `e70d476`, `docker-pi` `e0c9d9e` | `scripts/install-{pi,mavsdk-pi}`, `irl-flights/first_hover.py`, Pi supervisor, serial, hotspot, firewall, onboard XRCE agent | Native installers and flight qualification need a different commissioned hardware stack. Use `docs/implementation/single-drone/deployment/pixhawk-ethernet.md` at the Pi ref as a future Ethernet lead. Keep hardware setup out of the image. |

Tracked results distinguish lineage and observed historical behavior. The cited run directories, binary evidence, ULogs and actual hardware parameters are ignored artifacts, so a Git checkout alone cannot reproduce their verdicts. The earliest available blind and seeing suites are post-offload. The earlier issues suite uses a synthetic peer and contains no physical qualification campaign. The audit covers the available project refs and tracked evidence. Deleted branches and external evidence stores are outside the observed history.

## Reproduce the ref and source checks

```bash
git status --short --branch
git for-each-ref --format='%(refname) %(objectname)' refs/heads refs/remotes refs/tags
git merge-base 77468b6 origin/issues
git merge-base origin/dev docker-pi
git rev-list --left-right --count origin/dev...docker-pi
git log --all --oneline -- scripts/torture-tests tests/blind_torture tests/seeing_torture
git diff 66c6bb8 fec930a -- Dockerfile .env compose.yaml src/vehicle_control src/swarm_interfaces
git diff 66c6bb8 4473456 -- scripts/torture-tests src/vehicle_control
git diff origin/dev...docker-pi -- Dockerfile compose.pi-build.yaml compose.pi.yaml deploy/pi scripts/pi
```
