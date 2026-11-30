# Fleet identity and peer transport

## Issue and evidence

`single_vehicle.launch.py` accepts independent namespace, vehicle ID, DDS prefix, PX4 target system and
MAVLink endpoint arguments with single-aircraft defaults. A misconfiguration can combine telemetry from one
aircraft with a different MAVLink destination. The two-namespace planner tests use synthetic action
backends. The flight runner hard-codes public names rooted at `/`. The simulator wrapper locks one root
filesystem and log directory. These are gaps in real PX4 isolation coverage.
[Bringup arguments](../../src/drone_bringup/launch/single_vehicle.launch.py#L16) ·
[Namespaced mock tests](../../src/drone_bringup/test/test_planner_execution_flow.py#L250) ·
[Flight runner](../../src/flight_test/flight_test/runner.py#L185) · [SITL wrapper](../../scripts/px4-sitl)

## Implementation

1. Add one typed launch/config record per airframe. Include physical aircraft identity used during
   commissioning, application ID, namespace, PX4 DDS prefix, XRCE client key, MAVLink system ID and
   endpoint, local network binding, and enabled capability profile. Keep one source for values copied into
   multiple nodes. Validate duplicate or contradictory entries in fleet configuration. Compare fresh
   `VehicleStatus.system_id` from DDS and the selected MAVSDK system with the configured value before
   admitting flight. Prove both links reach the assigned physical controller during commissioning. A
   matching system number can be duplicated, so retain controlled network and physical bindings.
   [PX4 v1.17.0 multi-vehicle guide](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/docs/en/ros2/multi_vehicle.md)
   ·
   [PX4 VehicleStatus fields](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/versioned/VehicleStatus.msg)
2. Keep per-aircraft PX4 I/O local to the onboard control path where practical. Use relative application
   endpoints inside each namespace. Name ground operator takeoff and landing endpoints explicitly. Separate
   peer-topic permissions from operator and internal command permissions. Assess physical link, DDS domain
   isolation and SROS2/DDS Security on the pinned RMW and agent. Verify enforcement including the agent's
   actual DDS participant behavior. Keep private keys and field network settings outside Git.
   [ROS 2 security](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Security.rst)
   · [SROS2](https://github.com/ros2/sros2/tree/jazzy)
3. Use the default compatible Jazzy DDS middleware first. Try direct multicast discovery on the intended
   network. If multicast is unreliable, evaluate Jazzy static peers or the pinned middleware's documented
   unicast discovery configuration. Require peer exchange with the ground station absent and all nodes
   running the same roles. Test both directions of peer reachability. Measure discovery and reconnect
   behavior and link headroom before changing middleware or introducing another process or transport.
   [Jazzy discovery](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Advanced/Improved-Dynamic-Discovery.rst)
4. Publish a bounded peer status contract using source aircraft ID, active mission/session identity and
   ordered counters, measured geographic state and validity, and the observations required by 11. Use
   shallow, latest-value best-effort QoS for periodic state on lossy Wi-Fi where tests support it. Use
   compatible deadline and liveliness events as hints, and expire application state from receiver time and
   accepted sample order. Critical state transitions require application acknowledgment where 11 calls for
   it. Document reliability, durability and reconnect semantics per endpoint. Do not replay old flight
   intent on discovery.
   [Jazzy QoS policies](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst)
5. Extend `flight_test` and the launcher to target independent PX4 SITL instances and record per-aircraft
   action state and ULogs. Reuse upstream Gazebo multi-instance mechanisms with separate root filesystems,
   identities and port mappings. Retain the existing single-aircraft procedure and root defaults for that
   mode. Keep real PX4, agents and Gazebo lifecycle in the simulator tooling, outside application bringup.
   Put all flight commands behind the normal executor gate.
   [PX4 Gazebo multi-vehicle simulation](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/docs/en/sim_gazebo_gz/multi_vehicle_simulation.md)

## Implementation checkpoint

- `fleet_observe.launch.py` reads version 1 manifest identities and rejects duplicate airframe IDs,
  application IDs, namespaces, DDS prefixes, XRCE client keys, PX4 system IDs, and MAVLink listeners.
  The [two-aircraft example](../../src/drone_bringup/config/simulated_fleet.json) uses localhost
  discovery, the `native` capability profile, and a disabled flight command gate.
- The [peer observation window](../../src/swarm_coordination/README.md#receiver-contract) fixes one
  namespace, aircraft ID, and boot ID. It rejects stale sequences and expires observations using
  receiver-local monotonic time. Synthetic tests cover crossed routes and session rebind behavior.
- The observation launch starts one ROS peer publisher per aircraft and gives its subscribers the
  exact expected boot IDs. Each publisher samples its local application telemetry. The fleet
  launch requires an explicit native landing destination for stored waypoint missions.
  The networkless amd64 run under `artifacts-plan-10-transport/` passed peer ordering, ROS delivery,
  fleet graph, and Ruff checks. The same run recorded one DDS goal-response timeout in the
  existing planner execution flow.
- The [flight-test runner](../../src/flight_test/README.md#individual-flight-tests) accepts an aircraft
  namespace for telemetry, command endpoints, and separate case evidence. Unit tests cover both root and
  nested namespaces, incompatible estimator frames, and per-aircraft case locks. All 43 flight-test
  cases passed in the pinned networkless Linux container.
- On 2026-11-30, the amd64 project container built seven packages through `drone_bringup` and
  `swarm_coordination`. The two selected packages reported seven CTest entries, with zero errors,
  failures, or skips. The fleet graph test observed both flight-disabled stacks and their assigned
  topic prefixes in ROS domain 80. The container used `--network none`, private IPC, Fast DDS and
  `ROS_LOCALHOST_ONLY=1`. The image ID, source hashes, and raw logs are in the campaign artifact
  directory `artifacts-plan-10/`.
- The commissioned profile requires fresh DDS status from the expected system and component and a
  single live MAVSDK autopilot with the same system ID. It rejects flight requests at both admission
  boundaries when the identity is unavailable. A competing DDS status publisher latches a conflict.
- The networkless amd64 package run in `artifacts-plan-10-identity/` reported 132 tests with zero
  errors, failures, or skips across the five selected packages. The dual PX4 run
  `runs/20261130T231836Z` passed duplicate instance lock rejection, crossed DDS and MAVLink
  rejection, each individual route, and concurrent routes after a fresh simulator start. It
  recorded independent arming and command targets and four nonempty ULogs.
- The networkless SROS2 assessment in `artifacts-plan-10-identity/` delivered authorized
  mock operator Land and peer observations, and rejected peer publisher creation on the
  PX4 command topic. The enforcing observer received zero messages from the unconfigured
  XRCE agent. The unsecured observer received PX4 system 2 status before and after that
  attempt. A securely configured agent or a separately qualified controller-local graph is
  required for deployment.
- Physical controller binding, deployed agent permissions, independent peer rebind, asymmetric
  reachability and reconnect on the intended network, Pi workload, and Mac parity remain open.

## Acceptance tests

- Launch two actual PX4 peers with independent origins, ports, ROS namespaces, bridge keys and IDs. Command
  one aircraft at a time through its public endpoint and verify action, DDS and PX4 evidence show zero
  cross-aircraft effects. Then exercise concurrent permitted requests in SITL.
- Swap DDS prefixes, swap MAVLink endpoints, duplicate identity, change participant reachability and reboot
  a peer. Verify missing or inconsistent identity blocks flight enablement or local admission, and stale
  messages cannot establish readiness.
- Run direct exchange without an operator station or coordinator relay. Exercise tested multicast and static
  peer configurations, asymmetric packet loss, disconnect and reconnect under the measured Pi workload.
  Apply the receiver's unknown-state semantics after expiry.
- Verify an authorized operator can use the declared public endpoints and a peer facing the flight graph
  cannot issue raw commands. Verify denied operations are observable in the commissioning evidence.
- Verify both default single-aircraft simulator and namespaced two-aircraft logging on Linux. Verify Mac
  networking and native Pi interface reachability using their actual deployment paths before claiming
  parity.

## Repository changes

- Update `drone_bringup` launch and test files, `flight_test/flight_test/runner.py`, `scripts/px4-sitl`,
  `scripts/xrce-agent`, and the affected interface source files with 01 and 11. Add a documented
  two-aircraft simulated manifest and a separate Pi configuration template.
- Update [architecture](../architecture/README.md), [simulation](../simulation/HOW-IT-WORKS.md),
  [bringup](../../src/drone_bringup/README.md), and [flight-test](../../src/flight_test/README.md). Document
  allowlisted ROS endpoints, discovery settings, identity verification, and per-aircraft logs.
- Update `compose.yaml` and `compose.macos.yaml` only where the measured multi-instance wiring or test
  dependencies require it. Document ports, network modes, and external host limits in
  [Linux setup](../setup/LINUX.md), [Mac setup](../setup/MACOS.md), and
  [Pi-to-SITL setup](../setup/pi-desktop-sim.md).
