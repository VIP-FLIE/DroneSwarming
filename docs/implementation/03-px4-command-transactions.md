# PX4 command transactions

## Issue and evidence

The original ACK subscriber used a best-effort, depth-one history and overwrote a single slot even when an
ACK belonged to a different command. A retained synthetic test sent the expected ACK amid unrelated ACK
traffic and the command timed out. The trace cannot distinguish subscriber history loss from application
overwrite. The original transition helper could reissue a command after a timeout without first
reconciling the target state.
[Transition helper](../../src/vehicle_control/src/vehicle_control_node.cpp) ·
[Torture finding](../testing/torture-findings/12-command-acknowledgment-correlation.md)

PX4 v1.17.0 and the pinned message package supply a namespaced `px4_msgs::srv::VehicleCommand` replier. The
bridge supplies ROS request/reply handling within the existing DDS link. Validate behavior on the real
pinned flight controller and agent, including same-command traffic. A returned acknowledgment reports the
command result. Observation of a flight state establishes the physical transition contract.
[PX4 service docs](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/docs/en/ros2/user_guide.md#vehiclecommand-service)
·
[Firmware replier](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/uxrce_dds_client/uxrce_dds_client.cpp#L342)
· [Service definition](https://github.com/PX4/px4_msgs/blob/v1.17.0/srv/VehicleCommand.srv)

## Application-side checkpoint

The DDS topic adapter retains one addressed acknowledgment in an exclusive exchange with absolute
acknowledgment and transition deadlines. It publishes commands with reliable, volatile QoS and receives
acknowledgments with best-effort, volatile QoS at depth 16. The exchange binds the publication to the
admitted operation and PX4 connection epoch. Pending work ends on cancellation, owner loss, epoch
change, takeover, failsafe, or timeout.

The controller finishes a sent command using status published after its send boundary. An acknowledgment
supplies diagnostic evidence of rejection, progress, or acceptance. The topic protocol provides no
per-request identifier. Repeated command enums and missing DDS source timestamps make an acknowledgment
ambiguous. A lost or ambiguous acknowledgment can still be reconciled through an independent status
transition. The controller attempts each transition once.

The startup parameter `px4_command_transport:=service` selects the asynchronous ROS transport at
`<px4_topic_prefix>/vehicle_command`. The adapter tracks one request with its client request identity.
The receive path validates the command enum and requester address. The adapter removes an expired or
canceled request from the pending Jazzy client state. The controller continues to require independent
post-send status in the original connection epoch. The command topic remains the default pending
deployment parity and hardware qualification.

### Native SITL verification

The merged revision `1494e87` built all eight packages and passed `FT-01` in the pinned Linux amd64
image. The test used the `native` capability profile with flight commands enabled, isolated Docker
networking, and the `vip_windy` world. PX4 checks and failsafes remained enabled. The controller confirmed
arming, Auto Mission entry, and disarm. PX4 completed all four waypoints within 0.5 m, landed, and
disarmed. All 588 logged vehicle-state rows recorded zero Offboard setpoint publications.
Evidence is under `run-logs/qualification/native-ft01-1494e87/`.

### Service transport verification

The opt-in service checkpoint passed the Linux amd64 package checks and five synthetic command-exchange
cases. The pinned isolated simulator exposed `/fmu/vehicle_command` as
`px4_msgs/srv/VehicleCommand`. FT-01 with the service selected confirmed arming, Auto Mission entry,
all four waypoints within 0.5 m, touchdown, and disarm. The flight telemetry recorded zero Offboard
publications.

```bash
./scripts/test-workspace sitl --case FT-01 --command-transport service
```

The clean `58dee8d` Linux amd64 build passed the dual-controller SITL routing checks with the service
selected in a test-only launch overlay. The ready endpoints were
`/fleet_sim_px4/alpha/fmu/vehicle_command` and `/fleet_sim_px4/bravo/fmu/vehicle_command`.
Alpha and Bravo each completed a sequential and a concurrent native route and landed disarmed.
PX4 ULogs recorded one application arm command and one mode command per controller per route,
addressed to the commissioned system ID and autopilot component. In the sequential trials, the
non-selected controller reported no addressed acknowledgments or arming.

Crossed DDS and crossed MAVLink each rejected four Land goals across the public and internal
interfaces. The crossed runs recorded zero application commands in the controller logs, zero
command-topic messages, zero addressed firmware acknowledgments, and zero armed samples.
Pi arm64, physical flight-controller transport qualification, and macOS arm64 simulation remain open.
The topic transport remains the startup default.

## Implementation

1. Probe namespaced service availability on the pinned container and Pi/bench PX4 release. Inspect the
   resolved path, target system and component, reply contents, boot and reconnect behavior, and delay under
   overlapping traffic. Use two disarmed SITL instances for routing and reply tests. Record whether
   intermediate ACK results are observable through the replier and how it behaves under concurrent requests.
2. Add an asynchronous `rclcpp::Client<px4_msgs::srv::VehicleCommand>` inside the adapter. Preserve exact
   vehicle targeting and the `px4_topic_prefix` contract. Keep request and response handling inside the
   adapter and return a typed command outcome to the controller. Use one bounded in-flight flight command
   per physical vehicle within the application. Separate ACK outcome from fresh state confirmation.
3. Give each exchange the owning local operation, connection epoch and an absolute deadline. At timeout or
   cancellation, remove any pending ROS client request using the Jazzy API and disregard late replies from a
   superseded operation. Treat commands already sent as potentially applied. Avoid blocking the executor
   that must receive the reply. Cancel a pending wait on owner loss or shutdown and let 02 and 06 handle
   known and uncertain control states.
   [Jazzy rclcpp client API](https://github.com/ros2/rclcpp/blob/jazzy/rclcpp/include/rclcpp/client.hpp)
4. Use typed outcomes for transport unavailable, rejected, intermediate where supported, accepted with
   transition unconfirmed, confirmed, and unknown. Retain PX4 result code and parameters for diagnosis.
   Reject automatic retries after denial, takeover, failsafe, or an ambiguous command that can repeat motion
   or restart a sequence. For a documented retryable command, reconcile fresh telemetry against the original
   preconditions and postcondition, and cap retry plus confirmation within the plan 04 budget. Capture
   anti-stale observation evidence across the send boundary.
5. Route mode changes, arm/disarm, landing, and orbit through the chosen adapter command path where
   supported. Check the documented command fields for each operation. Keep MAVSDK for native route storage
   and progress, with its authority reconciliation covered by 05. Remove the shared ACK slot and
   fire-and-forget path after service parity. If the pinned deployment lacks a working replier, record the
   failing hardware and setup evidence before selecting a supported command adapter. A temporary topic
   backend needs a serialized exchange, compatible bounded history, addressed ACK matching, and the same
   state confirmation and timeout contract. Do not switch backends automatically in flight.

## Acceptance tests

- Use a fake VehicleCommand service for accepted, denied, malformed, delayed, unavailable and lost outcomes,
  wrong target configuration, an already achieved postcondition, and mode change during an outstanding
  request. Verify bounded completion and one terminal result.
- Reproduce the historical ACK-burst fault against a real pinned PX4 service path and a concurrent
  independent client. Verify unresolved prior responses cannot satisfy a subsequent transition. Verify an
  obsolete request is not issued automatically after agent or adapter reconnect.
- Exercise wrong vehicle ID and crossed DDS namespace against two SITL controllers. Verify no stray command
  or mode transition on either aircraft.
- Use SITL to distinguish service acceptance, arming or actual mode entry, and touchdown where applicable.
  Run the failed acknowledgement and preflight denial canaries after the transport change.

## Repository changes

- Update `px4_adapter.cpp`, `px4_adapter.hpp`, `request_transition`, mission startup and mode handoffs.
  Update `test_px4_adapter.cpp`, fake PX4 peers, and command-oriented torture scenarios. Retain explicit
  tests for PX4 topics used for telemetry and Offboard setpoints.
- Update [vehicle control](../../src/vehicle_control/README.md), [architecture](../architecture/README.md),
  [onboard mission documentation](../architecture/PX4-ONBOARD-MISSIONS.md), and the Pi and simulator
  verification procedures to check the service in the expected namespace. Update operator diagnostics and
  CLI examples where they refer to raw ACK topics.
- Ensure `px4_msgs` service types are built in the pinned overlay on Linux, Mac and Pi. Keep PX4 and
  `px4_msgs` pinned together. If build changes are needed, update `.env`, `Dockerfile`, Compose build args,
  and native setup together with the compatibility explanation.
