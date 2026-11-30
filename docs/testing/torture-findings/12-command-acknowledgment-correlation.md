# Unrelated PX4 acknowledgments can hide the expected command response

## Issue

When other acknowledgments arrive near a mode command’s response, the controller can time out and fail a transition PX4 accepted. The retained case left the synthetic vehicle unarmed and reporting Offboard after three attempts. The failure can prevent takeoff or interrupt another transition that uses the same adapter.

## Failure mode and location

The November 13 peer sent the expected transition ACK and unrelated ACKs. The controller reported no ACK for command 176. `Px4Adapter` subscribes with best-effort, transient-local depth-one stream QoS. Its callback accepts the local requester address and overwrites `last_acknowledgement` with the latest accepted-address message. `acknowledgement_after` then requires the last message to match the command and exceed the starting generation. The trace proves a timeout under ACK traffic. It does not show whether the expected ACK reached the subscription callback. [ACK burst case](../../../run-logs/torture/verified-20261113-s1731/report.md#L41) · [Adapter cache](../../../src/vehicle_control/src/px4_adapter.cpp#L142) · [Transition retry](../../../src/vehicle_control/src/vehicle_control_node.cpp#L702)

## Root cause

Application-side overwrite is a confirmed source defect. An unrelated ACK accepted by the callback destroys the record of an earlier matching ACK. DDS depth-one loss is a second possible cause. PX4’s `VehicleCommandAck` exposes command and requester address fields, without the application’s transaction ID or a copy of the requested mode parameters. The application cannot perfectly identify a late ACK for a new transaction with the same command and requester. [PX4 ACK definition](https://raw.githubusercontent.com/PX4/px4_msgs/release/1.17/msg/VehicleCommandAck.msg) · [PX4 DDS topic configuration](https://raw.githubusercontent.com/PX4/PX4-Autopilot/v1.17.0/src/modules/uxrce_dds_client/dds_topics.yaml)

## Proposed fix

1. Open one pending command exchange in the adapter before sending. Record the expected command, requester IDs, vehicle context, local generation, and deadline. Accept matching ACKs into that exchange only. Keep bounded receipt and result diagnostics for other messages, without allowing them to replace the match.
2. Preserve first valid terminal evidence per exchange. Represent `IN_PROGRESS` as intermediate and wait for a terminal response within the remaining budget where supported. Keep denied and failed responses visible immediately. Wake the command waiter when the matching response changes, and recheck cancellation and ownership before using it.
3. Inspect the actual endpoint QoS for the pinned PX4 build. Give the ACK subscriber its own bounded history sized for measured bursts. Preserve compatibility with the offered reliability and durability. A reliable subscriber cannot match a best-effort publisher. Record observed send, callback receipt, matching, and transition telemetry so a repeat can locate the missing message. [ROS 2 QoS compatibility](https://repo.test.ros2.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html)
4. Serialize exchanges with the same command and requester in each vehicle namespace. Treat safe retransmissions of the same intent as one exchange. Before any retry, check authority and fresh vehicle state. A matching ACK alone cannot establish completion of arming or mode changes, especially after a previous command with the same ID. Keep the existing PX4 state postcondition and an outer deadline. [MAVLink command protocol](https://mavlink.io/en/services/command.html)

## Verification

- Inject a valid ACK followed by unrelated traffic before the waiter wakes, then repeat with wrong requester, pre-send ACK, late identical command, duplicate terminal ACK, and in-progress followed by accepted or denied.
- Test the adapter match in process before testing DDS bursts through the synthetic peer. A callback trace separates history eviction from application matching.
- Confirm explicit preflight denial, complete ACK loss, foreign ACK, and pilot takeover during retries still produce bounded outcomes and no unintended arming.
