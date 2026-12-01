# Concurrent requests can exceed action and service reply budgets

## Issue

Under a burst of ROS requests, clients can wait past their acceptance or service deadline. When the missing reply belongs to an action, the caller can lose track of whether the action was admitted. Under load, flight-critical cancel and Land requests still need bounded handling.

## Failure mode and location

The blind action test missed at least one reply in a burst of 32 goals within five seconds. The blind planner test missed at least one of 64 invalid requests within ten seconds, including a second seed. The November 13 action storm passed after the harness changed to drain its own reply queue during the burst. Default profiles, concurrent request count, and client drain rate were part of the observed conditions. [Blind findings](../../../tests/blind_torture/FINDINGS.md#flood-reply-deadlines) · [Passing revised storm](../../../run-logs/torture/verified-20261113-s1731/report.md#L11)

`MissionExecutionNode::create_operation_server` validates the goal in the admission callback, with variable-size trajectory iteration for `FollowTrajectory`. `MissionPlanner.plan_flight` runs parsing and planning synchronously in a service callback. Vehicle control and mission execution use multithreaded executors, with default-group callbacks where groups are not explicitly passed. A multithreaded executor does not parallelize mutually exclusive callbacks in the same group. [Action admission](../../../src/mission_execution/src/mission_execution_node.cpp#L540) · [Planner service](../../../src/mission_planner/mission_planner/node.py#L18) · [ROS 2 callback groups](https://repo.test.ros2.org/en/jazzy/How-To-Guides/Using-callback-groups.html)

## Root cause

The available records establish reply liveness under the tested burst. They leave client-side queue pressure, middleware history, and server callback backlog unresolved for the blind suite. The earlier harness correction demonstrates that a test client can lose progress while server admission remains serialized. ROS executors can also schedule ready entities round-robin under load. A successful linear benchmark cannot establish a latency bound for every request path. [ROS 2 executor scheduling](https://repo.test.ros2.org/en/jazzy/Concepts/Intermediate/About-Executors.html#scheduling-semantics)

## Proposed fix

1. Instrument request send, server receipt, validation start and finish, reservation decision, response publication or return, and client completion. Correlate with action UUID or service request ID. Start tracing before launching the nodes. Attribute missing replies using traces and observed endpoint QoS before changing queue depth. [ROS 2 tracing](https://github.com/ros2/ros2_tracing)
2. Bound outstanding requests in project clients and keep their executors continuously draining responses. Apply a client deadline and a concurrency cap. Treat a timed-out action admission as unknown until the same goal is reconciled. Prevent retry loops from submitting new motion or creating a burst of duplicate intent.
3. Make admission inexpensive and bounded. Check payload size and point count before traversal. Preserve semantic validation before any flight side effect and move expensive work onto the existing worker where the public contract permits an admitted action to reject during execution. Keep planner payload and expansion limits. If measured callback contention delays control traffic, assign PX4 timer and telemetry work to explicit groups and exercise the locking and scheduling changes with the existing single-authority gate.
4. Define supported rates and a bounded overload behavior per operation based on Pi measurements. Give cancel and Land a measured response budget under ordinary load and overload. Tune queue history with both endpoints, bounded memory, and the verified RMW implementation. Do not increase every queue as a substitute for attribution. [ROS 2 QoS](https://repo.test.ros2.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html)

## Verification

- Compare simultaneous and paced bursts with continuous and delayed client draining. Record accepted and rejected counts, missing outcomes, response latency, timer jitter, and RSS. Confirm one ordinary operation at most.
- Retry the blind planner seeds and run a valid planner and navigation canary afterward. Exercise Land and cancel during a burst with a positive control for normal admission.
- Record platform, RMW, endpoint profiles, and subscriber histories with each trace. Validate supported-load behavior on the intended companion hardware in an isolated environment.
