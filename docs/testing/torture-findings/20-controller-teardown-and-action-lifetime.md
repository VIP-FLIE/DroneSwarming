# Controller teardown aborts and worker exceptions can leave action results unresolved

## Issue

Two retained November 13 cases recorded a controller `SIGABRT` during teardown. Separately, the current worker catch can log an unhandled exception and release goal bookkeeping without completing the affected ROS action. The process abort and unresolved action are distinct failure modes with different evidence.

## Failure mode and location

The finite-position and lost-executor cases include `vehicle_control exited with -6` in `cleanup_errors`. The retained logs identify the signal and phase. They do not identify the C++ throw site or prove an in-flight abort. `VehicleControlNode::worker_loop` has an outer catch that calls `finish_goal` without an action handle. The destructor sets `worker_stopping_` and joins the worker, which can still drain queued jobs. After spinning returns, `main` calls `rclcpp::shutdown` before automatic node destruction. The ordering needs explicit verification with signal and worker faults. [Historical case results](../../../run-logs/torture/verified-20261113-s1731/summary.json) · [Worker loop](../../../src/vehicle_control/src/vehicle_control_node.cpp#L961) · [Destructor](../../../src/vehicle_control/src/vehicle_control_node.cpp#L463) · [Entry point](../../../src/vehicle_control/src/main.cpp)

## Root cause

The two historical `SIGABRT` root causes remain undetermined. The retained runs have no actionable native stack or diagnostic linking either signal to a specific statement. The unhandled-action gap has a source-confirmed cause. A type-erased queue drops terminal-result responsibility at the outer error boundary. A ROS action state and the application's reservation are independent. [ROS 2 action state machine](https://design.ros2.org/articles/actions.html) · [Jazzy action server handle](https://raw.githubusercontent.com/ros2/rclcpp/jazzy/rclcpp_action/include/rclcpp_action/server_goal_handle.hpp)

## Proposed fix

1. Reproduce shutdown with the same archived cases and with a current isolated diagnostic build. Save symbolized core or stack traces, exit phase, ROS context state, worker activity, and MAVSDK callback activity. Run AddressSanitizer and UBSan in separate passes. Classify each observed stack before attributing the old signals.
2. Keep terminal-result responsibility with the typed accepted goal. Wrap each queued action with a type-aware failure path that prepares an unsuccessful result and attempts the legal goal transition if the server and context are alive. Preserve action-specific recovery and the authority gate. Guard against a second terminal publication after a callback race or an exception raised while publishing an earlier result.
3. Order shutdown explicitly. Stop new admission, withdraw any application-owned stream that cannot remain supervised, signal pending work to stop, and bound dependency waits. Complete or mark queued and active goals while the context is alive where possible. Join before destroying action servers, the adapter, and callback owners. Unsubscribe MAVSDK callbacks before destroying their state. If the process or context is already gone, clients must bound server loss and report an unconfirmed outcome.
4. Audit the executor’s analogous child callbacks and long-lived pending state. Keep the one-owner reservation until the terminal handoff or confirmed recovery. Avoid clearing it solely because an exception was logged. Preserve a committed native or PX4 recovery when ownership has already passed. [Project native mission behavior](../../architecture/PX4-ONBOARD-MISSIONS.md)

## Verification

- Inject exceptions before the guarded action body, during worker execution, and during result publication. Require exactly one legal terminal result while ROS is alive and bounded unknown outcome after server loss.
- Exercise shutdown when idle, with queued work, with a callback in progress, while waiting for an ACK, and during MAVSDK upload or progress. Check bounded exit, no callbacks after destruction, and no unintended control publication.
- Revisit both historical signals with native traces. A current clean rerun documents the matrix exercised. It does not identify the historical throw site by itself.
