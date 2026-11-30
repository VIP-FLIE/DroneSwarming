# Planner can exit with a ROS context error during normal shutdown

## Issue

The planner can report a process failure when its ROS context is invalidated while its executor is constructing a wait set. A supervisor can interpret this as a fault and restart the planning service. An uploaded route can continue independently on PX4.

## Failure mode and location

Multiple November 13 runs recorded planner exit code 1 during teardown. The direct Python traceback from a successful navigation control names an invalid ROS context during `_rclpy.WaitSet` construction. Current `MissionPlanner.main` catches `KeyboardInterrupt` and `ExternalShutdownException` around `rclpy.spin`, then tests the context before calling shutdown. The retained exception is `RCLError` raised by wait-set construction. [Planner traceback](../../../run-logs/torture/verified-20261113-s1731/005-test_control_navigation-s1731/mission_planner/python-faults.log#L25) · [Current entry point](../../../src/mission_planner/mission_planner/node.py#L99)

## Root cause

The historical ROS Jazzy signal path invalidated the context asynchronously while `spin_once` still used it. The executor can notice a shutdown between constructing a wait set and its usual Python shutdown check. A conditional cleanup guard runs after the exception and cannot serialize context invalidation with a live wait set. The exact current frequency depends on the installed Jazzy patch level and signal timing. [ROS Jazzy executor implementation](https://raw.githubusercontent.com/ros2/rclpy/jazzy/rclpy/rclpy/executors.py) · [ROS Jazzy initialization and shutdown](https://raw.githubusercontent.com/ros2/rclpy/jazzy/rclpy/rclpy/__init__.py)

## Proposed fix

1. Reproduce with the deployed Jazzy package and record its version. Keep the fix in the planner entry point. Where the installed signal path still races, give `main` one explicit context and one `SingleThreadedExecutor`. Select one owner of SIGINT and SIGTERM handling.
2. Use the normal Jazzy shutdown exceptions where the pinned runtime handles signals cleanly. If the race reproduces, initialize with `SignalHandlerOptions.NO` and install application signal handlers on the main thread. Have them record a shutdown request while leaving the context valid. Run a bounded `spin_once` loop that observes the request. Keep node destruction and context invalidation in normal control flow, then restore the prior handlers.
3. Stop spinning, remove and destroy the node while its context is valid, shut down the executor, and use `try_shutdown` on the same context for final cleanup. Ensure partial initialization follows the same ordering. A second shutdown request cannot reenter cleanup.
4. Preserve nonzero exit for real initialization, planning, or executor faults. If using a narrowly scoped catch for deployed ROS behavior, require evidence of a requested shutdown and an invalid context. Do not mask live-context `RCLError` or unrelated exceptions. [ROS Jazzy signal options](https://raw.githubusercontent.com/ros2/rclpy/jazzy/rclpy/rclpy/signals.py)

## Verification

- Repeatedly start the real node in an isolated Jazzy container and send SIGINT and SIGTERM during idle waits, startup, and service use. Require timely clean exit on an expected signal and absence of the invalid wait-set traceback.
- Repeat signals during cleanup and inject initialization failure and a live-context executor exception. The latter cases must remain visible as process errors.
- Rerun the healthy flight-control canaries and distinguish planner operation results from process cleanup status in the aggregate report.
