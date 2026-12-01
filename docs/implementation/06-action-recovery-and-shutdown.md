# ROS action recovery and process lifetime

## Issue and evidence

The executor retains a child reservation after a missing terminal result. The synthetic uncooperative-child
case demonstrated that an accepted public Land can remain undispatched. Removing serialization would allow
conflicting actions. Worker exception handling has a separate source defect. The vehicle worker can release
bookkeeping without finishing an accepted ROS goal. The historical C++ `SIGABRT` reports lack a native
backtrace. The historical Python traceback identifies a Jazzy context invalidated while creating a wait set.
Reproduce shutdown behavior on the installed runtime before choosing a mitigation.
[Landing finding](../testing/torture-findings/07-landing-behind-unconfirmed-child.md) ·
[Worker lifetime](../testing/torture-findings/20-controller-teardown-and-action-lifetime.md) ·
[Planner shutdown](../testing/torture-findings/19-planner-signal-shutdown.md)

## Implementation

1. Keep one application reservation through ROS goal acceptance, dispatch, cancellation, terminal result,
   and confirmed handoff. Represent pending acceptance, active, cancel requested, draining, terminal, and
   unknown explicitly. Store the parent and child goal IDs and the local session. Handle late acceptance by
   canceling that exact child. Ignore results from superseded sessions and guard against a second terminal
   result. Reuse `rclcpp_action` goal handles and asynchronous operations.
   [ROS 2 actions](https://design.ros2.org/articles/actions.html) ·
   [Jazzy action client](https://github.com/ros2/rclcpp/blob/jazzy/rclcpp_action/include/rclcpp_action/client.hpp)
2. Document three independent observations for every action. The ROS terminal code, the physical flight
   postcondition, and current authority each have separate evidence. Keep success tied to all applicable
   checks. Distinguish canceled with confirmed handoff, pilot or failsafe now in control, committed descent,
   landed and disarmed, and unconfirmed state. Make typed result changes together with all fixtures and
   callers, or use stable diagnostic codes when preserving compatibility. Do not use transport receipt or a
   ROS cancel response as proof of physical stop.
3. Keep landing priority and duplicate handling at the executor. Expose whether landing was queued, sent,
   confirmed descending, landed and disarmed, or could not be confirmed. Bound initial notification
   separately from child draining. Keep the reservation after unknown outcomes and prevent further ordinary
   dispatch until a correlated terminal response or explicit reconciliation with the local controller and
   fresh PX4 state. Agree with 02 on the local supervision session and with 05 on stored native route
   identity. A remote peer or new process cannot renew an old operation. The commissioned independent
   recovery procedure belongs to 09.
4. Define landing admission according to the native action's actual requirements. Distinguish unavailable
   local position from unavailable vehicle status and unknown authority. Qualify any supported native land
   path under position loss in SITL. PX4 or the independent pilot path owns cases where application
   prerequisites are unavailable. Treat a committed landing according to documented cancellation and mode
   semantics. Apply consistent postconditions to every retained cancellation. A failed survey still returns
   failure after a qualified recovery landing.
5. Refactor the C++ worker boundary to keep terminal result responsibility with the typed accepted goal. Set
   up a bounded stop signal and legal terminal-result path before worker execution. Use RAII for session and
   callback ownership. Stop admission first, withdraw any unsupervised stream, signal workers, and complete
   or mark outstanding goals while ROS is available. Bound dependency waits using 03 and 04. Join workers
   and unsubscribe SDK callbacks before destroying action servers and adapter state. When a process or ROS
   context disappears first, the client reports uncertainty within its own deadline.
6. Reproduce SIGINT and SIGTERM on the pinned Python and ROS versions. Prefer normal `rclpy` lifecycle and
   shutdown exceptions. If the wait-set race reproduces, use one explicit context and executor, and
   serialize context invalidation with the end of spinning. If application signal ownership is required,
   have one main-thread signal handler record a request and perform cleanup in normal control flow. Preserve
   nonzero exit for startup faults and live-context errors. Capture native backtraces for any current
   controller abort.
   [Jazzy rclpy executor](https://github.com/ros2/rclpy/blob/jazzy/rclpy/rclpy/executors.py) ·
   [Jazzy signal options](https://github.com/ros2/rclpy/blob/jazzy/rclpy/rclpy/signals.py)

## Acceptance tests

- Exercise late goal acceptance, duplicate cancellation, denied cancel after committed landing, lost result,
  uncooperative child, duplicate Land, and near-simultaneous success and cancel. Assert one physical command
  owner, a bounded public outcome and no conflicting child dispatch.
- Kill or restart executor and vehicle control during each handoff, and verify that a new process cannot
  renew or recreate an old Offboard session. Reconcile a stored native route without an automatic arm or
  resume. Verify timely notice when a ROS Land request was never sent.
- Inject an unhandled exception before and inside the typed worker body and a failure during result
  publication. While the context is alive, require one legal terminal result or a documented
  already-terminal state. Verify a bounded unknown result when the server disappears.
- Run repeated SIGINT and SIGTERM during idle, startup, planning, command wait, transfer, and callback
  activity. Record completion and cleanup separately. Require clean expected shutdown and visible genuine
  faults.
- In SITL, check committed descent, settled hold, touchdown, disarm and unconfirmed cases against PX4 and
  independent observations. Confirm the independent recovery exercise when ROS cannot dispatch landing.

## Repository changes

- Update `mission_execution_node.cpp`, both C++ entry points and worker lifetimes,
  `mission_planner/node.py`, and action contracts that expose recovery outcomes. Extend
  `test_command_authority.cpp`, seeing executor cases, and the blind cancel and late-response cases. Add
  lifecycle integration scenarios through 08.
- Update [mission execution](../../src/mission_execution/README.md),
  [vehicle control](../../src/vehicle_control/README.md),
  [onboard mission guide](../architecture/PX4-ONBOARD-MISSIONS.md), and root stop/recovery instructions.
  Give one documented example of each successful landing and unconfirmed landing result and the
  corresponding operator action.
- Update container shutdown or init settings only if the recorded signal behavior requires it. Run teardown
  under Linux container, Mac simulator target, and native Pi launch and supervisor paths. Record whether the
  process received the signal, the ROS context state, output cessation, and PX4 state.

## First checkpoint evidence

The Linux amd64 project image was `sha256:cc5ca5037f4ad316e67d2c0c6ffac47b4959cdfdf48222d37a1e11a1bbf0003b`.
The isolated runs used ROS 2 Jazzy, `ros-jazzy-rclpy` `7.1.12-1noble.20260902.053513`, and Python 3.12.3.
The source snapshots in the run artifacts identify the checkpoint built over `2d682db`.

| Check | Evidence |
| --- | --- |
| Clean `2d682db` synthetic executor baseline | Navigation reported success after telemetry expired. See `run-logs/seeing-test-20261130T210037Z-H5Z1OW/cases/report.md`. |
| Checkpoint synthetic executor | The expired-telemetry and native local-reset cases passed. The broader run passed 10 of 14 cases. The remaining cases recorded 10 of 48 flood replies, an invalid orbit admitted past preflight, and two invalid native progress results. See `run-logs/seeing-test-20261130T210523Z-BIIYRv/cases/report.md`. |
| Checkpoint package build and tests | Eight packages built. `colcon test-result --verbose` reported 96 tests, zero failures, and zero errors. The command-authority test verified cancellation and drain before queued landing. See `run-logs/packages-test-20261130T210523Z-gO3lXe/test-result.log`. |
| Standalone planner baseline and checkpoint | The baseline SIGTERM run reproduced an invalid wait-set context and exit 1. The checkpoint exited 0 in 40 idle or queued-request signal probes and two signals during ROS initialization. Invalid startup arguments exited 1. See `run-logs/plan-06-planner-signals/`. |
| Checkpoint synthetic planner shutdown | Three idle SIGINT cases and three queued-request SIGTERM cases exited 0. See `run-logs/packages-test-20261130T210523Z-gO3lXe/planner-signals/report.md`. |

Further work includes correlated supervision and drain, independent physical and authority postconditions,
typed worker teardown, restart reconciliation, SITL recovery, and Mac and Pi shutdown evidence.

## Child lifecycle and executor shutdown evidence

- Revision `d3d3b33` passed the affected mission execution package and four seeing cases for duplicate
  cancel, late acceptance, an uncooperative child, and expired telemetry. Four exact blind cases passed
  for late acceptance, cancellation drain, duplicate landing, and an unconfirmed child. The
  `run-logs/plan-06-child-lifecycle-3d6c0b9/` artifacts contain the build and test commands, source
  hashes, and per-case reports. The blind runner accepts full case names. A separate invocation with
  full names produced `blind-child-lifecycle/report.md`.
- The executor shutdown checkpoint passed the affected mission execution package, five SIGTERM
  cases with an uncooperative active child, and the late-acceptance case. Each SIGTERM case received
  an unsuccessful public result with unknown terminal state before the executor exited with code 0.
  Invalid telemetry timeout at startup preserved exit code 1. The
  `run-logs/plan-06-worker-shutdown-d3d3b33/` artifacts identify command lines, inputs, binaries, and
  verdicts from the networkless Jazzy image.
- The explicit landing checkpoint passed the affected package, three synthetic confirmation runs,
  three contradictory child result runs, and the uncooperative-child case. The blind preemption and
  unconfirmed-child cases also passed. The contradictory child reported touchdown while telemetry
  showed the vehicle was airborne. The executor returned `LAND_UNCONFIRMED` and `landed=false`.
  The blocked landing returned `LAND_NOT_SENT`. See
  `run-logs/plan-06-landing-evidence-d93468d/` for commands, source hashes, and reports.

## Executor supervision evidence

- Revision `2493505` passed 20 repetitions of the four packet and lease decision tests. Revision
  `02b15cd` passed 20 repetitions of the four socket transport tests. Their artifact directories
  `run-logs/plan-06-supervision-codec/` and `run-logs/plan-06-supervisor-client-2493505/` contain
  the build and package checks.
- The executor wiring passed the affected packages, six seeing cases, and three blind cases in the
  networkless image. One seeing case withheld renewal responses and verified child cancellation within
  the public result deadline. A separate case verified zero ROS child dispatch with the supervisor
  endpoint missing. The remaining cases covered SIGTERM drain, duplicate cancellation, late acceptance,
  an uncooperative child, and explicit landing preemption. See `run-logs/plan-06-supervised-executor-final/`
  for the source hashes and exact commands.

## Physical handoff qualification

- The standalone handoff checkpoint passed the affected packages, four seeing cases, and three
  blind cases. A synthetic takeoff child success with landed telemetry returned aborted. A synthetic
  native cancellation without native Hold or landed/disarmed telemetry also returned aborted.
  `run-logs/plan-06-physical-handoff-6913fc6/` contains the exact source hashes and commands.
- Paired revision `94725d44059959b5215b987e69cec6cc9d500b51` passed a networkless PX4 v1.17.0
  takeoff, retained hold, and explicit landing on November 30, 2026. Both nodes reported enabled
  `offboard_simulation` and the same private socket. The probe required passing raw PX4 preflight
  checks before sending the takeoff. The vehicle remained armed and airborne in Offboard through
  three seconds of retained hold with 62 additional setpoint publications. The public landing
  reported queued, sent, and descent feedback followed by `LAND_LANDED_DISARMED`. Raw PX4
  subscriptions independently observed Auto Land, touchdown, disarm, and Auto Loiter.
  `run-logs/plan-06-sitl-qualification/94725d4-offboard/runs/20261130T224639Z/` contains the
  verdict, commands, vehicle-state bag, and simulator logs.

## Vehicle worker and process shutdown

The vehicle queues a typed accepted goal and keeps its terminal responsibility at the worker
boundary. Action bodies report their outcomes. The worker aborts an unfinished goal when execution
returns unexpectedly and clears that goal's command reservation. It withdraws local control
before reporting an unexpected worker failure.

Jazzy permits abort from executing and canceling. The action handle enters its terminal state
before result publication. If publication throws after that transition, the worker releases the
reservation and preserves the existing terminal state. A caller that receives no result resolves
the operation as uncertain at its deadline.
[Jazzy action state transitions](https://github.com/ros2/rcl/blob/jazzy/rcl_action/src/rcl_action/goal_state_machine.c#L80-L88)

The executor and controller share the same signal drain. On SIGINT or SIGTERM the controller
stops admission, withdraws Offboard authority and interrupts its worker while ROS can still
deliver the result. Active native operations report the observed interruption to their caller.
PX4 retains responsibility for any native motion that was already authorized.

At `69e3927`, the focused seven-case simulation campaign passed. SIGTERM during supervised
navigation produced an aborted action, stopped setpoints and heartbeats, emitted no further
command, and exited with status zero. The run also passed executor and planner SIGTERM, lease
expiry, settled cancellation, and prestream stop. The same exact revision passed the two
scoped packages and FT-00. Both C++ nodes exited cleanly when the simulator launcher
sent SIGINT after the aircraft landed and disarmed.

The worker fault checkpoint over `26b9472` passed eight deterministic cases and 40 repetitions
of their suite. The cases inject pre-execution and body exceptions, an unexpected return,
and exceptions after terminal transitions. They verify authority withdrawal, one reservation
release, and absence of a second terminal transition. The affected `vehicle_control` package
reported 80 tests, zero errors, zero failures, and zero skips. The networkless project image was
`sha256:cc5ca5037f4ad316e67d2c0c6ffac47b4959cdfdf48222d37a1e11a1bbf0003b`.
`run-logs/plan-06-vehicle-worker-faults-26b9472/` contains `run.sh`, source hashes, package results,
and repetition logs.
