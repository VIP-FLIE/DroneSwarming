# Orbit recovery can try to retake control from the pilot

## Issue

A finite orbit normally establishes Offboard hold after completing the requested revolutions. A fault recovery path can also request Offboard after an operator or PX4 has selected a different mode. A subsequent navigation or hold phase must never treat that observed external mode as an authorization to reacquire control.

## Failure mode and location

The November 13 case recorded one Offboard-restoration command following a switch to Manual. That test predates the current initial mode guard. `establish_offboard_hold` now rejects Manual and other unexpected modes at entry, while it still accepts native Hold for normal handoff. Its prestream and transition retry use a shutdown-only predicate. The controller can still observe takeover after entry, or interpret externally selected Hold as permission to recover. The narrow historical Manual case and these current source paths need distinct regression tests. [Orbit takeover case](../../../run-logs/torture/verified-20261113-s1731/report.md#L30) · [Hold acquisition](../../../src/vehicle_control/src/vehicle_control_node.cpp#L1640) · [Orbit recovery catch](../../../src/vehicle_control/src/vehicle_control_node.cpp#L2001)

## Root cause

The orbit exception path groups cancellations, position faults, mode exits, and takeover under a shared recovery call. The initial guard knows the mode observed at entry. It does not prove that a later mode change was requested by the same operation. Retrying a mode transition after the prestream without rechecking ownership creates a time-of-check-to-time-of-use gap. PX4 publishes actual mode, user intention, and failsafe separately. An actual mode alone cannot distinguish every operator selection. [PX4 VehicleStatus](https://raw.githubusercontent.com/PX4/px4_msgs/release/1.17/msg/VehicleStatus.msg) · [PX4 multicopter Orbit](https://docs.px4.io/v1.17/en/flight_modes_mc/orbit.html)

## Proposed fix

1. Make the permission to leave native Orbit explicit. On successful completion or canceled orbit with continuing authority, retain the purpose-specific permission to enter hold. On observed external mode, active failsafe, disarm, or unknown ownership, invalidate that permission and return the observed state. Treat an uncommanded transition to Hold as external unless a confirmed application handoff accounts for it.
2. Thread a purpose-specific continuation predicate through `establish_offboard_hold`, the prestream, and `request_transition`. Recheck permission, fresh armed state, mode, failsafe, and expected frame before each write and retry, during ACK wait, and before confirming the hold. Allow only the state progression expected for that transition. A completed prestream or ACK cannot override an intervening mode change.
3. Revoke the owned target and both Offboard publications when continuation fails. Scope that revocation to the operation so delayed work cannot affect a later authorized goal. Require a new admitted operation before command acquisition. Preserve the distinct explicit native-Mission-to-Hold handoff used by the onboard route.
4. Keep measurement and authority failure separate in the result. Record the final native mode, whether a mode transition was sent, whether hold was confirmed, and whether the operator or PX4 owns the aircraft.

## Verification

- Switch to Manual, Return, Land, and externally selected Hold before recovery, during prestream, after ACK, and between retries. Inject failsafe and disarm at the same boundaries. Assert zero restoral commands after the observed authority loss and no stale output.
- Confirm healthy orbit completion, cancellation while still owning native Orbit, and approved onboard-to-orbit handoff. Test a fresh explicit navigation from native Hold as a separate allowed action.
- In SITL, compare the application transition log with PX4’s actual mode and user-intention trace. Record the result when takeover occurs just before and just after an application mode command.
