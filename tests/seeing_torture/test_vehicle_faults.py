# Copyright 2026 DroneSwarming maintainers.
"""Attack implementation-specific telemetry, numeric conversion, and control-state paths."""

from __future__ import annotations

import copy
import math
import signal
import time
import unittest
from itertools import pairwise

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point
from px4_msgs.msg import VehicleCommand, VehicleCommandAck, VehicleLocalPosition, VehicleStatus
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from swarm_interfaces.action import FollowTrajectory, Land, NavigateTo, OrbitPoint, Takeoff
from swarm_interfaces.msg import TrajectoryPoint

from burst import OfferedLoad, offered_burst
from harness import (
    PX4_PREFIX,
    Harness,
    navigation_goal,
    resolve,
    resolve_batch,
    trajectory_goal,
    wait_for,
)


class VehicleFaults(unittest.TestCase):
    """Exercise the real vehicle-control process using synthetic PX4 streams."""

    def setUp(self) -> None:
        """Create a fresh ROS injector and register bounded process cleanup."""
        self.harness = Harness()
        self.addCleanup(self.harness.close)

    def test_telemetry_expiry_is_independent_of_publication_header(self) -> None:
        """Expire each PX4 stream while the application state keeps publishing."""
        source = self.harness.vehicle_control(enabled=False)
        streams: tuple[tuple[str, str], ...] = (
            ('publish_position', 'position_valid'),
            ('publish_status', 'status_valid'),
            ('publish_land', 'land_state_valid'),
            ('publish_global', 'global_position_valid'),
            ('publish_battery', 'battery_available'),
        )
        wait_for(lambda: self.harness.states[-1].battery_available)
        for stream, validity in streams:
            with self.subTest(stream=stream):
                before = copy.deepcopy(self.harness.states[-1])
                setattr(source, stream, False)
                wait_for(lambda field=validity: not getattr(self.harness.states[-1], field), 3.0)
                expired = self.harness.states[-1]
                self.assertNotEqual(expired.header.stamp, before.header.stamp)
                self.assertEqual(expired.connection_epoch, before.connection_epoch)
                for _, other_validity in streams:
                    self.assertEqual(getattr(expired, other_validity), validity != other_validity)
                if stream == 'publish_battery':
                    self.assertTrue(math.isnan(expired.battery_percentage))
                if stream == 'publish_status':
                    self.assertFalse(expired.armed)
                    self.assertFalse(expired.offboard)
                setattr(source, stream, True)
                wait_for(lambda field=validity: getattr(self.harness.states[-1], field))

    def test_telemetry_rejects_duplicate_and_out_of_order_local_samples(self) -> None:
        """Keep position, sample chronology, and revisions on one ordered baseline."""
        source = self.harness.vehicle_control(enabled=False)
        with self.harness.lock:
            source.publish_position = False
        time.sleep(0.12)
        before = copy.deepcopy(self.harness.states[-1])
        with self.harness.lock:
            duplicate = copy.deepcopy(source.local)
            duplicate.timestamp = before.local_sample_timestamp_us
            duplicate.timestamp_sample = duplicate.timestamp
            duplicate.x = 50.0
            duplicate.xy_reset_counter += 1
            duplicate.heading_reset_counter += 1
        source.position_publisher.publish(duplicate)
        time.sleep(0.02)
        duplicate.timestamp += 1
        duplicate.timestamp_sample -= 1
        source.position_publisher.publish(duplicate)
        time.sleep(0.12)
        after = self.harness.states[-1]
        self.assertEqual(after.local_sample_timestamp_us, before.local_sample_timestamp_us)
        self.assertEqual(after.local_frame_revision, before.local_frame_revision)
        self.assertEqual(after.heading_revision, before.heading_revision)
        self.assertEqual(after.position, before.position)
        with self.harness.lock:
            source.local.x = 3.0
            source.local.heading_reset_counter += 1
            source.publish_position = True
        wait_for(lambda: self.harness.states[-1].position.y == 3.0)
        recovered = self.harness.states[-1]
        self.assertEqual(recovered.local_frame_revision, before.local_frame_revision)
        self.assertEqual(recovered.heading_revision, before.heading_revision + 1)
        self.assertEqual(recovered.connection_epoch, before.connection_epoch)

    def test_telemetry_clock_rollback_requires_advancing_status(self) -> None:
        """Fence dependent state after a stopped source restarts its boot clock."""
        source = self.harness.vehicle_control(enabled=False)
        before = copy.deepcopy(self.harness.states[-1])
        source.publish_status = False
        wait_for(lambda: not self.harness.states[-1].status_valid)
        with self.harness.lock:
            source.start_monotonic_ns = time.monotonic_ns()
            restart_status = copy.deepcopy(source.status)
            restart_status.timestamp = 1
        source.status_publisher.publish(restart_status)
        wait_for(lambda: not self.harness.states[-1].position_valid)
        ambiguous = self.harness.states[-1]
        self.assertFalse(ambiguous.global_position_valid)
        self.assertFalse(ambiguous.land_state_valid)
        self.assertFalse(ambiguous.battery_available)
        self.assertEqual(ambiguous.connection_epoch, before.connection_epoch)
        source.publish_status = True
        wait_for(lambda: self.harness.states[-1].position_valid)
        recovered = self.harness.states[-1]
        self.assertTrue(recovered.status_valid)
        self.assertEqual(recovered.connection_epoch, before.connection_epoch + 1)
        self.assertGreater(recovered.local_frame_revision, before.local_frame_revision)
        self.assertGreater(recovered.heading_revision, before.heading_revision)

    def test_telemetry_retained_position_cannot_establish_readiness(self) -> None:
        """Reject aged DDS position samples after the receiver resumes."""
        telemetry_timeout_sec = 0.3
        retained_north_m = 50.0
        source = self.harness.vehicle_control(enabled=False)
        received: list[VehicleLocalPosition] = []
        self.harness.node.create_subscription(
            VehicleLocalPosition,
            f'{PX4_PREFIX}/out/vehicle_local_position_v1',
            received.append,
            QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        wait_for(lambda: bool(received))
        controller = self.harness.processes[-1]
        controller.send_signal(signal.SIGSTOP)
        try:
            with self.harness.lock:
                source.local.x = retained_north_m
                source.local.xy_reset_counter += 1
            wait_for(lambda: received[-1].x == retained_north_m)
            with self.harness.lock:
                source.publish_position = False
            time.sleep(2.0 * telemetry_timeout_sec)
            resume_index = len(self.harness.states)
        finally:
            controller.send_signal(signal.SIGCONT)

        wait_for(lambda: len(self.harness.states) > resume_index + 2)
        wait_for(lambda: self.harness.states[-1].status_valid)
        self.assertFalse(self.harness.states[-1].position_valid)
        self.assertFalse(
            any(
                state.position_valid and state.position.y == retained_north_m
                for state in self.harness.states[resume_index:]
            )
        )

        fresh_north_m = 3.0
        with self.harness.lock:
            source.local.x = fresh_north_m
            source.publish_position = True
        wait_for(lambda: self.harness.states[-1].position_valid)
        self.assertEqual(self.harness.states[-1].position.y, fresh_north_m)
        self.assertFalse(self.harness.setpoints)

    def test_telemetry_fused_position_admission_uses_amsl_and_uncertainty(self) -> None:
        """Apply geographic validity and uncertainty independently of the local reference."""
        source = self.harness.vehicle_control(enabled=False)
        with self.harness.lock:
            source.global_position.alt_ellipsoid = 550.0
        state = self.harness.states[-1]
        self.assertAlmostEqual(state.geographic_position.altitude_amsl_m, 503.0)
        self.assertAlmostEqual(state.horizontal_position_uncertainty_m, 0.2)
        self.assertAlmostEqual(state.vertical_position_uncertainty_m, 0.4)
        for field, invalid, valid in (
            ('lat_lon_valid', False, True),
            ('alt_valid', False, True),
            ('dead_reckoning', True, False),
            ('eph', math.nan, 0.2),
            ('epv', -1.0, 0.4),
        ):
            with self.subTest(field=field):
                setattr(source.global_position, field, invalid)
                wait_for(lambda: not self.harness.states[-1].global_position_valid)
                self.assertTrue(self.harness.states[-1].global_reference_valid)
                self.assertTrue(self.harness.states[-1].position_valid)
                setattr(source.global_position, field, valid)
                wait_for(lambda: self.harness.states[-1].global_position_valid)

    def test_telemetry_ros_clock_reset_cannot_refresh_paused_source(self) -> None:
        """Keep PX4 readiness on steady time during a stopped and reset ROS clock."""
        source = self.harness.vehicle_control(enabled=False, use_sim_time=True)
        clock = self.harness.node.create_publisher(Clock, '/clock', 1)
        wait_for(lambda: clock.get_subscription_count() == 1)
        stamp = Clock()
        stamp.clock.sec = 10
        clock.publish(stamp)
        wait_for(lambda: self.harness.states[-1].header.stamp.sec == 10)
        with self.harness.lock:
            source.advance_timestamps = False
        wait_for(lambda: not self.harness.states[-1].status_valid)
        self.assertEqual(self.harness.states[-1].header.stamp.sec, 10)
        stamp.clock.sec = 1
        clock.publish(stamp)
        wait_for(lambda: self.harness.states[-1].header.stamp.sec == 1)
        reset = self.harness.states[-1]
        self.assertFalse(reset.position_valid)
        self.assertFalse(reset.status_valid)
        self.assertFalse(reset.global_position_valid)
        self.assertFalse(self.harness.setpoints)

    def test_navigation_positive_control(self) -> None:
        """A finite nearby target must reach the correct NED wire coordinates."""
        source = self.harness.vehicle_control()
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        handle = self.harness.send(client, navigation_goal())
        self.assertTrue(handle.accepted)
        wait_for(lambda: bool(self.harness.heartbeats))
        self.assertFalse(self.harness.setpoints)
        self.assertEqual(source.status.nav_state, VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)
        wait_for(
            lambda: any(abs(point.position[1] - 3.0) < 0.01 for point in self.harness.setpoints)
        )
        with self.harness.lock:
            source.local.y = 3.0
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(result.result.success)
        self.harness.assert_alive()

    def test_disabled_commands_emit_no_setpoints(self) -> None:
        """The default command gate must also suppress unsolicited Offboard output."""
        self.harness.vehicle_control(enabled=False, starts_in_offboard=True)
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        handle = self.harness.send(client, navigation_goal())
        self.assertFalse(handle.accepted)
        time.sleep(0.2)
        self.assertFalse(self.harness.setpoints)
        self.assertFalse(self.harness.heartbeats)
        self.assertFalse(self.harness.commands)

    def test_restart_in_offboard_has_no_authority(self) -> None:
        """An enabled restart observes external Offboard without publishing or adopting it."""
        self.harness.vehicle_control(starts_in_offboard=True)
        self.assertTrue(self.harness.states[-1].offboard)
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        self.assertFalse(self.harness.send(client, navigation_goal()).accepted)
        time.sleep(0.3)
        self.assertFalse(self.harness.setpoints)
        self.assertFalse(self.harness.heartbeats)
        self.assertFalse(self.harness.commands)

    def test_native_profile_admits_landing_and_excludes_local_navigation(self) -> None:
        """The native profile can land through PX4 with no Offboard output."""
        self.harness.vehicle_control(capability_profile='native')
        navigation = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        self.assertFalse(self.harness.send(navigation, navigation_goal()).accepted)
        self.assertFalse(self.harness.commands)
        landing = self.harness.client(Land, 'vehicle_control/land')
        handle = self.harness.send(landing, Land.Goal(timeout_sec=3.0))
        self.assertTrue(handle.accepted)
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(result.result.landed)
        self.assertFalse(self.harness.heartbeats)
        self.assertFalse(self.harness.setpoints)
        self.assertEqual(self.harness.commands[0].command, VehicleCommand.VEHICLE_CMD_NAV_LAND)

    def test_service_command_exchange_confirms_native_landing(self) -> None:
        """Confirm native landing through service replies and independent PX4 status."""
        source = self.harness.vehicle_control(
            capability_profile='native', command_transport='service'
        )
        landing = self.harness.client(Land, 'vehicle_control/land')
        handle = self.harness.send(landing, Land.Goal(timeout_sec=3.0))
        self.assertTrue(handle.accepted)
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(result.result.landed)
        self.assertEqual(source.service_request_count, 3)
        self.assertEqual(len(self.harness.commands), source.service_request_count)
        self.assertFalse(self.harness.setpoints)

    def test_service_command_exchange_reports_denial_without_retry(self) -> None:
        """Preserve a matched rejection and the previous physical state."""
        source = self.harness.vehicle_control(
            capability_profile='native', command_transport='service'
        )
        with self.harness.lock:
            source.acknowledgement_result = VehicleCommandAck.VEHICLE_CMD_RESULT_DENIED
            source.apply_command_transitions = False
        landing = self.harness.client(Land, 'vehicle_control/land')
        handle = self.harness.send(landing, Land.Goal(timeout_sec=3.0))
        self.assertTrue(handle.accepted)
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('was rejected', result.result.message)
        self.assertFalse(result.result.landed)
        self.assertEqual(source.service_request_count, 1)
        self.assertEqual(len(self.harness.commands), 1)

    def test_command_exchange_confirms_landing_without_acknowledgments(self) -> None:
        """Use post-send PX4 state to reconcile landing, disarm, and Hold."""
        source = self.harness.vehicle_control(capability_profile='native')
        with self.harness.lock:
            source.acknowledge_commands = False
            source.apply_unacknowledged_commands = True
        landing = self.harness.client(Land, 'vehicle_control/land')
        handle = self.harness.send(landing, Land.Goal(timeout_sec=3.0))
        self.assertTrue(handle.accepted)
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(result.result.landed)
        self.assertEqual(
            [message.command for message in self.harness.commands],
            [
                VehicleCommand.VEHICLE_CMD_NAV_LAND,
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            ],
        )

    def test_command_exchange_keeps_wrong_acknowledgment_unknown(self) -> None:
        """Finish once without retrying when the state holds and the ACK has another address."""
        source = self.harness.vehicle_control(capability_profile='native')
        with self.harness.lock:
            source.acknowledgement_target = 42
            source.apply_command_transitions = False
        landing = self.harness.client(Land, 'vehicle_control/land')
        handle = self.harness.send(landing, Land.Goal(timeout_sec=3.0))
        self.assertTrue(handle.accepted)
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('outcome is unknown', result.result.message)
        self.assertEqual(len(self.harness.commands), 1)
        self.assertEqual(self.harness.commands[0].command, VehicleCommand.VEHICLE_CMD_NAV_LAND)

    def test_command_exchange_distinguishes_acknowledgment_from_effect(self) -> None:
        """Keep PX4 acceptance unconfirmed when the next status retains the old mode."""
        source = self.harness.vehicle_control(capability_profile='native')
        with self.harness.lock:
            source.apply_command_transitions = False
        landing = self.harness.client(Land, 'vehicle_control/land')
        handle = self.harness.send(landing, Land.Goal(timeout_sec=3.0))
        self.assertTrue(handle.accepted)
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('reported acceptance without a confirmed transition', result.result.message)
        self.assertEqual(len(self.harness.commands), 1)

    def test_retained_hold_expires_with_fresh_offboard_telemetry(self) -> None:
        """The retained stream follows supervisor renewal and its receiver-local expiry."""
        self.harness.vehicle_control()
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        handle = self.harness.send(client, navigation_goal(east_m=0.0))
        self.assertTrue(handle.accepted)
        self.assertTrue(self.harness.result(handle).result.success)
        retained_count = len(self.harness.heartbeats)
        time.sleep(0.7)
        self.assertGreater(len(self.harness.heartbeats), retained_count)
        supervisor = self.harness.direct_supervisor
        assert supervisor is not None
        supervisor.renewal_paused.set()
        time.sleep(0.55)
        self.assertTrue(self.harness.states[-1].offboard)
        self.assertTrue(self.harness.states[-1].status_valid)
        self.assert_stream_stopped()
        supervisor.renewal_paused.clear()
        self.assert_stream_stopped()

    def test_retained_hold_releases_goal_yaw_and_revokes_reset_position(self) -> None:
        """Keep only current-frame position under a previously verified Offboard hold."""
        source = self.harness.vehicle_control()
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        goal = navigation_goal(east_m=0.0)
        goal.look_at_target = True
        goal.look_at_position = Point(y=1.0, z=3.0)
        handle = self.harness.send(client, goal)
        self.assertTrue(handle.accepted)
        self.assertTrue(self.harness.result(handle).result.success)
        self.assertTrue(any(math.isfinite(point.yaw) for point in self.harness.setpoints))

        old_state = self.harness.states[-1]
        with self.harness.lock:
            source.local.heading += 0.3
            source.local.heading_reset_counter += 1
        wait_for(lambda: self.harness.states[-1].heading_revision > old_state.heading_revision)
        first_new_setpoint = len(self.harness.setpoints)
        minimum_retained_setpoints = 3
        wait_for(lambda: len(self.harness.setpoints) >= first_new_setpoint + minimum_retained_setpoints)
        retained = self.harness.states[-1]
        self.assertEqual(retained.local_frame_revision, old_state.local_frame_revision)
        self.assertTrue(retained.offboard)
        self.assertTrue(
            all(math.isnan(point.yaw) for point in self.harness.setpoints[first_new_setpoint:])
        )

        sent_before_reset = len(self.harness.commands)
        with self.harness.lock:
            source.local.y += 2.0
            source.local.z -= 1.0
            source.local.xy_reset_counter += 1
            source.local.z_reset_counter += 1
        wait_for(lambda: self.harness.states[-1].local_frame_revision > retained.local_frame_revision)
        self.assert_stream_stopped()
        self.assertEqual(len(self.harness.commands), sent_before_reset)

    def test_unclaimed_internal_goal_produces_no_output(self) -> None:
        """An unrelated ROS client cannot authorize a pending goal through actuation topics."""
        self.harness.vehicle_control()
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        handle = self.harness.send(client, navigation_goal(), claim_local=False)
        self.assertTrue(handle.accepted)
        self.assertEqual(self.harness.result(handle).status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(self.harness.heartbeats)
        self.assertFalse(self.harness.setpoints)
        self.assertFalse(self.harness.commands)

    def test_next_local_goal_transfers_the_current_supervised_hold(self) -> None:
        """Only the already-connected supervisor transfers an intact Offboard hold."""
        source = self.harness.vehicle_control()
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        first = self.harness.send(client, navigation_goal(east_m=0.0))
        self.assertTrue(self.harness.result(first).result.success)
        second = self.harness.send(client, navigation_goal())
        self.assertTrue(second.accepted)
        wait_for(lambda: self.harness.setpoints and self.harness.setpoints[-1].position[1] == 3.0)
        with self.harness.lock:
            source.local.y = 3.0
        self.assertTrue(self.harness.result(second).result.success)
        self.assertEqual(len(self.harness.commands), 1)

    def test_cancel_during_prestream_closes_the_stream_without_arming(self) -> None:
        """Cancel a claimed takeoff before its Offboard transition command."""
        source = self.harness.vehicle_control()
        with self.harness.lock:
            source.status.arming_state = VehicleStatus.ARMING_STATE_DISARMED
            source.land.landed = True
            source.local.z = 0.0
        wait_for(lambda: self.harness.states[-1].landed and not self.harness.states[-1].armed)
        client = self.harness.client(Takeoff, 'vehicle_control/takeoff')
        handle = self.harness.send(client, Takeoff.Goal(altitude_m=3.0))
        self.assertTrue(handle.accepted)
        wait_for(lambda: bool(self.harness.heartbeats))
        resolve(handle.cancel_goal_async())
        self.assertEqual(self.harness.result(handle).status, GoalStatus.STATUS_CANCELED)
        self.assert_stream_stopped()
        self.assertFalse(self.harness.setpoints)
        self.assertFalse(self.harness.commands)

    def test_termination_returns_active_vehicle_goal_and_withdraws_output(self) -> None:
        """Drain a live synthetic navigation request before taking down its ROS context."""
        self.harness.vehicle_control()
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        handle = self.harness.send(client, navigation_goal())
        self.assertTrue(handle.accepted)
        wait_for(lambda: any(point.position[1] == 3.0 for point in self.harness.setpoints))
        response = handle.get_result_async()
        process = self.harness.processes[-1]
        sent_before_stop = len(self.harness.commands)
        process.send_signal(signal.SIGTERM)
        wait_for(response.done, 2.0)
        terminal = resolve(response)
        self.assertEqual(terminal.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(terminal.result.success)
        self.assertEqual(process.wait(timeout=2.0), 0)
        self.assert_stream_stopped()
        self.assertEqual(len(self.harness.commands), sent_before_stop)

    def assert_stream_stopped(self) -> None:
        """Check subscriber counts after allowing already-delivered samples to drain."""
        time.sleep(0.12)
        heartbeat_count = len(self.harness.heartbeats)
        setpoint_count = len(self.harness.setpoints)
        command_count = len(self.harness.commands)
        time.sleep(0.3)
        self.assertEqual(len(self.harness.heartbeats), heartbeat_count)
        self.assertEqual(len(self.harness.setpoints), setpoint_count)
        self.assertEqual(len(self.harness.commands), command_count)

    def test_finite_double_target_cannot_become_infinite_px4_float(self) -> None:
        """Finite Point doubles must be rejected before float32 setpoint overflow."""
        self.harness.vehicle_control()
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        handle = self.harness.send(client, navigation_goal(east_m=1e300))
        if handle.accepted:
            self.harness.result(handle)
        self.assertTrue(
            all(
                math.isfinite(value) for point in self.harness.setpoints for value in point.position
            ),
            'Finite 1e300 goal produced a non-finite position command',
        )
        self.assertFalse(handle.accepted, 'Unrepresentable float32 navigation target was accepted')

    def test_local_horizontal_target_obeys_geographic_envelope(self) -> None:
        """Selecting local_enu must not bypass the 1000-meter navigation envelope."""
        self.harness.vehicle_control()
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        handle = self.harness.send(client, navigation_goal(east_m=1001.0))
        self.assertFalse(
            handle.accepted, 'local_navigation_goal returned local input without bounds'
        )

    def test_local_vertical_target_obeys_geographic_envelope(self) -> None:
        """Selecting local_enu must not bypass the 120-meter height-change envelope."""
        self.harness.vehicle_control()
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        handle = self.harness.send(client, navigation_goal(up_m=124.0))
        self.assertFalse(handle.accepted, '121-meter local height change was accepted')

    def test_navigation_aborts_on_mode_exit(self) -> None:
        """External mode selection must end navigation without reporting arrival success."""
        source = self.harness.vehicle_control()
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        handle = self.harness.send(client, navigation_goal())
        self.assertTrue(handle.accepted)
        wait_for(lambda: any(point.position[1] == 3.0 for point in self.harness.setpoints))
        with self.harness.lock:
            source.status.nav_state = VehicleStatus.NAVIGATION_STATE_MANUAL
        time.sleep(0.2)
        with self.harness.lock:
            source.local.y = 3.0
        result = self.harness.result(handle)
        self.assertFalse(result.result.success, 'Navigation succeeded after PX4 left Offboard')
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assert_stream_stopped()
        self.assertEqual(len(self.harness.commands), 1)

    def test_navigation_aborts_on_inflight_failsafe(self) -> None:
        """Failsafe activation after acceptance must prevent navigation success."""
        source = self.harness.vehicle_control()
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        handle = self.harness.send(client, navigation_goal())
        self.assertTrue(handle.accepted)
        wait_for(lambda: any(point.position[1] == 3.0 for point in self.harness.setpoints))
        with self.harness.lock:
            source.status.failsafe = True
        time.sleep(0.15)
        with self.harness.lock:
            source.local.y = 3.0
        result = self.harness.result(handle)
        self.assertFalse(result.result.success, 'Active navigation ignored the PX4 failsafe flag')

    def test_frame_reset_aborts_trajectory(self) -> None:
        """A local estimator reset must invalidate an active estimator-local trajectory."""
        source = self.harness.vehicle_control()
        client = self.harness.client(FollowTrajectory, 'vehicle_control/follow_trajectory')
        handle = self.harness.send(client, trajectory_goal())
        self.assertTrue(handle.accepted)
        time.sleep(0.15)
        old_revision: int = self.harness.states[-1].local_frame_revision
        with self.harness.lock:
            source.local.xy_reset_counter += 1
            source.local.y = 10.0
        wait_for(lambda: self.harness.states[-1].local_frame_revision > old_revision)
        future = handle.get_result_async()
        wait_for(future.done, 0.7)
        result = resolve(future)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)

    def test_shared_trajectory_endpoint_does_not_make_a_missed_visit_succeed(self) -> None:
        """Hold synthetic telemetry at the common start and finish of an out-and-back route."""
        self.harness.vehicle_control()
        client = self.harness.client(FollowTrajectory, 'vehicle_control/follow_trajectory')
        goal = trajectory_goal()
        goal.points.insert(
            1, TrajectoryPoint(position=Point(x=1.0, z=3.0), time_from_start_sec=1.0)
        )
        goal.timeout_sec = 7.0
        handle = self.harness.send(client, goal)
        self.assertTrue(handle.accepted)
        result = self.harness.result(handle, timeout_sec=8.0)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)
        self.assertIn('Missed trajectory checkpoint 2', result.result.message)
        self.assertIn('Offboard recovery hold confirmed', result.result.message)

    def test_frame_reset_aborts_navigation_and_revokes_stream(self) -> None:
        """A reset revokes the old target and forbids recapturing Offboard authority."""
        source = self.harness.vehicle_control()
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        handle = self.harness.send(client, navigation_goal())
        self.assertTrue(handle.accepted)
        wait_for(lambda: any(point.position[1] == 3.0 for point in self.harness.setpoints))
        with self.harness.lock:
            source.local.xy_reset_counter += 1
            source.local.y = 10.0
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assert_stream_stopped()
        self.assertEqual(self.harness.setpoints[-1].position[1], 3.0)

    def test_position_dropout_aborts_and_releases_authority(self) -> None:
        """Position loss removes authority until a new goal begins from native Hold."""
        source = self.harness.vehicle_control()
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        handle = self.harness.send(client, navigation_goal())
        self.assertTrue(handle.accepted)
        wait_for(lambda: self.harness.setpoints and self.harness.setpoints[-1].position[1] == 3.0)
        with self.harness.lock:
            source.publish_position = False
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        wait_for(lambda: not self.harness.states[-1].position_valid)
        source.publish_position = True
        wait_for(lambda: self.harness.states[-1].position_valid)
        self.assert_stream_stopped()
        self.assertFalse(self.harness.send(client, navigation_goal(east_m=0.0)).accepted)
        source.status.nav_state = VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
        wait_for(lambda: self.harness.states[-1].holding)
        recovered = self.harness.send(client, navigation_goal(east_m=0.0))
        self.assertTrue(recovered.accepted)
        self.assertTrue(self.harness.result(recovered).result.success)

    def test_status_dropout_aborts_navigation(self) -> None:
        """Fresh position alone must not conceal a missing PX4 status stream."""
        source = self.harness.vehicle_control()
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        handle = self.harness.send(client, navigation_goal())
        self.assertTrue(handle.accepted)
        source.publish_status = False
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)

    def test_initial_failsafe_rejects_navigation(self) -> None:
        """The admission check must reject navigation while PX4 already reports failsafe."""
        source = self.harness.vehicle_control()
        source.status.failsafe = True
        time.sleep(0.1)
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        self.assertFalse(self.harness.send(client, navigation_goal()).accepted)

    def test_nonfinite_goal_flood_preserves_valid_recovery(self) -> None:
        """Invalid IEEE-754 requests must neither reserve authority nor kill the node."""
        self.harness.vehicle_control()
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        futures = [
            client.send_goal_async(navigation_goal(east_m=value))
            for value in [math.nan, math.inf, -math.inf] * 16
        ]
        self.assertTrue(all(not handle.accepted for handle in resolve_batch(futures)))
        self.harness.assert_alive()
        handle = self.harness.send(client, navigation_goal(east_m=0.0))
        self.assertTrue(handle.accepted)
        self.assertTrue(self.harness.result(handle).result.success)

    def test_supported_load_vehicle_rejects_invalid_goals_and_recovers(self) -> None:
        """Return all invalid admissions while keeping a subsequent valid goal responsive."""
        self.harness.vehicle_control()
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        invalid_coordinates = (math.nan, math.inf, -math.inf)
        workload = OfferedLoad(requests=48, rate_hz=200, payload_bytes=8)
        handles = offered_burst(
            self.harness,
            workload,
            lambda index: client.send_goal_async(
                navigation_goal(east_m=invalid_coordinates[(index - 1) % len(invalid_coordinates)])
            ),
        )
        self.assertTrue(all(not handle.accepted for handle in handles))
        self.harness.assert_alive()
        handle = self.harness.send(client, navigation_goal(east_m=0.0))
        self.assertTrue(handle.accepted)
        self.assertTrue(self.harness.result(handle).result.success)

    def test_takeoff_missing_acknowledgements_are_bounded(self) -> None:
        """A lost ACK and unchanged status leave one attempted mode transition unknown."""
        source = self.harness.vehicle_control()
        with self.harness.lock:
            source.status.arming_state = VehicleStatus.ARMING_STATE_DISARMED
            source.status.nav_state = VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
            source.land.landed = True
            source.local.z = 0.0
            source.acknowledge_commands = False
        wait_for(lambda: not self.harness.states[-1].armed and self.harness.states[-1].landed)
        client = self.harness.client(Takeoff, 'vehicle_control/takeoff')
        handle = self.harness.send(client, Takeoff.Goal(altitude_m=3.0))
        self.assertTrue(handle.accepted)
        result = self.harness.result(handle, 4.0)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('outcome is unknown', result.result.message)
        self.assertEqual(
            len(
                [
                    command
                    for command in self.harness.commands
                    if command.command == VehicleCommand.VEHICLE_CMD_DO_SET_MODE
                ]
            ),
            1,
        )
        self.assertFalse(
            any(
                command.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
                for command in self.harness.commands
            )
        )

    def test_takeoff_rejects_foreign_acknowledgements(self) -> None:
        """Foreign acknowledgments leave the mode change unresolved without fresh state."""
        source = self.harness.vehicle_control()
        with self.harness.lock:
            source.status.arming_state = VehicleStatus.ARMING_STATE_DISARMED
            source.status.nav_state = VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
            source.land.landed = True
            source.local.z = 0.0
            source.acknowledgement_target = 254
            source.apply_command_transitions = False
        wait_for(lambda: not self.harness.states[-1].armed and self.harness.states[-1].landed)
        client = self.harness.client(Takeoff, 'vehicle_control/takeoff')
        handle = self.harness.send(client, Takeoff.Goal(altitude_m=3.0))
        self.assertTrue(handle.accepted)
        result = self.harness.result(handle, 4.0)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('outcome is unknown', result.result.message)
        self.assertEqual(len(self.harness.commands), 1)
        self.assertFalse(
            any(
                command.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
                for command in self.harness.commands
            )
        )

    def test_nonfinite_telemetry_with_valid_flags_aborts_navigation(self) -> None:
        """PX4 validity flags cannot authorize a NaN position during navigation."""
        source = self.harness.vehicle_control()
        client = self.harness.client(NavigateTo, 'vehicle_control/navigate_to')
        handle = self.harness.send(client, navigation_goal())
        self.assertTrue(handle.accepted)
        wait_for(lambda: self.harness.setpoints and self.harness.setpoints[-1].position[1] == 3.0)
        with self.harness.lock:
            source.publish_global = False
            source.local.x = math.nan
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertTrue(
            all(
                math.isfinite(value) for point in self.harness.setpoints for value in point.position
            )
        )

    def test_heading_validity_loss_aborts_yaw_trajectory(self) -> None:
        """Heading loss must abort an action that owns yaw control."""
        source = self.harness.vehicle_control()
        client = self.harness.client(FollowTrajectory, 'vehicle_control/follow_trajectory')
        goal = trajectory_goal()
        goal.control_yaw = True
        for point in goal.points:
            point.yaw_rad = math.pi / 2.0
        handle = self.harness.send(client, goal)
        self.assertTrue(handle.accepted)
        time.sleep(0.1)
        source.local.heading_good_for_control = False
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)

    def test_orbit_ack_blackhole_does_not_repeat_command(self) -> None:
        """A missing Orbit ACK must not cause repeated native orbit commands."""
        source = self.harness.vehicle_control()
        source.acknowledge_orbit = False
        client = self.harness.client(OrbitPoint, 'vehicle_control/orbit_point')
        goal = OrbitPoint.Goal(
            frame_id='local_enu',
            center_position=Point(z=3.0),
            radius_m=2.0,
            tangential_speed_mps=1.0,
            revolutions=1.0,
            timeout_sec=3.0,
        )
        handle = self.harness.send(client, goal)
        self.assertTrue(handle.accepted)
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(
            sum(
                command.command == VehicleCommand.VEHICLE_CMD_DO_ORBIT
                for command in self.harness.commands
            ),
            1,
        )

    def test_orbit_frame_reset_aborts_without_reacquiring_hold(self) -> None:
        """Native Orbit must invalidate a changed estimator reference before progress succeeds."""
        source = self.harness.vehicle_control()
        client = self.harness.client(OrbitPoint, 'vehicle_control/orbit_point')
        goal = OrbitPoint.Goal(
            frame_id='local_enu',
            center_position=Point(z=3.0),
            radius_m=2.0,
            tangential_speed_mps=1.0,
            revolutions=1.0,
            timeout_sec=3.0,
        )
        handle = self.harness.send(client, goal)
        self.assertTrue(handle.accepted)
        wait_for(lambda: source.status.nav_state == VehicleStatus.NAVIGATION_STATE_ORBIT)
        time.sleep(0.7)
        source.local.xy_reset_counter += 1
        result = self.harness.result(handle, 4.0)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)
        self.assertEqual(source.status.nav_state, VehicleStatus.NAVIGATION_STATE_ORBIT)

    def test_orbit_subthreshold_teleports_cannot_forge_revolution(self) -> None:
        """Reject 45-degree jumps before crediting angular travel or issuing a mode change."""
        source = self.harness.vehicle_control()
        radius_m = 2.0
        with self.harness.lock:
            source.local.y = radius_m
        wait_for(lambda: self.harness.states[-1].position.x == radius_m)
        client = self.harness.client(OrbitPoint, 'vehicle_control/orbit_point')
        goal = OrbitPoint.Goal(
            frame_id='local_enu',
            center_position=Point(z=3.0),
            radius_m=radius_m,
            tangential_speed_mps=1.0,
            revolutions=1.0,
            timeout_sec=4.0,
        )
        handle = self.harness.send(client, goal)
        self.assertTrue(handle.accepted)
        wait_for(lambda: source.status.nav_state == VehicleStatus.NAVIGATION_STATE_ORBIT)
        time.sleep(0.7)
        command_count: int = len(self.harness.commands)
        for index in range(10):
            angle_rad: float = index * math.pi / 4.0
            with self.harness.lock:
                source.local.y = radius_m * math.cos(angle_rad)
                source.local.x = radius_m * math.sin(angle_rad)
            time.sleep(0.1)
        outcome = self.harness.result(handle, 8.0)
        self.assertEqual(outcome.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(outcome.result.success)
        self.assertEqual(outcome.result.completed_revolutions, 0.0)
        self.assertIn('position samples were discontinuous', outcome.result.message)
        self.assertEqual(len(self.harness.commands), command_count)
        self.assertEqual(source.status.nav_state, VehicleStatus.NAVIGATION_STATE_ORBIT)

    def test_orbit_ordered_telemetry_completes_revolution_and_hold(self) -> None:
        """Measure a full synthetic revolution from observed samples and confirm Offboard hold."""
        source = self.harness.vehicle_control()
        radius_m = 1.0
        angular_speed_radps = 1.2
        revolutions = 1.0
        maximum_angle_rad: float = (revolutions + 0.04) * math.tau
        with self.harness.lock:
            source.local.y = radius_m
        wait_for(lambda: self.harness.states[-1].position.x == radius_m)
        client = self.harness.client(OrbitPoint, 'vehicle_control/orbit_point')
        goal = OrbitPoint.Goal(
            frame_id='local_enu',
            center_position=Point(z=3.0),
            radius_m=radius_m,
            tangential_speed_mps=radius_m * angular_speed_radps,
            revolutions=revolutions,
            timeout_sec=15.0,
        )
        handle = self.harness.send(client, goal)
        self.assertTrue(handle.accepted)
        wait_for(lambda: source.status.nav_state == VehicleStatus.NAVIGATION_STATE_ORBIT)
        time.sleep(0.7)
        state_start: int = len(self.harness.states) - 1
        motion_start_sec: float = time.monotonic()
        angle_rad = 0.0
        while angle_rad < maximum_angle_rad:
            angle_rad = min(
                maximum_angle_rad, (time.monotonic() - motion_start_sec) * angular_speed_radps
            )
            with self.harness.lock:
                source.local.y = radius_m * math.cos(angle_rad)
                source.local.x = radius_m * math.sin(angle_rad)
                source.local.vy = -radius_m * angular_speed_radps * math.sin(angle_rad)
                source.local.vx = radius_m * angular_speed_radps * math.cos(angle_rad)
            time.sleep(0.02)
        with self.harness.lock:
            source.local.vx = 0.0
            source.local.vy = 0.0
        outcome = self.harness.result(handle, 8.0)
        self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(outcome.result.success)
        self.assertGreaterEqual(outcome.result.completed_revolutions, revolutions)
        self.assertTrue(self.harness.states[-1].offboard)
        self.assertTrue(self.harness.states[-1].velocity_valid)
        self.assertAlmostEqual(self.harness.states[-1].velocity.x, 0.0)
        self.assertAlmostEqual(self.harness.states[-1].velocity.y, 0.0)
        self.assertTrue(self.harness.setpoints)
        hold = self.harness.setpoints[-1]
        position = self.harness.states[-1].position
        self.assertLess(math.dist((position.y, position.x, -position.z), hold.position), 0.5)
        angles_rad: list[float] = [
            math.atan2(state.position.y, state.position.x)
            for state in self.harness.states[state_start:]
            if state.position_valid
        ]
        observed_angle_rad: float = sum(
            math.remainder(next_angle_rad - previous_angle_rad, math.tau)
            for previous_angle_rad, next_angle_rad in pairwise(angles_rad)
        )
        self.harness.record_event(
            'orbit_trace',
            measured_revolutions=observed_angle_rad / math.tau,
            action_revolutions=outcome.result.completed_revolutions,
        )
        self.assertGreaterEqual(observed_angle_rad / math.tau, revolutions)
