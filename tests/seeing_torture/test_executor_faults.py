# Copyright 2026 DroneSwarming maintainers.
"""Exploit validation gaps and asynchronous child-action authority transitions."""

from __future__ import annotations

import math
import signal
import time
import unittest
from typing import TYPE_CHECKING

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point
from swarm_interfaces.action import (
    ExecuteFlightPlan,
    ExecuteWaypointMission,
    FlyMission,
    Land,
    NavigateTo,
    OrbitPoint,
    Takeoff,
)
from swarm_interfaces.msg import GeographicPosition
from swarm_interfaces.srv import PlanFlight

from burst import OfferedLoad, offered_burst

if TYPE_CHECKING:
    from rclpy.action.client import ClientGoalHandle
    from rclpy.task import Future

from harness import (
    ControlledAction,
    Harness,
    StateSource,
    navigation_goal,
    resolve,
    resolve_batch,
    wait_for,
)


def waypoint_goal() -> ExecuteWaypointMission.Goal:
    """Provide one geographic waypoint within both execution envelopes."""
    return ExecuteWaypointMission.Goal(
        frame_id='wgs84',
        takeoff_altitude_m=3.0,
        position_tolerance_m=0.5,
        waypoint_timeout_sec=1.0,
        waypoint_positions=[
            GeographicPosition(
                latitude_deg=47.0,
                longitude_deg=8.0,
                altitude_amsl_m=503.0,
            )
        ],
    )


def orbit_tail_goal() -> ExecuteWaypointMission.Goal:
    """Request a native route followed by one revolution and landing."""
    goal = waypoint_goal()
    goal.orbit_after_waypoints = True
    goal.orbit_center_geographic = goal.waypoint_positions[0]
    goal.orbit_radius_m = 2.0
    goal.orbit_tangential_speed_mps = 1.0
    goal.orbit_revolutions = 1.0
    goal.orbit_timeout_sec = 30.0
    goal.land_after_waypoints = True
    return goal


def publish_mission_phase(source: StateSource, *, holding: bool, offboard: bool) -> None:
    """Publish native Hold, Offboard hold, or an unarmed landing terminal phase."""
    with source.harness.lock:
        source.state.armed = holding or offboard
        source.state.landed = not source.state.armed
        source.state.holding = holding
        source.state.offboard = offboard
        publications = source.publications
    wait_for(lambda: source.publications > publications)


class ExecutorFaults(unittest.TestCase):
    """Run the real mission executor against faulty action and planning peers."""

    def setUp(self) -> None:
        """Create independent faulty peers and a fresh executor process per case."""
        self.harness = Harness()
        self.addCleanup(self.harness.close)

    def test_child_success_positive_control(self) -> None:
        """A consistent child terminal result must reach the public caller."""
        backend = ControlledAction(self.harness, Takeoff, 'takeoff')
        backend.hold = True
        source = self.harness.mission_execution()
        client = self.harness.client(Takeoff, 'mission_execution/takeoff')
        handle = self.harness.send(client, Takeoff.Goal(altitude_m=3.0))
        self.assertTrue(handle.accepted)
        wait_for(backend.started.is_set)
        with self.harness.lock:
            source.state.armed = True
            source.state.offboard = True
            source.state.landed = False
        backend.release.set()
        result = self.harness.result(handle)
        self.assertTrue(result.result.success, result.result.message)
        self.assertEqual(len(backend.received), 1)

    def test_child_takeoff_success_requires_airborne_offboard_state(self) -> None:
        """A successful takeoff child cannot substitute for independent vehicle state."""
        ControlledAction(self.harness, Takeoff, 'takeoff')
        self.harness.mission_execution()
        client = self.harness.client(Takeoff, 'mission_execution/takeoff')
        handle = self.harness.send(client, Takeoff.Goal(altitude_m=3.0))
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)
        self.assertIn('did not confirm a supervised Offboard handoff', result.result.message)

    def test_contradictory_child_success_is_failure(self) -> None:
        """A SUCCEEDED status with success=false must not become public success."""
        backend = ControlledAction(self.harness, Takeoff, 'takeoff')
        backend.success = False
        self.harness.mission_execution()
        client = self.harness.client(Takeoff, 'mission_execution/takeoff')
        handle = self.harness.send(client, Takeoff.Goal(altitude_m=3.0))
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)

    def test_aborted_child_with_true_success_is_failure(self) -> None:
        """An ABORTED status with success=true must not become public success."""
        backend = ControlledAction(self.harness, Takeoff, 'takeoff')
        backend.status = 'abort'
        self.harness.mission_execution()
        client = self.harness.client(Takeoff, 'mission_execution/takeoff')
        handle = self.harness.send(client, Takeoff.Goal(altitude_m=3.0))
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)

    def test_goal_flood_dispatches_only_one_child(self) -> None:
        """Concurrent public requests must preserve one command-authority reservation."""
        backend = ControlledAction(self.harness, NavigateTo, 'navigate_to')
        backend.hold = True
        self.harness.mission_execution(airborne=True)
        client = self.harness.client(NavigateTo, 'mission_execution/navigate_to')
        futures = [client.send_goal_async(navigation_goal()) for _ in range(48)]
        handles = resolve_batch(futures)
        self.assertEqual(sum(handle.accepted for handle in handles), 1)
        wait_for(backend.started.is_set)
        self.assertEqual(len(backend.received), 1)
        backend.release.set()
        accepted = next(handle for handle in handles if handle.accepted)
        self.assertTrue(self.harness.result(accepted).result.success)

    def test_supported_load_preserves_authority_and_land_budget(self) -> None:
        """Require one navigation owner and a bounded Land response during goal traffic."""
        navigation = ControlledAction(self.harness, NavigateTo, 'navigate_to')
        navigation.hold = True
        landing = ControlledAction(self.harness, Land, 'land')
        landing.hold = True
        landing.landed = True
        state = self.harness.mission_execution(airborne=True)
        client = self.harness.client(NavigateTo, 'mission_execution/navigate_to')
        land_client = self.harness.client(Land, 'mission_execution/land')
        ordinary = self.harness.send(client, navigation_goal())
        self.assertTrue(ordinary.accepted)
        wait_for(navigation.started.is_set)

        duplicate_workload = OfferedLoad(requests=16, rate_hz=200, payload_bytes=8)
        duplicates = offered_burst(
            self.harness, duplicate_workload, lambda _: client.send_goal_async(navigation_goal())
        )
        self.assertTrue(all(not handle.accepted for handle in duplicates))
        self.assertEqual(len(navigation.received), 1)

        land_admission: Future[ClientGoalHandle] | None = None
        land_started_sec = 0.0
        land_result_budget_sec = 3.0
        land_request_index = 8

        def submit(index: int) -> Future[ClientGoalHandle]:
            """Start Land while invalid ordinary goals continue arriving."""
            nonlocal land_admission, land_started_sec
            if index == land_request_index:
                land_started_sec = time.monotonic()
                self.harness.record_event('land_requested', budget_sec=land_result_budget_sec)
                land_admission = land_client.send_goal_async(Land.Goal(timeout_sec=2.0))
            return client.send_goal_async(navigation_goal(east_m=math.nan))

        invalid_workload = OfferedLoad(requests=48, rate_hz=200, payload_bytes=8)
        invalid = offered_burst(self.harness, invalid_workload, submit)
        self.assertTrue(all(not handle.accepted for handle in invalid))
        self.assertIsNotNone(land_admission)
        land_handle = resolve(land_admission, 1.0)
        self.assertTrue(land_handle.accepted)
        wait_for(landing.started.is_set, 1.0)
        self.assertEqual(navigation.cancellations, 1)
        self.assertFalse(self.harness.result(ordinary).result.success)
        publish_mission_phase(state, holding=False, offboard=False)
        landing.release.set()
        landed = self.harness.result(land_handle, 1.0)
        elapsed_sec = time.monotonic() - land_started_sec
        self.harness.record_event('land_completed', elapsed_sec=elapsed_sec)
        self.assertTrue(landed.result.success, landed.result.message)
        self.assertTrue(landed.result.landed)
        self.assertLessEqual(elapsed_sec, land_result_budget_sec)
        self.assertEqual(len(navigation.received), 1)
        self.assertEqual(len(landing.received), 1)

    def test_late_acceptance_is_canceled_before_next_dispatch(self) -> None:
        """Timed-out goal responses must retain ownership until the late child terminates."""
        backend = ControlledAction(self.harness, NavigateTo, 'navigate_to')
        backend.response_delay_sec = 1.2
        backend.hold = True
        self.harness.mission_execution(airborne=True)
        client = self.harness.client(NavigateTo, 'mission_execution/navigate_to')
        handle = self.harness.send(client, navigation_goal())
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        second = self.harness.send(client, navigation_goal())
        if second.accepted:
            self.assertFalse(self.harness.result(second).result.success)
        self.assertEqual(len(backend.received), 1)
        wait_for(lambda: backend.cancellations == 1)
        backend.response_delay_sec = 0.0
        backend.hold = False
        time.sleep(0.2)
        recovered = self.harness.send(client, navigation_goal())
        self.assertTrue(recovered.accepted)
        self.assertTrue(self.harness.result(recovered).result.success)

    def test_parent_cancellation_waits_for_child_terminal(self) -> None:
        """A public canceled result requires the active child's canceled terminal status."""
        backend = ControlledAction(self.harness, NavigateTo, 'navigate_to')
        backend.hold = True
        self.harness.mission_execution(airborne=True)
        client = self.harness.client(NavigateTo, 'mission_execution/navigate_to')
        handle = self.harness.send(client, navigation_goal())
        wait_for(backend.started.is_set)
        resolve(handle.cancel_goal_async())
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_CANCELED)
        self.assertEqual(backend.cancellations, 1)
        self.assertFalse(result.result.success)

    def test_uncooperative_child_blocks_landing_dispatch(self) -> None:
        """A child that refuses cancellation must not overlap with a landing child."""
        backend = ControlledAction(self.harness, NavigateTo, 'navigate_to')
        backend.hold = True
        backend.ignore_cancel = True
        landing = ControlledAction(self.harness, Land, 'land')
        self.harness.mission_execution(airborne=True)
        client = self.harness.client(NavigateTo, 'mission_execution/navigate_to')
        handle = self.harness.send(client, navigation_goal())
        wait_for(backend.started.is_set)
        land_client = self.harness.client(Land, 'mission_execution/land')
        land_handle = self.harness.send(land_client, Land.Goal(timeout_sec=1.0))
        self.assertTrue(land_handle.accepted)
        result = self.harness.result(handle, 17.0)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        landing_result = self.harness.result(land_handle)
        self.assertFalse(landing_result.result.success)
        self.assertIn('LAND_NOT_SENT', landing_result.result.message)
        self.assertEqual(len(landing.received), 0)
        self.assertGreaterEqual(backend.cancellations, 1)

    def test_landing_result_requires_independent_touchdown_and_disarm(self) -> None:
        """A child success while the aircraft remains airborne cannot confirm landing."""
        landing = ControlledAction(self.harness, Land, 'land')
        landing.landed = True
        self.harness.mission_execution(airborne=True)
        land_client = self.harness.client(Land, 'mission_execution/land')
        handle = self.harness.send(land_client, Land.Goal(timeout_sec=1.0))
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)
        self.assertFalse(result.result.landed)
        self.assertIn('LAND_UNCONFIRMED', result.result.message)

    def test_landing_result_accepts_fresh_touchdown_and_disarm(self) -> None:
        """A matching child result and independent telemetry confirm landing."""
        landing = ControlledAction(self.harness, Land, 'land')
        landing.hold = True
        landing.landed = True
        source = self.harness.mission_execution(airborne=True)
        land_client = self.harness.client(Land, 'mission_execution/land')
        handle = self.harness.send(land_client, Land.Goal(timeout_sec=1.0))
        wait_for(landing.started.is_set)
        with self.harness.lock:
            source.state.armed = False
            source.state.offboard = False
            source.state.landed = True
        landing.release.set()
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(result.result.success, result.result.message)
        self.assertTrue(result.result.landed)
        self.assertIn('LAND_LANDED_DISARMED', result.result.message)

    def test_duplicate_cancel_does_not_reissue_child_cancel(self) -> None:
        """Repeated public cancels send a single request to the active child goal."""
        backend = ControlledAction(self.harness, NavigateTo, 'navigate_to')
        backend.hold = True
        backend.ignore_cancel = True
        self.harness.mission_execution(airborne=True)
        client = self.harness.client(NavigateTo, 'mission_execution/navigate_to')
        handle = self.harness.send(client, navigation_goal())
        wait_for(backend.started.is_set)
        resolve(handle.cancel_goal_async())
        wait_for(lambda: backend.cancellations == 1)
        resolve(handle.cancel_goal_async())
        backend.release.set()
        result = self.harness.result(handle)
        self.assertFalse(result.result.success)
        self.assertEqual(backend.cancellations, 1)

    def test_local_supervision_loss_cancels_child(self) -> None:
        """A missing renewal response closes the session and interrupts the child."""
        backend = ControlledAction(self.harness, NavigateTo, 'navigate_to')
        backend.hold = True
        self.harness.mission_execution(airborne=True)
        supervisor = self.harness.local_supervisor
        if supervisor is None:
            self.fail('Synthetic local supervisor did not start')
        client = self.harness.client(NavigateTo, 'mission_execution/navigate_to')
        handle = self.harness.send(client, navigation_goal())
        wait_for(supervisor.claimed.is_set)
        supervisor.renewals_enabled.clear()
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)
        self.assertIn('Local supervisor no longer owns', result.result.message)
        self.assertEqual(backend.cancellations, 1)

    def test_unavailable_local_supervisor_prevents_offboard_dispatch(self) -> None:
        """Offboard dispatch requires an authenticated connection before the ROS goal."""
        backend = ControlledAction(self.harness, NavigateTo, 'navigate_to')
        missing_socket = self.harness.directory / 'missing-controller.sock'
        self.harness.mission_execution(
            airborne=True, parameters={'local_supervisor_socket': str(missing_socket)}
        )
        client = self.harness.client(NavigateTo, 'mission_execution/navigate_to')
        handle = self.harness.send(client, navigation_goal())
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('Local supervisor is unavailable', result.result.message)
        self.assertEqual(backend.received, [])

    def test_executor_sigterm_reports_active_child_uncertainty(self) -> None:
        """A live ROS context delivers a bounded public failure during an uncooperative drain."""
        backend = ControlledAction(self.harness, NavigateTo, 'navigate_to')
        backend.hold = True
        backend.ignore_cancel = True
        self.harness.mission_execution(airborne=True)
        client = self.harness.client(NavigateTo, 'mission_execution/navigate_to')
        handle = self.harness.send(client, navigation_goal())
        wait_for(backend.started.is_set)
        outcome = handle.get_result_async()
        process = self.harness.processes[0]
        self.harness.record_event('process_signal', pid=process.pid, shutdown_signal=signal.SIGTERM)
        process.send_signal(signal.SIGTERM)
        result = resolve(outcome, 2.0)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)
        self.assertIn('terminal state is unknown', result.result.message)
        self.assertEqual(backend.cancellations, 1)
        self.assertEqual(process.wait(timeout=2.0), 0)

    def test_telemetry_loss_during_child_prevents_success(self) -> None:
        """A child cannot report public success after losing telemetry and refusing cancellation."""
        backend = ControlledAction(self.harness, NavigateTo, 'navigate_to')
        backend.hold = True
        backend.ignore_cancel = True
        source = self.harness.mission_execution(airborne=True)
        client = self.harness.client(NavigateTo, 'mission_execution/navigate_to')
        handle = self.harness.send(client, navigation_goal())
        wait_for(backend.started.is_set)
        result_future = handle.get_result_async()
        source.enabled = False
        wait_for(lambda: backend.cancellations == 1)
        self.assertFalse(result_future.done(), 'Parent must wait for a child terminal result')
        source.enabled = True
        publications = source.publications
        wait_for(lambda: source.publications > publications)
        backend.release.set()
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)
        self.assertIn('telemetry became stale', result.result.message)
        self.assertEqual(backend.cancellations, 1)
        recovered = self.harness.send(client, navigation_goal())
        self.assertTrue(recovered.accepted)
        self.assertTrue(self.harness.result(recovered).result.success)

    def test_native_child_keeps_global_route_across_local_reset(self) -> None:
        """A local estimator reset leaves an active geographic route valid."""
        backend = ControlledAction(self.harness, FlyMission, 'fly_mission')
        backend.hold = True
        source = self.harness.mission_execution()
        client = self.harness.client(ExecuteWaypointMission, 'execute_waypoint_mission')
        handle = self.harness.send(client, waypoint_goal())
        wait_for(backend.started.is_set)
        with self.harness.lock:
            source.state.position_valid = False
            source.state.local_frame_revision += 1
            source.state.armed = True
            source.state.landed = False
            source.state.holding = True
            publications = source.publications
        wait_for(lambda: source.publications > publications)
        backend.release.set()
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(result.result.success, result.result.message)
        self.assertEqual(backend.cancellations, 0)

    def test_invalid_orbit_is_rejected_before_takeoff_dispatch(self) -> None:
        """Use the default radius limit for typed and compiled routes."""
        self.assert_orbit_preflight(21.0, {}, 'Orbit radius')

    def test_orbit_preflight_uses_stricter_configured_limits(self) -> None:
        """An orbit inside the default radius still obeys this executor's stricter limit."""
        self.assert_orbit_preflight(5.0, {'max_orbit_radius_m': '4.0'}, 'Orbit radius')

    def test_orbit_preflight_respects_native_capability(self) -> None:
        """The native profile rejects orbit tails at both public mission entry points."""
        self.assert_orbit_preflight(2.0, {'flight_capability_profile': 'native'}, 'Orbit stage')

    def test_composed_mission_budgets_reject_valid_stages_before_dispatch(self) -> None:
        """Bound the combined native route, orbit, and landing at both public entry points."""
        self.assert_orbit_preflight(
            2.0, {'maximum_mission_duration_sec': '250.0'}, 'maximum mission duration'
        )

    def assert_orbit_preflight(
        self, radius_m: float, parameters: dict[str, str], diagnostic: str
    ) -> None:
        """Require zero dispatch to permissive peers after a valid native prefix."""
        backend = ControlledAction(self.harness, FlyMission, 'fly_mission')
        orbit = ControlledAction(self.harness, OrbitPoint, 'orbit_point')
        land = ControlledAction(self.harness, Land, 'land')
        goal = orbit_tail_goal()
        goal.orbit_radius_m = radius_m
        goal.orbit_timeout_sec = 180.0

        def plan(
            _request: PlanFlight.Request, response: PlanFlight.Response
        ) -> PlanFlight.Response:
            """Provide a planner response with the same native prefix and orbit tail."""
            response.success = True
            response.takeoff_altitude_m = goal.takeoff_altitude_m
            response.position_tolerance_m = goal.position_tolerance_m
            response.waypoint_positions = goal.waypoint_positions
            response.orbit_after_waypoints = goal.orbit_after_waypoints
            response.orbit_center_geographic = goal.orbit_center_geographic
            response.orbit_radius_m = goal.orbit_radius_m
            response.orbit_tangential_speed_mps = goal.orbit_tangential_speed_mps
            response.orbit_revolutions = goal.orbit_revolutions
            response.orbit_timeout_sec = goal.orbit_timeout_sec
            return response

        service = self.harness.node.create_service(
            PlanFlight, 'mission_planner/plan_flight', plan, callback_group=self.harness.group
        )
        self.addCleanup(self.harness.node.destroy_service, service)
        self.harness.mission_execution(parameters=parameters)
        typed = self.harness.client(ExecuteWaypointMission, 'execute_waypoint_mission')
        handle = self.harness.send(typed, goal)
        if parameters.get('flight_capability_profile') == 'native':
            self.assertFalse(handle.accepted)
        else:
            self.assertTrue(handle.accepted)
            result = self.harness.result(handle)
            self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
            self.assertIn(diagnostic, result.result.message)
        json_client = self.harness.client(
            ExecuteFlightPlan, 'mission_execution/execute_flight_plan'
        )
        compiled = self.harness.send(json_client, ExecuteFlightPlan.Goal(plan_json='{}'))
        self.assertTrue(compiled.accepted)
        result = self.harness.result(compiled)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertIn(diagnostic, result.result.message)
        self.assertEqual(backend.received, [])
        self.assertEqual(orbit.received, [])
        self.assertEqual(land.received, [])

    def test_native_child_incomplete_route_blocks_orbit_and_landing(self) -> None:
        """A one-waypoint route requires one completed waypoint on success."""
        backend = ControlledAction(self.harness, FlyMission, 'fly_mission')
        backend.hold = True
        backend.completed_waypoints = 0
        orbit = ControlledAction(self.harness, OrbitPoint, 'orbit_point')
        land = ControlledAction(self.harness, Land, 'land')
        source = self.harness.mission_execution()
        client = self.harness.client(ExecuteWaypointMission, 'execute_waypoint_mission')
        handle = self.harness.send(client, orbit_tail_goal())
        wait_for(backend.started.is_set)
        publish_mission_phase(source, holding=True, offboard=False)
        backend.release.set()
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)
        self.assertEqual(result.result.completed_waypoints, 0)
        self.assertIn('completed 0/1', result.result.message)
        self.assertEqual(orbit.received, [])
        self.assertEqual(land.received, [])

    def test_native_child_impossible_result_preserves_verified_count(self) -> None:
        """An excessive result cannot replace the last in-range feedback count."""
        backend = ControlledAction(self.harness, FlyMission, 'fly_mission')
        backend.hold = True
        backend.completed_waypoints = 0xFFFFFFFF
        source = self.harness.mission_execution()
        client = self.harness.client(ExecuteWaypointMission, 'execute_waypoint_mission')
        goal = waypoint_goal()
        goal.waypoint_positions = goal.waypoint_positions * 2
        handle = self.harness.send(client, goal)
        wait_for(backend.started.is_set)
        publish_mission_phase(source, holding=True, offboard=False)
        backend.publish_mission_feedback(current_waypoint=2, completed_waypoints=1)
        wait_for(lambda: bool(self.harness.public_feedback))
        backend.release.set()
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)
        self.assertEqual(result.result.completed_waypoints, 1)
        self.assertIn('4294967295/2', result.result.message)

    def test_native_child_regressing_feedback_latches_failure(self) -> None:
        """Even an exact result cannot clear invalid feedback or start the orbit."""
        backend = ControlledAction(self.harness, FlyMission, 'fly_mission')
        backend.hold = True
        backend.ignore_cancel = True
        backend.completed_waypoints = 2
        orbit = ControlledAction(self.harness, OrbitPoint, 'orbit_point')
        source = self.harness.mission_execution()
        client = self.harness.client(ExecuteWaypointMission, 'execute_waypoint_mission')
        goal = orbit_tail_goal()
        goal.waypoint_positions = goal.waypoint_positions * 2
        handle = self.harness.send(client, goal)
        wait_for(backend.started.is_set)
        publish_mission_phase(source, holding=True, offboard=False)
        backend.publish_mission_feedback(current_waypoint=2, completed_waypoints=1)
        wait_for(lambda: bool(self.harness.public_feedback))
        backend.publish_mission_feedback(current_waypoint=1, completed_waypoints=0)
        wait_for(lambda: backend.cancellations == 1)
        backend.release.set()
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)
        self.assertEqual(result.result.completed_waypoints, 1)
        self.assertIn('Invalid native mission feedback', result.result.message)
        self.assertEqual(len(self.harness.public_feedback), 1)
        self.assertEqual(orbit.received, [])

    def test_native_child_conflicting_status_preserves_verified_count(self) -> None:
        """A successful payload with an aborted status cannot advance the count."""
        backend = ControlledAction(self.harness, FlyMission, 'fly_mission')
        backend.status = 'abort'
        self.harness.mission_execution()
        client = self.harness.client(ExecuteWaypointMission, 'execute_waypoint_mission')
        handle = self.harness.send(client, waypoint_goal())
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)
        self.assertEqual(result.result.completed_waypoints, 0)
        self.assertIn('ROS status conflicts', result.result.message)

    def test_native_child_exact_count_requires_native_hold_for_orbit(self) -> None:
        """An airborne Offboard report cannot authorize the native Hold handoff."""
        backend = ControlledAction(self.harness, FlyMission, 'fly_mission')
        backend.hold = True
        orbit = ControlledAction(self.harness, OrbitPoint, 'orbit_point')
        source = self.harness.mission_execution()
        client = self.harness.client(ExecuteWaypointMission, 'execute_waypoint_mission')
        handle = self.harness.send(client, orbit_tail_goal())
        wait_for(backend.started.is_set)
        publish_mission_phase(source, holding=False, offboard=True)
        backend.release.set()
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)
        self.assertEqual(result.result.completed_waypoints, 1)
        self.assertIn('did not confirm native Hold', result.result.message)
        self.assertEqual(orbit.received, [])

    def test_native_child_landing_requires_landed_and_disarmed_state(self) -> None:
        """An exact native landing result requires observed touchdown and disarming."""
        backend = ControlledAction(self.harness, FlyMission, 'fly_mission')
        backend.hold = True
        source = self.harness.mission_execution()
        client = self.harness.client(ExecuteWaypointMission, 'execute_waypoint_mission')
        goal = waypoint_goal()
        goal.land_after_waypoints = True
        handle = self.harness.send(client, goal)
        wait_for(backend.started.is_set)
        publish_mission_phase(source, holding=True, offboard=False)
        backend.release.set()
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)
        self.assertEqual(result.result.completed_waypoints, 1)
        self.assertIn('did not confirm native landing and disarm', result.result.message)

    def test_native_child_fleet_requires_and_preserves_explicit_landing(self) -> None:
        """The restricted executor forwards a fixed recovery-only route after admission."""
        backend = ControlledAction(self.harness, FlyMission, 'fly_mission')
        backend.completed_waypoints = 0
        self.harness.mission_execution(parameters={'require_explicit_landing': 'true'})
        client = self.harness.client(ExecuteWaypointMission, 'execute_waypoint_mission')
        goal = waypoint_goal()
        goal.land_after_waypoints = True
        self.assertFalse(self.harness.send(client, goal).accepted)
        self.assertEqual(backend.received, [])
        goal.waypoint_positions = []
        goal.has_explicit_landing_position = True
        goal.landing_position = GeographicPosition(
            latitude_deg=47.0, longitude_deg=8.00001, altitude_amsl_m=500.0
        )
        handle = self.harness.send(client, goal)
        self.assertTrue(handle.accepted)
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(result.result.completed_waypoints, 0)
        self.assertEqual(len(backend.received), 1)
        dispatched = backend.received[0]
        self.assertIsInstance(dispatched, FlyMission.Goal)
        self.assertTrue(dispatched.has_explicit_landing_position)
        self.assertEqual(dispatched.landing_position, goal.landing_position)
        self.assertEqual(dispatched.waypoint_positions, [])

    def test_native_child_takeoff_only_handoff_accepts_zero_waypoints(self) -> None:
        """Takeoff-only accepts zero with confirmed Hold, orbit, and landing evidence."""
        backend = ControlledAction(self.harness, FlyMission, 'fly_mission')
        backend.hold = True
        backend.completed_waypoints = 0
        orbit = ControlledAction(self.harness, OrbitPoint, 'orbit_point')
        orbit.hold = True
        orbit.completed_revolutions = 1.0
        land = ControlledAction(self.harness, Land, 'land')
        land.hold = True
        land.landed = True
        source = self.harness.mission_execution()
        client = self.harness.client(ExecuteWaypointMission, 'execute_waypoint_mission')
        goal = orbit_tail_goal()
        goal.waypoint_positions = []
        handle = self.harness.send(client, goal)
        wait_for(backend.started.is_set)
        publish_mission_phase(source, holding=True, offboard=False)
        backend.release.set()
        wait_for(orbit.started.is_set)
        publish_mission_phase(source, holding=False, offboard=True)
        orbit.release.set()
        wait_for(land.started.is_set)
        publish_mission_phase(source, holding=False, offboard=False)
        land.release.set()
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(result.result.success, result.result.message)
        self.assertEqual(result.result.completed_waypoints, 0)
        self.assertTrue(result.result.orbit_completed)

    def test_native_child_orbit_result_must_show_completion_before_landing(self) -> None:
        """An incomplete orbit cannot authorize the dependent landing stage."""
        backend = ControlledAction(self.harness, FlyMission, 'fly_mission')
        backend.hold = True
        orbit = ControlledAction(self.harness, OrbitPoint, 'orbit_point')
        orbit.hold = True
        land = ControlledAction(self.harness, Land, 'land')
        source = self.harness.mission_execution()
        client = self.harness.client(ExecuteWaypointMission, 'execute_waypoint_mission')
        handle = self.harness.send(client, orbit_tail_goal())
        wait_for(backend.started.is_set)
        publish_mission_phase(source, holding=True, offboard=False)
        backend.release.set()
        wait_for(orbit.started.is_set)
        publish_mission_phase(source, holding=False, offboard=True)
        orbit.release.set()
        result = self.harness.result(handle)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)
        self.assertFalse(result.result.orbit_completed)
        self.assertEqual(result.result.completed_waypoints, 1)
        self.assertIn('did not confirm the requested revolutions', result.result.message)
        self.assertEqual(land.received, [])

    def test_planner_out_of_bounds_response_never_dispatches(self) -> None:
        """A compromised planner cannot bypass the executor's geographic envelope."""
        backend = ControlledAction(self.harness, FlyMission, 'fly_mission')

        def malicious_plan(
            _request: PlanFlight.Request, response: PlanFlight.Response
        ) -> PlanFlight.Response:
            response.success = True
            response.takeoff_altitude_m = 3.0
            response.position_tolerance_m = 0.5
            response.waypoint_positions = [
                GeographicPosition(
                    latitude_deg=-47.0,
                    longitude_deg=-172.0,
                    altitude_amsl_m=503.0,
                )
            ]
            return response

        service = self.harness.node.create_service(
            PlanFlight,
            'mission_planner/plan_flight',
            malicious_plan,
            callback_group=self.harness.group,
        )
        self.addCleanup(self.harness.node.destroy_service, service)
        self.harness.mission_execution()
        client = self.harness.client(ExecuteFlightPlan, 'mission_execution/execute_flight_plan')
        handle = self.harness.send(client, ExecuteFlightPlan.Goal(plan_json='{}'))
        result = self.harness.result(handle)
        self.assertFalse(result.result.success)
        self.assertEqual(len(backend.received), 0)

    def test_relative_body_requires_valid_yaw_before_dispatch(self) -> None:
        """Finite body offsets must not be rotated using an invalid captured heading."""
        backend = ControlledAction(self.harness, NavigateTo, 'navigate_to')
        source = self.harness.mission_execution(airborne=True)
        source.state.yaw_valid = False
        time.sleep(0.1)
        client = self.harness.client(NavigateTo, 'mission_execution/navigate_to')
        goal = navigation_goal()
        goal.frame_id = 'relative_body'
        goal.target_position = Point(x=3.0)
        handle = self.harness.send(client, goal)
        if handle.accepted:
            self.assertFalse(self.harness.result(handle).result.success)
        self.assertEqual(len(backend.received), 0)
