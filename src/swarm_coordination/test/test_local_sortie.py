# Copyright 2026 DroneSwarming maintainers.
"""Test local authority, durable dispatch claims, and physical completion."""

from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase, main

from swarm_coordination.ground_intent import GroundIntent, GroundIntentDirectory
from swarm_coordination.local_sortie import LocalEvidence, LocalSortie, TakeoffAdmission
from swarm_coordination.sector_observations import TaskStatus

WAYPOINTS = 4
EPOCH = 17
CONFIRMATION_TIMEOUT_NS = 100
ADMISSION_TIMEOUT_NS = 200


class LocalSortieTest(TestCase):
    """Validate the local transition contract without ROS."""

    def test_one_native_request_and_landing_order(self) -> None:
        """Prioritize Land and wait for a previously submitted mission admission."""
        sortie = _sortie()
        self.assertFalse(_takeoff(sortie, is_compatible=False))
        self.assertTrue(_takeoff(sortie))
        self.assertFalse(_takeoff(sortie))
        self.assertEqual(
            sortie.task_status(LocalEvidence(EPOCH, 1, True, False), 1), TaskStatus.ACCEPTED
        )

        sortie.request_land()
        self.assertFalse(sortie.start_land(is_server_ready=True))
        sortie.mission_response(is_accepted=True)
        self.assertTrue(sortie.start_land(is_server_ready=True))
        self.assertFalse(sortie.start_land(is_server_ready=True))
        sortie.mission_result(is_success=True, completed_waypoints=WAYPOINTS, received_at_ns=5)
        self.assertEqual(
            sortie.task_status(LocalEvidence(EPOCH, 6, True, True), 6), TaskStatus.GROUNDED
        )

    def test_late_admission_keeps_no_reply_uncertainty_bounded(self) -> None:
        """Report unknown after the deadline and keep Land queued until the response."""
        sortie = _sortie()
        self.assertTrue(_takeoff(sortie))
        sortie.request_land()
        self.assertFalse(sortie.expire_mission_admission(ADMISSION_TIMEOUT_NS - 1))
        before = LocalEvidence(EPOCH, ADMISSION_TIMEOUT_NS - 1, True, True)
        self.assertEqual(sortie.task_status(before, before.received_at_ns), TaskStatus.ACCEPTED)
        self.assertFalse(sortie.start_land(is_server_ready=True))
        self.assertTrue(sortie.expire_mission_admission(ADMISSION_TIMEOUT_NS))
        self.assertFalse(sortie.expire_mission_admission(ADMISSION_TIMEOUT_NS + 1))
        after = LocalEvidence(EPOCH, ADMISSION_TIMEOUT_NS + 1, True, True)
        self.assertEqual(sortie.task_status(after, after.received_at_ns), TaskStatus.UNKNOWN)
        self.assertFalse(_takeoff(sortie))
        self.assertFalse(sortie.start_land(is_server_ready=True))
        sortie.mission_response(is_accepted=True)
        self.assertTrue(sortie.start_land(is_server_ready=True))
        self.assertFalse(sortie.start_land(is_server_ready=True))

    def test_restart_preserves_an_unobserved_mission_admission(self) -> None:
        """Retain the ordering barrier after restart until there is durable reply evidence."""
        with TemporaryDirectory() as directory:
            path = Path(directory)
            initial = GroundIntentDirectory(path)
            try:
                self.assertTrue(initial.claim(GroundIntent.TAKEOFF))
            finally:
                initial.close()
            reopened = GroundIntentDirectory(path)
            try:
                for expected_land in (False, True):
                    with self.subTest(expected_land=expected_land):
                        sortie = LocalSortie(
                            WAYPOINTS,
                            confirmation_timeout_ns=CONFIRMATION_TIMEOUT_NS,
                            admission_timeout_ns=ADMISSION_TIMEOUT_NS,
                            takeoff_admission=reopened.takeoff_admission(),
                            has_used_land=False,
                        )
                        sortie.request_land()
                        self.assertFalse(_takeoff(sortie))
                        self.assertEqual(sortie.start_land(is_server_ready=True), expected_land)
                        reopened.record_admission()
            finally:
                reopened.close()

    def test_completion_requires_later_physical_evidence(self) -> None:
        """Require the expected native result and a newer grounded landing observation."""
        sortie = _sortie()
        self.assertTrue(_takeoff(sortie))
        sortie.mission_response(is_accepted=True)
        sortie.mission_feedback(2)
        sortie.mission_feedback(1)
        sortie.mission_feedback(WAYPOINTS + 1)
        self.assertEqual(sortie.completed_waypoints, 2)
        sortie.mission_result(is_success=True, completed_waypoints=WAYPOINTS, received_at_ns=10)
        for evidence in (
            LocalEvidence(EPOCH, 10, True, True),
            LocalEvidence(EPOCH, 11, False, True),
            LocalEvidence(EPOCH, 12, True, False),
        ):
            with self.subTest(evidence=evidence):
                self.assertEqual(sortie.task_status(evidence, 12), TaskStatus.EXECUTING)
        self.assertEqual(
            sortie.task_status(LocalEvidence(EPOCH, 13, True, True), 13), TaskStatus.COMPLETED
        )
        self.assertEqual(
            sortie.task_status(LocalEvidence(EPOCH + 1, 14, True, True), 14), TaskStatus.UNKNOWN
        )

    def test_timeout_and_short_result_never_confirm_completion(self) -> None:
        """Keep prior work unsupported when the terminal evidence is incomplete."""
        for count, arrival in ((WAYPOINTS - 1, 11), (WAYPOINTS, 110)):
            with self.subTest(count=count, arrival=arrival):
                sortie = _sortie()
                self.assertTrue(_takeoff(sortie))
                sortie.mission_response(is_accepted=True)
                sortie.mission_result(is_success=True, completed_waypoints=count, received_at_ns=10)
                self.assertEqual(
                    sortie.task_status(LocalEvidence(EPOCH, arrival, True, True), arrival),
                    TaskStatus.GROUNDED,
                )
                self.assertFalse(_takeoff(sortie))

    def test_restart_preserves_dispatch_and_land_priority(self) -> None:
        """Read irreversible dispatch claims after reopening the private directory."""
        with TemporaryDirectory() as directory:
            path = Path(directory)
            intent = GroundIntentDirectory(path)
            try:
                (path / GroundIntent.TAKEOFF).touch()
                self.assertTrue(intent.requested(GroundIntent.TAKEOFF))
                self.assertTrue(intent.claim(GroundIntent.TAKEOFF))
                self.assertFalse(intent.claim(GroundIntent.TAKEOFF))
                with self.assertRaises(BlockingIOError):
                    GroundIntentDirectory(path)
                intent.acknowledge(GroundIntent.TAKEOFF)
                self.assertFalse(intent.requested(GroundIntent.TAKEOFF))
                self.assertTrue(intent.claim(GroundIntent.LAND))
            finally:
                intent.close()

            restarted = GroundIntentDirectory(path)
            try:
                recovered = LocalSortie(
                    WAYPOINTS,
                    confirmation_timeout_ns=CONFIRMATION_TIMEOUT_NS,
                    admission_timeout_ns=ADMISSION_TIMEOUT_NS,
                    takeoff_admission=restarted.takeoff_admission(),
                    has_used_land=restarted.dispatched(GroundIntent.LAND),
                )
                self.assertFalse(_takeoff(recovered))
                recovered.request_land()
                self.assertFalse(recovered.start_land(is_server_ready=True))
            finally:
                restarted.close()


def _sortie() -> LocalSortie:
    """Start a fresh sortie with a fixed expected route length."""
    return LocalSortie(
        WAYPOINTS,
        confirmation_timeout_ns=CONFIRMATION_TIMEOUT_NS,
        admission_timeout_ns=ADMISSION_TIMEOUT_NS,
        takeoff_admission=TakeoffAdmission.UNREQUESTED,
        has_used_land=False,
    )


def _takeoff(sortie: LocalSortie, *, is_compatible: bool = True) -> bool:
    """Submit the same locally ready takeoff admission conditions."""
    return sortie.start_takeoff(
        EPOCH, 0, is_ready=True, is_plan_compatible=is_compatible, is_server_ready=True
    )


if __name__ == '__main__':
    main()
