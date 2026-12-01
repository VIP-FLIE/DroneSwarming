# Copyright 2026 DroneSwarming maintainers.
"""Exercise fixed reservations with deterministic, socket-free peer reports."""

from __future__ import annotations

import hashlib
import json
import tempfile
import unittest
from pathlib import Path
from typing import TYPE_CHECKING

from swarm_coordination.peer_observations import PeerSequence
from swarm_coordination.sector_observations import SectorReport, SyntheticSectorReceiver, TaskStatus
from swarm_coordination.sector_plan import SectorPlanError, load_sector_plan

if TYPE_CHECKING:
    from swarm_coordination.sector_plan import SectorPlan

TEST_DIRECTORY = Path(__file__).resolve().parent
SIMULATED_PLAN = (
    TEST_DIRECTORY.parents[1] / 'mission_planner/examples/synthetic/two-sector-reservations.json'
)
NATIVE_PLAN = SIMULATED_PLAN.with_name('two-sector-native.json')
CONFLICTING_PLAN = TEST_DIRECTORY / 'fixtures/conflicting-reservations.json'
APPROVED_SHA256 = '9db0e1e355a9a6a09076310af16dd98178e01f28fd3464a729aa6f5f89850bcf'
ALPHA_ID = 'uav_alpha'
BRAVO_ID = 'uav_bravo'
ALPHA_NAMESPACE = '/fleet_sim/alpha'
BRAVO_NAMESPACE = '/fleet_sim/bravo'
NAMESPACES = {ALPHA_ID: ALPHA_NAMESPACE, BRAVO_ID: BRAVO_NAMESPACE}
BRAVO_TOPIC = f'{BRAVO_NAMESPACE}/peer_status'
TIMEOUT_NS = 100


class SectorPlanTest(unittest.TestCase):
    """Validate identities and all phase reservations before simulated admission."""

    def test_resolves_each_local_assignment_from_the_same_plan(self) -> None:
        """Resolve different local tasks with the same fleet reservations."""
        alpha = _receiver(ALPHA_ID)
        bravo = _receiver(BRAVO_ID)
        self.assertEqual(alpha.reservations, bravo.reservations)
        self.assertEqual(alpha.local_assignment().task_id, 'survey_alpha')
        self.assertEqual(bravo.local_assignment().task_id, 'survey_bravo')
        self.assertEqual(
            [volume.phase for volume in alpha.local_assignment().volumes],
            ['departure', 'survey', 'hold', 'return', 'landing'],
        )

    def test_rejects_unapproved_and_conflicting_plans(self) -> None:
        """Reject an unexpected file and a validly identified overlapping file."""
        with self.assertRaisesRegex(SectorPlanError, 'approved SHA-256 digest'):
            load_sector_plan(CONFLICTING_PLAN, approved_sha256=APPROVED_SHA256)
        conflict_digest = hashlib.sha256(CONFLICTING_PLAN.read_bytes()).hexdigest()
        with self.assertRaisesRegex(SectorPlanError, 'uav_alpha/survey and uav_bravo/return'):
            load_sector_plan(CONFLICTING_PLAN, approved_sha256=conflict_digest)

    def test_rejects_cross_phase_contact_including_departure_and_recovery(self) -> None:
        """Reject closed boundaries that touch even at a single corner."""
        for phase in ('departure', 'survey', 'hold', 'return', 'landing'):
            with self.subTest(phase=phase):
                plan = json.loads(SIMULATED_PLAN.read_text(encoding='utf-8'))
                plan['assignments'][1]['volumes'][phase] = {
                    'minimum_enu_m': [-10, 25, 17],
                    'maximum_enu_m': [10, 30, 20],
                }
                with self.assertRaisesRegex(
                    SectorPlanError, f'uav_alpha/survey and uav_bravo/{phase}'
                ):
                    self._load_variant(json.dumps(plan))

    def test_rejects_incomplete_or_invalid_reservations(self) -> None:
        """Require all five volumes with finite corners and positive extents."""
        plan = json.loads(SIMULATED_PLAN.read_text(encoding='utf-8'))
        landing = plan['assignments'][0]['volumes'].pop('landing')
        with self.assertRaisesRegex(SectorPlanError, 'expected exactly these fields'):
            self._load_variant(json.dumps(plan))
        plan['assignments'][0]['volumes']['landing'] = landing

        for coordinate in (True, float('inf'), float('nan'), '1', 10**400):
            with self.subTest(coordinate=coordinate):
                landing['minimum_enu_m'][0] = coordinate
                with self.assertRaisesRegex(SectorPlanError, 'must be a finite number'):
                    self._load_variant(json.dumps(plan))
        landing['minimum_enu_m'] = landing['maximum_enu_m']
        with self.assertRaisesRegex(SectorPlanError, 'positive extent'):
            self._load_variant(json.dumps(plan))

    def test_rejects_duplicate_owner_or_task(self) -> None:
        """Require unique aircraft and tasks across the plan."""
        for field in ('aircraft_id', 'task_id'):
            with self.subTest(field=field):
                plan = json.loads(SIMULATED_PLAN.read_text(encoding='utf-8'))
                plan['assignments'][1][field] = plan['assignments'][0][field]
                with self.assertRaisesRegex(SectorPlanError, 'duplicate assignment'):
                    self._load_variant(json.dumps(plan))

    def test_rejects_mismatched_identity_set_or_unknown_local_identity(self) -> None:
        """Require exact agreement with the configured aircraft set."""
        with self.assertRaisesRegex(SectorPlanError, 'configured identity set'):
            SyntheticSectorReceiver(
                SIMULATED_PLAN,
                approved_sha256=APPROVED_SHA256,
                local_aircraft_id=ALPHA_ID,
                namespaces_by_aircraft={ALPHA_ID: ALPHA_NAMESPACE},
                timeout_ns=TIMEOUT_NS,
            )
        with self.assertRaisesRegex(SectorPlanError, 'no sector assignment'):
            _receiver('uav_charlie')

    def test_rejects_invalid_schema_origin_and_duplicate_keys(self) -> None:
        """Validate the site anchor and the versioned JSON envelope."""
        for field, value in (
            ('schema_version', True),
            ('schema_version', 3),
            (
                'site_origin',
                {
                    'latitude_deg': 91,
                    'longitude_deg': -122,
                    'altitude_amsl_m': 100,
                },
            ),
        ):
            with self.subTest(field=field, value=value):
                plan = json.loads(SIMULATED_PLAN.read_text(encoding='utf-8'))
                plan[field] = value
                with self.assertRaisesRegex(SectorPlanError, field):
                    self._load_variant(json.dumps(plan))
        with self.assertRaisesRegex(SectorPlanError, 'duplicate JSON key'):
            self._load_variant('{"schema_version": 2, "schema_version": 1}')

    def test_native_route_must_fit_every_handoff_and_in_place_landing_reserve(self) -> None:
        """Validate fixed native route containment before local command admission."""
        source = NATIVE_PLAN.read_text(encoding='utf-8')
        plan = self._load_variant(source)
        for assignment in plan.assignments:
            self.assertIsNotNone(assignment.route)

        outside_survey = json.loads(source)
        route = outside_survey['assignments'][0]['route']
        route['survey_waypoints_enu_m'][0] = [0, 0, 6]
        with self.assertRaisesRegex(SectorPlanError, 'survey reserve'):
            self._load_variant(json.dumps(outside_survey))

        outside_recovery = json.loads(source)
        volumes = outside_recovery['assignments'][0]['volumes']
        volumes['landing']['maximum_enu_m'][1] = 8
        with self.assertRaisesRegex(SectorPlanError, 'landing reserve must enclose'):
            self._load_variant(json.dumps(outside_recovery))

    def _load_variant(self, document: str) -> SectorPlan:
        """Validate the schema and geometry of a deliberately modified test plan."""
        content = document.encode('utf-8')
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'variant.json'
            path.write_bytes(content)
            return load_sector_plan(path, approved_sha256=hashlib.sha256(content).hexdigest())


class SectorObservationsTest(unittest.TestCase):
    """Preserve the preloaded reservations through asymmetric peer observations."""

    def test_partition_keeps_every_reservation_for_both_local_receivers(self) -> None:
        """Expire each peer on its own receiver clock without releasing space."""
        alpha = _receiver(ALPHA_ID)
        bravo = _receiver(BRAVO_ID)
        reservations = alpha.reservations
        self.assertIsNone(alpha.peer_status(BRAVO_ID, now_ns=0))
        self.assertTrue(alpha.bind_verified_session(BRAVO_ID, BRAVO_NAMESPACE, 'bravo-boot', 0))
        self.assertTrue(bravo.bind_verified_session(ALPHA_ID, ALPHA_NAMESPACE, 'alpha-boot', 5_000))
        self.assertTrue(alpha.observe(BRAVO_TOPIC, _bravo_report(1), 1))
        incoming = SectorReport(
            PeerSequence(ALPHA_ID, 'alpha-boot', 18),
            APPROVED_SHA256,
            'survey_alpha',
            TaskStatus.GROUNDED,
        )
        self.assertTrue(bravo.observe(f'{ALPHA_NAMESPACE}/peer_status', incoming, 5_003))
        self.assertFalse(alpha.observe(BRAVO_TOPIC, _bravo_report(1), 100))
        self.assertEqual(alpha.peer_status(BRAVO_ID, now_ns=100), TaskStatus.EXECUTING)
        self.assertIsNone(alpha.peer_status(BRAVO_ID, now_ns=101))
        self.assertEqual(bravo.peer_status(ALPHA_ID, now_ns=5_102), TaskStatus.GROUNDED)
        self.assertEqual(alpha.local_assignment().aircraft_id, ALPHA_ID)
        self.assertEqual(bravo.local_assignment().aircraft_id, BRAVO_ID)
        self.assertEqual(alpha.reservations, reservations)
        self.assertEqual(bravo.reservations, reservations)

        self.assertTrue(alpha.observe(BRAVO_TOPIC, _bravo_report(2), 110))
        self.assertEqual(alpha.peer_status(BRAVO_ID, now_ns=110), TaskStatus.EXECUTING)
        self.assertIsNone(bravo.peer_status(ALPHA_ID, now_ns=5_103))
        self.assertEqual(alpha.reservations, reservations)
        self.assertEqual(bravo.reservations, reservations)

    def test_rejoin_requires_new_verified_binding_and_discards_old_sessions(self) -> None:
        """Require newer binding evidence and reject both stale sample types."""
        receiver = _receiver(ALPHA_ID)
        reservations = receiver.reservations
        self.assertFalse(receiver.bind_verified_session(BRAVO_ID, ALPHA_NAMESPACE, 'bravo-boot', 0))
        self.assertTrue(receiver.bind_verified_session(BRAVO_ID, BRAVO_NAMESPACE, 'bravo-boot', 0))
        self.assertTrue(receiver.observe(BRAVO_TOPIC, _bravo_report(5), 1))
        self.assertTrue(receiver.bind_verified_session(BRAVO_ID, BRAVO_NAMESPACE, 'bravo-boot', 2))
        self.assertFalse(receiver.observe(BRAVO_TOPIC, _bravo_report(4), 3))
        self.assertFalse(receiver.bind_verified_session(BRAVO_ID, BRAVO_NAMESPACE, 'stale-bind', 2))

        rebooted = _bravo_report(0, boot_id='bravo-reboot')
        self.assertFalse(receiver.observe(BRAVO_TOPIC, rebooted, 101))
        self.assertIsNone(receiver.peer_status(BRAVO_ID, now_ns=101))
        self.assertTrue(
            receiver.bind_verified_session(BRAVO_ID, BRAVO_NAMESPACE, 'bravo-reboot', 105)
        )
        self.assertFalse(receiver.observe(BRAVO_TOPIC, rebooted, 104))
        self.assertIsNone(receiver.peer_status(BRAVO_ID, now_ns=105))
        self.assertFalse(receiver.observe(BRAVO_TOPIC, _bravo_report(6), 106))
        self.assertFalse(
            receiver.bind_verified_session(BRAVO_ID, BRAVO_NAMESPACE, 'bravo-boot', 107)
        )
        self.assertTrue(receiver.observe(BRAVO_TOPIC, rebooted, 108))
        self.assertEqual(receiver.peer_status(BRAVO_ID, now_ns=108), TaskStatus.EXECUTING)
        self.assertEqual(receiver.reservations, reservations)

    def test_plan_or_task_mismatch_blocks_admission_until_compatible_evidence(self) -> None:
        """Keep the mismatch through timeout and restart pending compatible evidence."""
        receiver = _receiver(ALPHA_ID)
        reservations = receiver.reservations
        self.assertTrue(receiver.bind_verified_session(BRAVO_ID, BRAVO_NAMESPACE, 'bravo-boot', 0))
        conflicting = _bravo_report(2, plan_sha256='different-plan')
        self.assertFalse(receiver.observe(f'{ALPHA_NAMESPACE}/peer_status', conflicting, 1))
        self.assertEqual(receiver.local_assignment().aircraft_id, ALPHA_ID)

        self.assertTrue(receiver.observe(BRAVO_TOPIC, conflicting, 2))
        self.assertIsNone(receiver.peer_status(BRAVO_ID, now_ns=2))
        with self.assertRaisesRegex(SectorPlanError, 'uav_bravo: peer plan digest mismatch'):
            receiver.local_assignment()
        self.assertFalse(receiver.observe(BRAVO_TOPIC, _bravo_report(2), 102))
        self.assertIsNone(receiver.peer_status(BRAVO_ID, now_ns=102))
        with self.assertRaisesRegex(SectorPlanError, 'peer plan digest mismatch'):
            receiver.local_assignment()
        self.assertTrue(
            receiver.bind_verified_session(BRAVO_ID, BRAVO_NAMESPACE, 'bravo-reboot', 103)
        )
        with self.assertRaisesRegex(SectorPlanError, 'peer plan digest mismatch'):
            receiver.local_assignment()

        self.assertTrue(
            receiver.observe(
                BRAVO_TOPIC,
                _bravo_report(0, boot_id='bravo-reboot', task_id='survey_alpha'),
                104,
            )
        )
        with self.assertRaisesRegex(SectorPlanError, 'uav_bravo: peer task ID mismatch'):
            receiver.local_assignment()
        self.assertTrue(
            receiver.observe(
                BRAVO_TOPIC,
                _bravo_report(1, boot_id='bravo-reboot', status=TaskStatus.COMPLETED),
                105,
            )
        )
        self.assertEqual(receiver.peer_status(BRAVO_ID, now_ns=105), TaskStatus.COMPLETED)
        self.assertEqual(receiver.local_assignment().task_id, 'survey_alpha')
        self.assertEqual(receiver.reservations, reservations)


def _receiver(local_aircraft_id: str) -> SyntheticSectorReceiver:
    """Construct one independent simulated receiver with preloaded identity data."""
    return SyntheticSectorReceiver(
        SIMULATED_PLAN,
        approved_sha256=APPROVED_SHA256,
        local_aircraft_id=local_aircraft_id,
        namespaces_by_aircraft=NAMESPACES,
        timeout_ns=TIMEOUT_NS,
    )


def _bravo_report(
    sequence: int,
    *,
    plan_sha256: str = APPROVED_SHA256,
    task_id: str = 'survey_bravo',
    boot_id: str = 'bravo-boot',
    status: TaskStatus = TaskStatus.EXECUTING,
) -> SectorReport:
    """Create a synthetic observation from the configured Bravo identity."""
    return SectorReport(PeerSequence(BRAVO_ID, boot_id, sequence), plan_sha256, task_id, status)


if __name__ == '__main__':
    unittest.main()
