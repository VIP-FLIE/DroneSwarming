"""Validate manifest parsing and fleet-wide identity conflicts."""

import json
import tempfile
import unittest
from pathlib import Path

from drone_bringup.fleet_manifest import AircraftIdentity, FleetManifestError, load_fleet_manifest

EXAMPLE_PATH = Path(__file__).resolve().parents[1] / 'config' / 'simulated_fleet.json'


class FleetManifestTest(unittest.TestCase):
    """Exercise the typed identities using the installed example's source fixture."""

    def load_modified_manifest(self, field_name: str, value: object) -> tuple[AircraftIdentity, ...]:
        """Change one field on the second aircraft and parse the resulting manifest."""
        document: dict[str, list[dict[str, object]]] = json.loads(EXAMPLE_PATH.read_text())
        document['aircraft'][1][field_name] = value
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'fleet.json'
            path.write_text(json.dumps(document))
            return load_fleet_manifest(path)

    def test_loads_example(self) -> None:
        """Pass independent identity values to each flight-disabled child launch."""
        alpha, bravo = load_fleet_manifest(EXAMPLE_PATH)
        self.assertEqual(
            alpha.launch_arguments(),
            {
                'namespace': '/fleet_sim/alpha',
                'vehicle_id': 'uav_alpha',
                'px4_topic_prefix': '/fleet_sim_px4/alpha/fmu',
                'px4_system_id': '2',
                'mission_connection_url': 'udpin://127.0.0.1:14541',
                'flight_capability_profile': 'native',
                'require_explicit_landing': 'true',
                'require_verified_px4_identity': 'true',
                'enable_flight_commands': 'false',
            },
        )
        self.assertEqual(bravo.launch_arguments()['enable_flight_commands'], 'false')
        self.assertEqual(alpha.airframe_id, 'synthetic-airframe-alpha')
        self.assertEqual(alpha.xrce_client_key, 2)
        self.assertEqual(bravo.airframe_id, 'synthetic-airframe-bravo')
        self.assertEqual(bravo.xrce_client_key, 3)
        self.assertEqual(
            bravo.launch_arguments(enable_flight_commands=True)['enable_flight_commands'], 'true'
        )

    def test_rejects_duplicate_bindings(self) -> None:
        """Reject each field that must identify exactly one fleet member."""
        document: dict[str, list[dict[str, object]]] = json.loads(EXAMPLE_PATH.read_text())
        unique_fields = (
            'airframe_id',
            'vehicle_id',
            'namespace',
            'px4_topic_prefix',
            'xrce_client_key',
            'px4_system_id',
            'mission_connection_url',
        )
        for field_name in unique_fields:
            with self.subTest(field=field_name):
                with self.assertRaisesRegex(FleetManifestError, f'duplicate {field_name}'):
                    self.load_modified_manifest(field_name, document['aircraft'][0][field_name])

    def test_rejects_invalid_and_unsupported_fields(self) -> None:
        """Reject ambiguous routing, malformed identifiers, and executable profiles."""
        invalid_values = (
            ('namespace', '/fleet_sim/alpha/'),
            ('namespace', 'fleet_sim/alpha'),
            ('vehicle_id', 'a' * 65),
            ('px4_topic_prefix', '/fleet_sim_px4//alpha/fmu'),
            ('px4_system_id', True),
            ('px4_system_id', 256),
            ('xrce_client_key', 0),
            ('mission_connection_url', 'udpin://0.0.0.0:14542'),
            ('mission_connection_url', 'udpin://127.0.0.1:65536'),
            ('mission_connection_url', 'udpout://127.0.0.1:14542'),
            ('flight_capability_profile', 'offboard_simulation'),
            ('enable_flight_commands', True),
        )
        for field_name, value in invalid_values:
            with self.subTest(field=field_name, value=value):
                with self.assertRaises(FleetManifestError):
                    self.load_modified_manifest(field_name, value)

    def test_rejects_repeated_json_key(self) -> None:
        """Reject a contradictory object before JSON decoding drops its first value."""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'fleet.json'
            path.write_text('{"schema_version": 2, "schema_version": 1, "aircraft": []}')
            with self.assertRaisesRegex(FleetManifestError, 'duplicate JSON key'):
                load_fleet_manifest(path)


if __name__ == '__main__':
    unittest.main()
