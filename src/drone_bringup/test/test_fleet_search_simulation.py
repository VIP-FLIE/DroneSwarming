# Copyright 2026 DroneSwarming maintainers.
"""Check the isolated fleet search launch configuration without starting nodes."""

from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from types import ModuleType
from unittest import TestCase, main

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions

from swarm_coordination.sector_plan import SectorPlanError

PACKAGE_DIRECTORY = Path(__file__).resolve().parents[1]
MANIFEST = PACKAGE_DIRECTORY / 'config' / 'simulated_fleet.json'
NATIVE_PLAN = PACKAGE_DIRECTORY.parent / 'mission_planner/examples/synthetic/two-sector-native.json'
APPROVED_SHA256 = 'ddc77d78ba1f7d318e84efc43b11a3593726dcd7414eb7cd95488a0fe675e3ee'


class FleetSearchLaunchTest(TestCase):
    """Validate the preflight setup and default disabled command flag."""

    def test_default_disabled_and_requires_commissioned_plan(self) -> None:
        """Load two vehicle groups only when the approved digest matches the file."""
        launch = _load_launch()
        description = launch.generate_launch_description()
        enable_argument = next(
            entity
            for entity in description.entities
            if isinstance(entity, DeclareLaunchArgument)
            and entity.name == 'enable_simulated_commands'
        )
        context = LaunchContext()
        self.assertEqual(perform_substitutions(context, enable_argument.default_value), 'false')
        context.launch_configurations.update(
            {
                'manifest': str(MANIFEST),
                'sector_plan': str(NATIVE_PLAN),
                'sector_plan_sha256': APPROVED_SHA256,
                'enable_simulated_commands': 'false',
                'ground_intent_root': '',
            }
        )
        self.assertEqual(len(launch._include_aircraft(context)), 2)
        context.launch_configurations['sector_plan_sha256'] = '0' * 64
        with self.assertRaisesRegex(SectorPlanError, 'approved SHA-256 digest'):
            launch._include_aircraft(context)


def _load_launch() -> ModuleType:
    """Import the standard ROS launch file using its source path."""
    path = PACKAGE_DIRECTORY / 'launch' / 'fleet_search_simulation.launch.py'
    specification = spec_from_file_location('fleet_search_simulation', path)
    if specification is None or specification.loader is None:
        message = f'unable to import launch file {path}'
        raise RuntimeError(message)
    module = module_from_spec(specification)
    specification.loader.exec_module(module)
    return module


if __name__ == '__main__':
    main()
