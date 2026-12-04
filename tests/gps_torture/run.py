"""Select and supervise one-vehicle DDS qualification cases."""

from __future__ import annotations

import argparse
import os
import sys
import tempfile
from pathlib import Path

TEST_DIRECTORY = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TEST_DIRECTORY))

from torture_provenance import provenance  # noqa: E402
from torture_runner import (  # noqa: E402
    CONTROL_NAMES,
    CONTROL_PREFIX,
    CaseOutcome,
    Interruption,
    Limits,
    run_cases,
    run_worker,
    supervise,
    verify_isolation,
    write_json,
)

DEFAULT_SEED = 1731
ROS_DOMAIN = '41'
CASE_MODULE = 'gps_torture.suite'
CASES = (
    'healthy_solo',
    'normal_file_cli',
    'passive_disabled',
    'passive_airborne_restart',
    'dual_rejected',
    'wrong_vehicle_rejected',
    'strict_parser',
    'stale_position',
    'frozen_position',
    'reordered_position',
    'nonarrival',
    'cancel_navigation',
    'controller_loss',
)


def main() -> int:
    """Run isolated worker processes and record the replay configuration."""
    parser = argparse.ArgumentParser(description=__doc__)
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument('--case', choices=CASES, action='append')
    selection.add_argument('--control', choices=CONTROL_NAMES, action='append')
    selection.add_argument('--list', action='store_true')
    parser.add_argument('--seed', type=int, default=DEFAULT_SEED)
    parser.add_argument('--fuzz-count', type=int, default=64, choices=range(1, 513), metavar='1..512')
    parser.add_argument('--artifact-dir', type=Path)
    parser.add_argument('--timeout-sec', type=int, default=125, choices=range(1, 301), metavar='1..300')
    parser.add_argument('--worker', nargs=2, metavar=('NAME', 'DIRECTORY'), help=argparse.SUPPRESS)
    arguments: argparse.Namespace = parser.parse_args()
    if arguments.worker:
        name, directory = arguments.worker
        if not name.startswith(CONTROL_PREFIX):
            verify_isolation(ROS_DOMAIN)
        return run_worker(name, Path(directory))
    if arguments.list:
        print('\n'.join(CASES))
        return 0
    if arguments.control:
        names = [CONTROL_PREFIX + control for control in arguments.control]
    else:
        verify_isolation(ROS_DOMAIN)
        names = arguments.case or list(CASES)
    if arguments.artifact_dir is None:
        directory = Path(tempfile.mkdtemp(prefix='drone-gps-torture-'))
    else:
        directory = arguments.artifact_dir.resolve()
        directory.mkdir(parents=True)
    print(f'Test artifacts: {directory}', flush=True)
    write_json(
        directory / 'replay.json',
        {
            **provenance(Path(__file__).resolve().parent),
            'seed': arguments.seed,
            'fuzz_count': arguments.fuzz_count,
            'selected_cases': names,
        },
    )

    def run_case(name: str, destination: Path, interruption: Interruption) -> CaseOutcome:
        """Launch one bounded scenario with a fresh process group."""
        case = name if arguments.control else f'{CASE_MODULE}.GpsCases.test_{name}'
        return supervise(
            name,
            destination,
            [sys.executable, '-B', __file__, '--worker', case, str(destination)],
            environment={
                **os.environ,
                'DRONE_TEST_SEED': str(arguments.seed),
                'DRONE_TEST_FUZZ_COUNT': str(arguments.fuzz_count),
            },
            limits=Limits(arguments.timeout_sec, log_bytes=64 * 1024 * 1024),
            interruption=interruption,
        )

    _results, exit_status = run_cases(names, directory, CASE_MODULE, run_case)
    return exit_status


if __name__ == '__main__':
    raise SystemExit(main())
