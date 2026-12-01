# Copyright 2026 DroneSwarming maintainers.
"""Run each seeing fault scenario in an isolated bounded process group."""

from __future__ import annotations

import argparse
import ast
import os
import sys
from dataclasses import asdict
from pathlib import Path

SUITE_DIRECTORY = Path(__file__).resolve().parent
sys.path.insert(0, str(SUITE_DIRECTORY.parent))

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

ROS_DOMAIN = '83'
CASE_TIMEOUT_SEC = 35.0
MAXIMUM_TIMEOUT_SEC = 600.0
MAXIMUM_REPETITIONS = 100
TEST_MODULES = (
    'test_vehicle_faults',
    'test_executor_faults',
    'test_planner_faults',
    'test_pipeline_faults',
)


def test_names() -> list[str]:
    """Discover only this suite's explicitly named modules."""
    names: list[str] = []
    for module in TEST_MODULES:
        path = SUITE_DIRECTORY / f'{module}.py'
        tree = ast.parse(path.read_text(encoding='utf-8'))
        for definition in tree.body:
            if isinstance(definition, ast.ClassDef):
                names.extend(
                    f'{module}.{definition.name}.{method.name}'
                    for method in definition.body
                    if isinstance(method, ast.FunctionDef) and method.name.startswith('test_')
                )
    return names


def parse_args() -> argparse.Namespace:
    """Select scenarios and validate bounded execution options."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument(
        '--case', action='append', default=[], help='Case-name substring; repeatable'
    )
    selection.add_argument('--control', action='append', choices=CONTROL_NAMES, default=[])
    parser.add_argument('--repeat', type=int, default=1, help='Repeat selected cases, at most 100')
    parser.add_argument('--timeout-sec', type=float, default=CASE_TIMEOUT_SEC)
    parser.add_argument(
        '--trace-rmw', action='store_true', help='Record RMW request and response stages'
    )
    parser.add_argument('--list', action='store_true')
    parser.add_argument('--worker', help=argparse.SUPPRESS)
    arguments = parser.parse_args()
    if not 1 <= arguments.repeat <= MAXIMUM_REPETITIONS:
        parser.error('--repeat must be between 1 and 100')
    if not 1.0 <= arguments.timeout_sec <= MAXIMUM_TIMEOUT_SEC:
        parser.error('--timeout-sec must be 1..600')
    if arguments.trace_rmw and not os.environ.get('DRONE_TEST_RMW_TRACE_LIBRARY'):
        parser.error('--trace-rmw requires scripts/test-seeing-torture')
    if any(not any(fragment in name for name in test_names()) for fragment in arguments.case):
        parser.error('No seeing torture cases matched --case')
    return arguments


def main() -> int:
    """Run the selected cases and preserve machine-readable reports."""
    arguments = parse_args()
    if arguments.worker:
        if not arguments.worker.startswith(CONTROL_PREFIX):
            verify_isolation(ROS_DOMAIN)
        os.environ['SEEING_CASE_DIRECTORY'] = str(arguments.output)
        return run_worker(arguments.worker, arguments.output)
    if arguments.list:
        print('\n'.join(test_names()))
        return 0
    if arguments.control:
        names = [f'{CONTROL_PREFIX}{name}' for name in arguments.control]
    else:
        verify_isolation(ROS_DOMAIN)
        names = [
            name
            for name in test_names()
            if not arguments.case or any(fragment in name for fragment in arguments.case)
        ]
    trace_library = os.environ.get('DRONE_TEST_RMW_TRACE_LIBRARY', '')
    directory = arguments.output.resolve()
    directory.mkdir(parents=True, exist_ok=False)
    limits = Limits(arguments.timeout_sec)

    def run_case(name: str, case_directory: Path, interruption: Interruption) -> CaseOutcome:
        command = [
            sys.executable,
            str(Path(__file__).resolve()),
            '--worker',
            name,
            '--output',
            str(case_directory),
        ]
        environment = os.environ.copy()
        if arguments.trace_rmw:
            environment['LD_PRELOAD'] = trace_library
            environment['DRONE_TEST_RMW_TRACE_PATH'] = str(case_directory / 'rmw.tsv')
        return supervise(
            name,
            case_directory,
            command,
            environment=environment,
            limits=limits,
            interruption=interruption,
        )

    report = {
        'suite': 'seeing_torture',
        **provenance(SUITE_DIRECTORY),
        'mutation_seed': 20261119,
        'cases': names,
        'repetitions': arguments.repeat,
        'timeout_sec': arguments.timeout_sec,
        'trace_rmw': arguments.trace_rmw,
    }
    write_json(directory / 'manifest.json', report)
    results, exit_code = run_cases(names * arguments.repeat, directory, 'seeing_torture', run_case)
    counts = {
        status: sum(result.status == status for result in results)
        for status in ('PASS', 'FAIL', 'ERROR', 'TIMEOUT', 'INTERRUPTED')
    }
    write_json(
        directory / 'report.json',
        {**report, 'counts': counts, 'results': [asdict(result) for result in results]},
    )
    lines: list[str] = [
        '# Seeing torture results',
        '',
        '| Case | Status | Seconds |',
        '| --- | --- | --- |',
        *[
            f'| [{result.name}](./{result.artifacts}/result.json) '
            f'| {result.status} | {result.duration_sec} |'
            for result in results
        ],
        '',
    ]
    (directory / 'report.md').write_text('\n'.join(lines), encoding='utf-8')
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
