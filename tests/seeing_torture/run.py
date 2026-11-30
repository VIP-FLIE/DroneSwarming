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


def main() -> int:
    """Select scenarios, preserve case reports, and propagate the suite exit status."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument('--case', default='', help='Run case names containing this substring')
    selection.add_argument('--control', action='append', choices=CONTROL_NAMES, default=[])
    parser.add_argument('--repeat', type=int, default=1, help='Repeat selected cases, at most 100')
    parser.add_argument('--timeout-sec', type=float, default=CASE_TIMEOUT_SEC)
    parser.add_argument('--list', action='store_true')
    parser.add_argument('--worker', help=argparse.SUPPRESS)
    arguments = parser.parse_args()
    if arguments.worker:
        if not arguments.worker.startswith(CONTROL_PREFIX):
            verify_isolation(ROS_DOMAIN)
        os.environ['SEEING_CASE_DIRECTORY'] = str(arguments.output)
        return run_worker(arguments.worker, arguments.output)
    if not 1 <= arguments.repeat <= MAXIMUM_REPETITIONS:
        parser.error('--repeat must be between 1 and 100')
    if not 1.0 <= arguments.timeout_sec <= MAXIMUM_TIMEOUT_SEC:
        parser.error('--timeout-sec must be 1..600')
    if arguments.list:
        print('\n'.join(test_names()))
        return 0
    if arguments.control:
        names = [f'{CONTROL_PREFIX}{name}' for name in arguments.control]
    else:
        verify_isolation(ROS_DOMAIN)
        names = [name for name in test_names() if arguments.case in name]
        if not names:
            parser.error('No seeing torture cases matched --case')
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
        return supervise(
            name,
            case_directory,
            command,
            environment=os.environ.copy(),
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
