"""Run each blind wire test in an isolated bounded process group."""

from __future__ import annotations

import argparse
import ast
import os
import sys
import time
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from collections.abc import Callable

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

ROS_DOMAIN = '213'
DEFAULT_TIMEOUT_SEC = 90.0
MEMORY_LIMIT_BYTES = 1536 * 1024 * 1024
LOG_LIMIT_BYTES = 64 * 1024 * 1024
THREAD_LIMIT = 512
MAXIMUM_FUZZ_COUNT = 4096
MAXIMUM_TIMEOUT_SEC = 600.0


def discover() -> list[str]:
    """List this suite's test definitions without importing ROS or application modules."""
    names: list[str] = []
    for path in sorted(SUITE_DIRECTORY.glob('test_*.py')):
        module = ast.parse(path.read_text(encoding='utf-8'))
        for definition in module.body:
            if isinstance(definition, ast.ClassDef):
                names.extend(
                    f'{path.stem}.{definition.name}.{method.name}'
                    for method in definition.body
                    if isinstance(method, ast.FunctionDef) and method.name.startswith('test_')
                )
    return names


def case_runner(
    seed: int, fuzz_count: int, timeout_sec: float
) -> Callable[[str, Path, Interruption], CaseOutcome]:
    """Configure repeatable blind scenarios with resource and wall-time limits."""
    limits = Limits(timeout_sec, MEMORY_LIMIT_BYTES, THREAD_LIMIT, LOG_LIMIT_BYTES)

    def run_case(name: str, directory: Path, interruption: Interruption) -> CaseOutcome:
        environment = os.environ | {
            'BLIND_ARTIFACT_DIRECTORY': str(directory),
            'BLIND_SEED': str(seed),
            'BLIND_FUZZ_COUNT': str(fuzz_count),
            'PYTHONUNBUFFERED': '1',
        }
        command = [sys.executable, str(Path(__file__).resolve()), '--worker', name]
        return supervise(
            name,
            directory,
            command,
            environment=environment,
            limits=limits,
            interruption=interruption,
        )

    return run_case


def main() -> int:
    """Select exact scenario names or harness controls and emit CI results."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--list', action='store_true', help='List scenarios without ROS imports')
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument(
        '--case', action='append', default=[], help='Exact case name; repeatable'
    )
    selection.add_argument('--control', action='append', choices=CONTROL_NAMES, default=[])
    parser.add_argument('--worker', help=argparse.SUPPRESS)
    parser.add_argument('--seed', type=int, default=20261119)
    parser.add_argument('--fuzz-count', type=int, default=64)
    parser.add_argument('--timeout-sec', type=float, default=DEFAULT_TIMEOUT_SEC)
    parser.add_argument(
        '--artifact-dir', type=Path, default=Path('run-logs') / f'blind-{time.time_ns()}'
    )
    arguments = parser.parse_args()
    if arguments.worker:
        if not arguments.worker.startswith(CONTROL_PREFIX):
            verify_isolation(ROS_DOMAIN)
        return run_worker(arguments.worker, Path(os.environ['BLIND_ARTIFACT_DIRECTORY']))

    names = discover()
    if arguments.list:
        print('\n'.join(names))
        return 0
    if (
        not 1 <= arguments.fuzz_count <= MAXIMUM_FUZZ_COUNT
        or not 1.0 <= arguments.timeout_sec <= MAXIMUM_TIMEOUT_SEC
    ):
        parser.error('fuzz-count must be 1..4096 and timeout-sec must be 1..600')
    if any(name not in names for name in arguments.case):
        parser.error('Unknown case; use --list for exact names')
    if arguments.control:
        selected = [f'{CONTROL_PREFIX}{name}' for name in arguments.control]
    else:
        verify_isolation(ROS_DOMAIN)
        selected = arguments.case or names
    directory = arguments.artifact_dir.resolve()
    directory.mkdir(parents=True, exist_ok=False)
    write_json(
        directory / 'manifest.json',
        {
            'suite': 'blind_torture',
            **provenance(SUITE_DIRECTORY),
            'seed': arguments.seed,
            'fuzz_count': arguments.fuzz_count,
            'cases': selected,
            'timeout_sec': arguments.timeout_sec,
            'memory_limit_bytes': MEMORY_LIMIT_BYTES,
            'thread_limit': THREAD_LIMIT,
            'log_limit_bytes': LOG_LIMIT_BYTES,
        },
    )
    print(f'Blind torture artifacts: {directory}', flush=True)
    _, exit_code = run_cases(
        selected,
        directory,
        'blind_torture',
        case_runner(arguments.seed, arguments.fuzz_count, arguments.timeout_sec),
    )
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
