# Copyright 2026 DroneSwarming maintainers.
"""Run synthetic-peer cases with isolated processes and separate test and harness outcomes."""

# ruff: noqa: INP001

from __future__ import annotations

import contextlib
import json
import os
import signal
import subprocess
import sys
import time
import traceback
import unittest
import xml.etree.ElementTree as ET
from dataclasses import asdict, dataclass, field
from pathlib import Path
from types import TracebackType
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from collections.abc import Callable, Iterator
    from typing import TextIO

POLL_INTERVAL_SEC = 0.1
TERMINATION_GRACE_SEC = 2.0
KILL_GRACE_SEC = 3.0
CONTROL_NAMES = ('healthy', 'assertion', 'setup', 'teardown', 'process_exit', 'timeout')
CONTROL_PREFIX = 'control.'
ABRUPT_EXIT_CODE = 23
type TestError = tuple[type[BaseException], BaseException, TracebackType]


@dataclass
class WorkerOutcome:
    """Test method and fixture errors written by the worker after unittest completes."""

    tests_run: int = 0
    assertions: list[str] = field(default_factory=list)
    setup_errors: list[str] = field(default_factory=list)
    scenario_errors: list[str] = field(default_factory=list)
    teardown_errors: list[str] = field(default_factory=list)
    skipped: list[str] = field(default_factory=list)


@dataclass
class CaseOutcome:
    """Reconcile the worker's result with its process and artifact collection."""

    name: str
    artifacts: str
    command: list[str]
    status: str = 'ERROR'
    assertion_status: str = 'NOT_RUN'
    scenario_completion: str = 'INCOMPLETE'
    exit_code: int | None = None
    interruption: int | None = None
    watchdog: str | None = None
    duration_sec: float = 0.0
    peak_resident_bytes: int = 0
    peak_threads: int = 0
    assertions: list[str] = field(default_factory=list)
    setup_errors: list[str] = field(default_factory=list)
    scenario_errors: list[str] = field(default_factory=list)
    teardown_errors: list[str] = field(default_factory=list)
    collection_errors: list[str] = field(default_factory=list)
    skipped: list[str] = field(default_factory=list)


@dataclass(frozen=True)
class Limits:
    """Optional aggregate process-group resources and required wall-clock timeout."""

    timeout_sec: float
    memory_bytes: int | None = None
    thread_count: int | None = None
    log_bytes: int | None = None


@dataclass
class Interruption:
    """Defer signal handling until the supervisor can terminate and report its case."""

    signum: int | None = None


@contextlib.contextmanager
def handle_interrupts() -> Iterator[Interruption]:
    """Catch SIGINT and SIGTERM without interrupting process creation or reporting."""
    interruption = Interruption()

    def stop(signum: int, _frame: object) -> None:
        interruption.signum = interruption.signum or signum

    previous = {signum: signal.signal(signum, stop) for signum in (signal.SIGINT, signal.SIGTERM)}
    try:
        yield interruption
    finally:
        for signum, handler in previous.items():
            signal.signal(signum, handler)


def verify_isolation(domain: str) -> None:
    """Allow synthetic ROS peers only in a dedicated networkless Docker container."""
    interfaces = {path.name for path in Path('/sys/class/net').iterdir()}
    if not Path('/.dockerenv').exists() or interfaces != {'lo'}:
        message = 'Synthetic ROS cases require Docker --network none --ipc private'
        raise RuntimeError(message)
    if (
        os.environ.get('ROS_DOMAIN_ID') != domain
        or os.environ.get('ROS_LOCALHOST_ONLY') not in (None, '', '0')
        or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
        or os.environ.get('RMW_IMPLEMENTATION') != 'rmw_fastrtps_cpp'
        or os.environ.get('ROS_STATIC_PEERS')
    ):
        message = f'Synthetic ROS cases require domain {domain}, localhost discovery, and Fast DDS'
        raise RuntimeError(message)


def write_json(path: Path, value: object) -> None:
    """Replace a report atomically after its complete JSON has been written."""
    pending = path.with_suffix('.tmp')
    pending.write_text(json.dumps(value, indent=2) + '\n', encoding='utf-8')
    pending.replace(path)


class CaseResult(unittest.TextTestResult):
    """Keep unittest's console output and classify failures by fixture phase."""

    def __init__(self, stream: TextIO, descriptions: bool, verbosity: int) -> None:  # noqa: FBT001
        """Initialize the unittest reporter with independent outcome fields."""
        super().__init__(stream, descriptions, verbosity)
        self.outcome = WorkerOutcome()

    def record(self, error: TestError, *, assertion: bool) -> None:
        """Classify an exception by the unittest callback that entered the fixture."""
        trace = ''.join(traceback.format_exception(*error))
        frames = traceback.walk_tb(error[2])
        for frame, _line in frames:
            if frame.f_globals.get('__name__') not in {'unittest.case', 'unittest.suite'}:
                continue
            phase = frame.f_code.co_name
            if phase in {
                '_callCleanup',
                '_callTearDown',
                '_handleClassTearDown',
                '_handleModuleTearDown',
            }:
                self.outcome.teardown_errors.append(trace)
                return
            if phase == '_callTestMethod':
                errors = self.outcome.assertions if assertion else self.outcome.scenario_errors
                errors.append(trace)
                return
        self.outcome.setup_errors.append(trace)

    def addFailure(self, test: unittest.TestCase, error: TestError) -> None:  # noqa: N802
        """Retain the failure and its callback phase."""
        super().addFailure(test, error)
        self.record(error, assertion=True)

    def addError(self, test: unittest.TestCase, error: TestError) -> None:  # noqa: N802
        """Retain setup, scenario, or teardown exceptions."""
        super().addError(test, error)
        self.record(error, assertion=False)

    def addSubTest(  # noqa: N802
        self, test: unittest.TestCase, subtest: unittest.TestCase, error: TestError | None
    ) -> None:
        """Preserve unittest subtest failures alongside ordinary test failures."""
        super().addSubTest(test, subtest, error)
        if error is not None:
            self.record(error, assertion=issubclass(error[0], test.failureException))


class HarnessControl(unittest.TestCase):
    """Produce known outcomes without importing ROS or launching flight nodes."""

    def setUp(self) -> None:
        if self.id().endswith('.test_setup'):
            raise RuntimeError('Intentional setup exception')

    def test_setup(self) -> None:
        self.fail('The fixture must stop the case before dispatch')

    def test_healthy(self) -> None:
        """Start and reap a real process through the ordinary cleanup path."""
        child = subprocess.Popen([sys.executable, '-c', 'pass'])
        self.addCleanup(child.wait, timeout=2)

    def test_assertion(self) -> None:
        """Return an assertion failure with successful cleanup."""
        self.fail('Intentional scenario assertion')

    def test_teardown(self) -> None:
        """Return both a scenario assertion failure and a teardown exception."""
        self.addCleanup(self.fail, 'Intentional cleanup assertion')
        self.fail('Intentional scenario assertion before cleanup failure')

    def test_process_exit(self) -> None:
        """Exit the worker before the result is written."""
        os._exit(ABRUPT_EXIT_CODE)

    def test_timeout(self) -> None:
        """Block the worker while a descendant ignores graceful termination."""
        child_program = (
            'import os, signal, time; from pathlib import Path; '
            'signal.signal(signal.SIGTERM, signal.SIG_IGN); '
            'Path("descendant.pid").write_text(str(os.getpid())); time.sleep(60)'
        )
        child = subprocess.Popen(  # noqa: S603
            [sys.executable, '-c', child_program], cwd=os.environ['ROS_LOG_DIR']
        )
        child.wait()


def run_worker(name: str, directory: Path) -> int:
    """Run one case and write independent test-method and fixture results."""
    ros_log_directory = directory / 'ros'
    ros_log_directory.mkdir(exist_ok=True)
    os.environ['ROS_LOG_DIR'] = str(ros_log_directory)
    if name.startswith(CONTROL_PREFIX):
        suite = unittest.TestSuite([HarnessControl(f'test_{name.removeprefix(CONTROL_PREFIX)}')])
    else:
        suite = unittest.defaultTestLoader.loadTestsFromName(name)
    result: CaseResult = unittest.TextTestRunner(verbosity=2, resultclass=CaseResult).run(suite)
    outcome = result.outcome
    outcome.tests_run = result.testsRun
    outcome.skipped = [reason for _, reason in result.skipped]
    if result.expectedFailures or result.unexpectedSuccesses:
        outcome.scenario_errors.append('Expected failures and unexpected successes require review')
    write_json(directory / 'worker-result.json', asdict(outcome))
    return worker_exit_code(outcome)


def worker_exit_code(outcome: WorkerOutcome) -> int:
    """Reserve status 1 for a completed case with assertion failures alone."""
    if (
        outcome.tests_run != 1
        or outcome.setup_errors
        or outcome.scenario_errors
        or outcome.teardown_errors
        or outcome.skipped
    ):
        return 2
    return int(bool(outcome.assertions))


def group_usage(process_group: int) -> tuple[int, int]:
    """Read resident bytes and thread counts for live members of the worker group."""
    resident_bytes = 0
    thread_count = 0
    page_bytes = os.sysconf('SC_PAGE_SIZE')
    for path in Path('/proc').iterdir():
        if not path.name.isdigit():
            continue
        try:
            stat = (path / 'stat').read_text(encoding='utf-8').rsplit(')', 1)[1].split()
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        # proc_pid_stat fields start at state after the process name in parentheses.
        if int(stat[2]) == process_group and stat[0] not in {'Z', 'X'}:
            resident_bytes += int(stat[21]) * page_bytes
            thread_count += int(stat[17])
    return resident_bytes, thread_count


def terminate_group(process: subprocess.Popen[bytes]) -> bool:
    """Signal all owned descendants and verify that no live group members remain."""
    for signum, grace_sec in (
        (signal.SIGTERM, TERMINATION_GRACE_SEC),
        (signal.SIGKILL, KILL_GRACE_SEC),
    ):
        with contextlib.suppress(ProcessLookupError):
            os.killpg(process.pid, signum)
        deadline_sec = time.monotonic() + grace_sec
        while time.monotonic() < deadline_sec:
            if process.poll() is not None and group_usage(process.pid)[1] == 0:
                return True
            time.sleep(POLL_INTERVAL_SEC)
    return False


def watch_process(  # noqa: PLR0913
    process: subprocess.Popen[bytes],
    directory: Path,
    *,
    limits: Limits,
    interruption: Interruption,
    result: CaseOutcome,
    started_sec: float,
) -> None:
    """Record sampled resource use until the process exits or reaches a limit."""
    while interruption.signum is None:
        resident_bytes, threads = group_usage(process.pid)
        result.peak_resident_bytes = max(result.peak_resident_bytes, resident_bytes)
        result.peak_threads = max(result.peak_threads, threads)
        if time.monotonic() - started_sec >= limits.timeout_sec:
            result.watchdog = f'Wall time reached {limits.timeout_sec} seconds'
        elif limits.memory_bytes is not None and resident_bytes > limits.memory_bytes:
            result.watchdog = f'Resident memory exceeded {limits.memory_bytes} bytes'
        elif limits.thread_count is not None and threads > limits.thread_count:
            result.watchdog = f'Thread count exceeded {limits.thread_count}'
        elif limits.log_bytes is not None:
            log_bytes = 0
            for path in directory.rglob('*'):
                with contextlib.suppress(FileNotFoundError):
                    if path.is_file():
                        log_bytes += path.stat().st_size
            if log_bytes > limits.log_bytes:
                result.watchdog = f'Artifacts exceeded {limits.log_bytes} bytes'
        if result.watchdog or process.poll() is not None:
            return
        time.sleep(POLL_INTERVAL_SEC)


def collect_worker_result(path: Path, result: CaseOutcome) -> None:
    """Record a complete worker result or a separate collection failure."""
    try:
        payload = WorkerOutcome(**json.loads(path.read_text(encoding='utf-8')))
    except (OSError, TypeError, ValueError) as error:
        result.collection_errors.append(f'Cannot collect {path.name}: {error}')
        return
    if payload.tests_run != 1 and not payload.setup_errors:
        result.collection_errors.append(f'Expected one test; worker ran {payload.tests_run}')
    result.assertions = payload.assertions
    result.setup_errors = payload.setup_errors
    result.scenario_errors = payload.scenario_errors
    result.teardown_errors.extend(payload.teardown_errors)
    result.skipped = payload.skipped
    if payload.tests_run == 1 and not payload.setup_errors and not payload.skipped:
        result.scenario_completion = 'COMPLETE'
        if payload.assertions:
            result.assertion_status = 'FAIL'
        elif payload.scenario_errors:
            result.assertion_status = 'ERROR'
        else:
            result.assertion_status = 'PASS'
    expected_code = worker_exit_code(payload)
    if result.exit_code != expected_code and not result.watchdog and not result.interruption:
        result.collection_errors.append(
            f'Worker exited {result.exit_code}; report implies {expected_code}'
        )


def supervise(  # noqa: PLR0913
    name: str,
    directory: Path,
    command: list[str],
    *,
    environment: dict[str, str],
    limits: Limits,
    interruption: Interruption,
) -> CaseOutcome:
    """Own the case group, bound execution and retain outcome components."""
    directory.mkdir(parents=True)
    result = CaseOutcome(name, directory.name, command)
    started_sec = time.monotonic()
    try:
        with (directory / 'console.log').open('wb') as log:
            process = subprocess.Popen(  # noqa: S603
                command,
                env=environment,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            try:
                watch_process(
                    process,
                    directory,
                    limits=limits,
                    interruption=interruption,
                    result=result,
                    started_sec=started_sec,
                )
            finally:
                if process.poll() is not None and group_usage(process.pid)[1] != 0:
                    result.teardown_errors.append('Worker exited with live descendants')
                if not terminate_group(process):
                    result.teardown_errors.append('Process group survived termination deadline')
                result.exit_code = process.returncode
    except OSError as error:
        result.collection_errors.append(f'Worker supervision failed: {error}')
    result.interruption = interruption.signum
    collect_worker_result(directory / 'worker-result.json', result)
    result.duration_sec = round(time.monotonic() - started_sec, 3)
    if result.interruption:
        result.status = 'INTERRUPTED'
    elif result.watchdog:
        result.status = 'TIMEOUT' if result.watchdog.startswith('Wall time') else 'ERROR'
    elif not any(
        (
            result.setup_errors,
            result.scenario_errors,
            result.teardown_errors,
            result.collection_errors,
            result.skipped,
        )
    ):
        result.status = result.assertion_status
    write_json(directory / 'result.json', asdict(result))
    return result


def run_cases(
    names: list[str],
    directory: Path,
    suite_name: str,
    run_case: Callable[[str, Path, Interruption], CaseOutcome],
) -> tuple[list[CaseOutcome], int]:
    """Collect case results, preserve JUnit classifications, and return the suite exit status."""
    results: list[CaseOutcome] = []
    with handle_interrupts() as interruption:
        for index, name in enumerate(names, start=1):
            if interruption.signum is not None:
                break
            result = run_case(name, directory / f'{index:03d}-{name}', interruption)
            results.append(result)
            print(f'{result.status} {name} ({result.duration_sec}s)', flush=True)  # noqa: T201
            write_json(directory / 'results.json', [asdict(item) for item in results])
        failures = sum(result.status == 'FAIL' for result in results)
        errors = sum(result.status not in {'PASS', 'FAIL'} for result in results)
        suite = ET.Element(
            'testsuite',
            name=suite_name,
            tests=str(len(results)),
            failures=str(failures),
            errors=str(errors),
        )
        for result in results:
            case = ET.SubElement(suite, 'testcase', name=result.name, time=str(result.duration_sec))
            if result.status != 'PASS':
                tag = 'failure' if result.status == 'FAIL' else 'error'
                ET.SubElement(
                    case, tag, message=result.status
                ).text = f'{result.artifacts}/result.json'
        ET.ElementTree(suite).write(directory / 'junit.xml', encoding='utf-8', xml_declaration=True)
        if interruption.signum is not None:
            return results, 128 + interruption.signum
    if errors:
        return results, 2
    return results, int(failures > 0)
