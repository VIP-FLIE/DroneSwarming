# Copyright 2026 DroneSwarming maintainers.
"""Verify the runner reports test outcomes and owns descendant process lifetime."""

# ruff: noqa: INP001, PT009

from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

TEST_DIRECTORY = Path(__file__).resolve().parent
RUNNERS = (('blind', '--artifact-dir'), ('seeing', '--output'))
CONTROL_OPTIONS = [
    '--control',
    'healthy',
    '--control',
    'assertion',
    '--control',
    'teardown',
    '--control',
    'process_exit',
    '--control',
    'timeout',
]
EXPECTED_STATUSES = ['PASS', 'FAIL', 'ERROR', 'ERROR', 'TIMEOUT']


def runner_command(suite: str, output_flag: str, output: Path) -> list[str]:
    """Construct the same CLI invocation users and CI run."""
    runner = TEST_DIRECTORY / f'{suite}_torture' / 'run.py'
    return [sys.executable, str(runner), output_flag, str(output)]


class TestTortureRunner(unittest.TestCase):
    """Exercise each adapter without requiring ROS nodes or middleware."""

    def assert_descendant_stopped(self, pid_file: Path) -> None:
        """Check that the forced descendant exited, including when init is still reaping it."""
        pid = int(pid_file.read_text(encoding='utf-8'))
        stat = Path(f'/proc/{pid}/stat')
        try:
            process_state = stat.read_text(encoding='utf-8').rsplit(')', 1)[1].split()[0]
        except FileNotFoundError:
            return
        self.assertEqual(process_state, 'Z')

    def test_controls(self) -> None:
        """Verify controls separate assertion, teardown, worker exit and watchdog outcomes."""
        with tempfile.TemporaryDirectory() as temporary:
            for suite, output_flag in RUNNERS:
                with self.subTest(suite=suite):
                    output = Path(temporary) / suite
                    command = runner_command(suite, output_flag, output)
                    result = subprocess.run(  # noqa: S603
                        [*command, '--timeout-sec', '1', *CONTROL_OPTIONS],
                        capture_output=True,
                        text=True,
                        check=False,
                        timeout=15,
                    )
                    self.assertEqual(result.returncode, 2, result.stdout + result.stderr)
                    cases = json.loads((output / 'results.json').read_text(encoding='utf-8'))
                    self.assertEqual([case['status'] for case in cases], EXPECTED_STATUSES)
                    self.assertEqual(cases[0]['assertion_status'], 'PASS')
                    self.assertFalse(cases[0]['teardown_errors'])
                    self.assertEqual(cases[1]['assertion_status'], 'FAIL')
                    self.assertFalse(cases[1]['teardown_errors'])
                    self.assertEqual(cases[2]['assertion_status'], 'FAIL')
                    self.assertIn('Intentional cleanup assertion', cases[2]['teardown_errors'][0])
                    self.assertEqual(cases[3]['exit_code'], 23)
                    self.assertTrue(cases[3]['collection_errors'])
                    self.assertEqual(cases[4]['exit_code'], -signal.SIGTERM)
                    self.assertFalse(cases[4]['teardown_errors'])
                    junit_path = output / 'junit.xml'
                    junit = ET.fromstring(junit_path.read_bytes())  # noqa: S314
                    self.assertEqual(junit.attrib['failures'], '1')
                    self.assertEqual(junit.attrib['errors'], '3')
                    self.assert_descendant_stopped(
                        output / cases[4]['artifacts'] / 'ros' / 'descendant.pid'
                    )

    def test_interrupted_controls(self) -> None:
        """Verify both supervisor signals preserve the case report and terminate descendants."""
        with tempfile.TemporaryDirectory() as temporary:
            for suite, output_flag in RUNNERS:
                for signum in (signal.SIGINT, signal.SIGTERM):
                    with self.subTest(suite=suite, signum=signum):
                        output = Path(temporary) / f'{suite}-{signum}'
                        command = runner_command(suite, output_flag, output)
                        with subprocess.Popen(  # noqa: S603
                            [*command, '--timeout-sec', '10', '--control', 'timeout'],
                            stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT,
                            text=True,
                        ) as process:
                            pid_file = output / '001-control.timeout' / 'ros' / 'descendant.pid'
                            deadline = time.monotonic() + 5.0
                            while not pid_file.exists() and time.monotonic() < deadline:
                                time.sleep(0.05)
                            self.assertTrue(pid_file.exists())
                            os.kill(process.pid, signum)
                            stdout, _ = process.communicate(timeout=10)
                        self.assertEqual(process.returncode, 128 + signum, stdout)
                        case = json.loads((output / 'results.json').read_text(encoding='utf-8'))[0]
                        self.assertEqual(case['status'], 'INTERRUPTED')
                        self.assertEqual(case['interruption'], signum)
                        self.assertFalse(case['teardown_errors'])
                        self.assert_descendant_stopped(pid_file)


if __name__ == '__main__':
    unittest.main()
