"""Reconcile the DDS observer verdict with the headless process cleanup."""

from __future__ import annotations

import argparse
import json
import xml.etree.ElementTree as ElementTree
from pathlib import Path

from torture_runner import write_json

REPORT = Path('/artifacts/verdict.json')
CONSOLE = Path('/artifacts/console')
TIMEOUT_EXIT = 124
INTERRUPT_EXITS = {130, 143}


def report(scenario: str, exit_code: int) -> None:
    """Retain independent scenario and teardown outcomes and write a JUnit result."""
    outcome: dict[str, object] = {'scenario': scenario}
    if REPORT.is_file():
        outcome.update(json.loads(REPORT.read_text(encoding='utf-8')))
    scenario_status = str(outcome.get('status', 'INCOMPLETE'))
    cleanup_errors = [path.stem for path in sorted(CONSOLE.glob('*.forced-stop'))]
    early_exits = CONSOLE / 'early-exits.txt'
    if early_exits.is_file():
        cleanup_errors.extend(
            f'{process}: exited before teardown'
            for process in early_exits.read_text(encoding='utf-8').splitlines()
        )
    if exit_code in INTERRUPT_EXITS:
        status = 'INTERRUPTED'
    elif exit_code == TIMEOUT_EXIT:
        status = 'TIMEOUT'
    elif cleanup_errors or scenario_status == 'INCOMPLETE':
        status = 'ERROR'
    else:
        status = scenario_status
    outcome.update(
        status=status, scenario_status=scenario_status, exit_code=exit_code,
        cleanup_errors=cleanup_errors,
    )
    write_json(REPORT, outcome)
    counts = {
        'tests': '1',
        'failures': str(int(status == 'FAIL')),
        'errors': str(int(status not in {'PASS', 'FAIL', 'UNSUPPORTED'})),
        'skipped': str(int(status == 'UNSUPPORTED')),
    }
    suite = ElementTree.Element('testsuite', name='solo_dds_sitl', attrib=counts)
    case = ElementTree.SubElement(suite, 'testcase', name=scenario)
    if status != 'PASS':
        tag = {'FAIL': 'failure', 'UNSUPPORTED': 'skipped'}.get(status, 'error')
        ElementTree.SubElement(case, tag, message=status).text = str(outcome.get('message', ''))
    ElementTree.ElementTree(suite).write(
        REPORT.with_name('junit.xml'), encoding='utf-8', xml_declaration=True
    )


def main() -> None:
    """Use the enclosing shell's terminal code to preserve failures before Python starts."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenario')
    parser.add_argument('exit_code', type=int)
    arguments = parser.parse_args()
    report(arguments.scenario, arguments.exit_code)


if __name__ == '__main__':
    main()
