# Copyright 2026 DroneSwarming maintainers.
"""Summarize one single-client service or action endpoint in an RMW boundary trace."""

from __future__ import annotations

import argparse
import json
from itertools import pairwise
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from collections.abc import Iterable

STAGES = ('request_sent', 'request_taken', 'response_sent', 'response_taken')


def summarize(rows: Iterable[str], endpoint: str) -> dict[str, object]:
    """Classify the first missing boundary using endpoint-local request sequence IDs."""
    stages: dict[str, dict[int, tuple[int, int]]] = {stage: {} for stage in STAGES}
    qos: dict[str, dict[str, int]] = {}
    rmw_errors: list[dict[str, str | int]] = []
    for row in rows:
        stage, completed, _process_id, service, *fields = row.rstrip('\n').split('\t')
        if service != endpoint:
            continue
        if stage == 'qos':
            role, status, *profile = fields
            qos[role] = {
                'status': int(status),
                **dict(
                    zip(
                        ('depth', 'history', 'reliability', 'durability'),
                        map(int, profile),
                        strict=True,
                    )
                ),
            }
            continue
        sequence, status, entered, *_ = map(int, fields)
        if status:
            rmw_errors.append({'stage': stage, 'sequence': sequence, 'status': status})
            continue
        if sequence in stages[stage]:
            message = f'{endpoint} has duplicate sequence {sequence} at {stage}'
            raise ValueError(message)
        stages[stage][sequence] = (int(completed), entered)

    if not stages['request_sent']:
        message = f'No successful sends recorded for {endpoint}'
        raise ValueError(message)
    submitted = [timing[1] for timing in stages['request_sent'].values()]
    return {
        'endpoint': endpoint,
        'counts': {stage: len(events) for stage, events in stages.items()},
        'missing': {
            next_stage: sorted(set(stages[previous]) - set(stages[next_stage]))
            for previous, next_stage in pairwise(STAGES)
        },
        'qos': qos,
        'rmw_errors': rmw_errors,
        'submit_span_sec': (max(submitted) - min(submitted)) / 1_000_000_000,
        'maximum_server_turnaround_sec': max(
            (
                (stages['response_sent'][sequence][0] - taken[0]) / 1_000_000_000
                for sequence, taken in stages['request_taken'].items()
                if sequence in stages['response_sent']
            ),
            default=None,
        ),
    }


def main() -> None:
    """Print a replayable summary without ROS imports."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    parser.add_argument('endpoint')
    options = parser.parse_args()
    with options.trace.open(encoding='utf-8') as stream:
        print(json.dumps(summarize(stream, options.endpoint), indent=2))  # noqa: T201


if __name__ == '__main__':
    main()
