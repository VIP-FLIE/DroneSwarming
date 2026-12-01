# Copyright 2026 DroneSwarming maintainers.
"""Record Gazebo world time and wall time from native simulator statistics."""

from __future__ import annotations

import argparse
import csv
import sys
import threading
import time
from contextlib import suppress

from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node

NANOSECONDS_PER_SECOND = 1_000_000_000


def main() -> None:
    """Write one timestamped CSV row for each native world statistics message."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('world')
    arguments = parser.parse_args()
    writer = csv.writer(sys.stdout)
    writer.writerow(
        (
            'received_monotonic_ns',
            'simulation_time_ns',
            'real_time_ns',
            'iterations',
            'paused',
            'published_real_time_factor',
        )
    )

    def record(message: WorldStatistics) -> None:
        """Pair Gazebo's native counters with the host clock used by the flight runner."""
        writer.writerow(
            (
                time.monotonic_ns(),
                message.sim_time.sec * NANOSECONDS_PER_SECOND + message.sim_time.nsec,
                message.real_time.sec * NANOSECONDS_PER_SECOND + message.real_time.nsec,
                message.iterations,
                int(message.paused),
                message.real_time_factor,
            )
        )

    node = Node()
    node.subscribe(WorldStatistics, f'/world/{arguments.world}/stats', record)
    with suppress(KeyboardInterrupt):
        threading.Event().wait()


if __name__ == '__main__':
    main()
