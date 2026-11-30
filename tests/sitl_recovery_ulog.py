# Copyright 2026 DroneSwarming maintainers.
"""Verify the firmware cause of an isolated SITL failsafe landing."""

import argparse
import json
from pathlib import Path

from pyulog import ULog

ARMED = 2
MISSION = 3
LAND = 18
CASES = {
    'RECOVERY-03': ('gcs_connection_lost', 1),
    'RECOVERY-04': ('battery_warning', 2),
    'RECOVERY-05': ('geofence_breached', 1),
    'RECOVERY-06': ('manual_control_signal_lost', 1),
}


def verify_ulog(log: ULog, flag: str, threshold: int) -> dict[str, int | str]:
    """Require airborne Mission, the specific fault flag, and an armed failsafe Land transition."""
    status = log.get_dataset('vehicle_status').data
    flags = log.get_dataset('failsafe_flags').data
    armed_mission = status['timestamp'][
        (status['arming_state'] == ARMED) & (status['nav_state'] == MISSION)
    ]
    if not len(armed_mission):
        raise ValueError('ULog contains no armed Mission mode')
    fault = flags['timestamp'][
        (flags['timestamp'] >= armed_mission[0]) & (flags[flag] >= threshold)
    ]
    if not len(fault):
        raise ValueError(f'ULog contains no {flag} fault after armed Mission')
    starting_state = flags[flag][
        (flags['timestamp'] >= armed_mission[0]) & (flags['timestamp'] < fault[0])
    ]
    if not len(starting_state) or any(starting_state >= threshold):
        raise ValueError(
            f'ULog contains no fault-free {flag} interval in armed Mission'
        )
    landing = status['timestamp'][
        (status['timestamp'] >= fault[0])
        & (status['arming_state'] == ARMED)
        & (status['nav_state'] == LAND)
        & (status['failsafe'] != 0)
    ]
    if not len(landing):
        raise ValueError(f'ULog contains no armed failsafe Land after {flag}')
    return {
        'initial_armed_mission_us': int(armed_mission[0]),
        'fault': flag,
        'fault_us': int(fault[0]),
        'armed_failsafe_land_us': int(landing[0]),
    }


def main() -> None:
    """Read the recovered ULog after PX4 has exited."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case_id', choices=CASES)
    parser.add_argument('directory', type=Path)
    arguments = parser.parse_args()
    logs = list(arguments.directory.rglob('*.ulg'))
    if len(logs) != 1:
        parser.error(f'expected a single PX4 ULog, found {len(logs)}')
    print(
        json.dumps(verify_ulog(ULog(str(logs[0])), *CASES[arguments.case_id]), indent=2)
    )


if __name__ == '__main__':
    main()
