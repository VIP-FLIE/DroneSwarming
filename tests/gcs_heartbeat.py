# Copyright 2026 DroneSwarming maintainers.
"""Provide ground-station presence for the headless PX4 loopback simulation."""

from pymavlink import mavutil


def main() -> None:
    """Reply to simulator heartbeats on the isolated ground-station UDP port."""
    connection = mavutil.mavlink_connection(
        'udpin:127.0.0.1:14550',
        source_system=255,
        source_component=190,
    )
    try:
        while True:
            heartbeat = connection.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
            if heartbeat is not None:
                connection.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GCS,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0,
                    0,
                    mavutil.mavlink.MAV_STATE_ACTIVE,
                )
    finally:
        connection.close()


if __name__ == '__main__':
    main()
