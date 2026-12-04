"""Parse timestamped aircraft poses from Gazebo Harmonic's Pose_V console output."""

from __future__ import annotations

import math
import re
from collections.abc import Iterable, Iterator
from dataclasses import dataclass

MODEL_NAME = 'x500_0'
NANOSEC_PER_SEC = 1_000_000_000
STAMP_PATTERN = re.compile(r'^header \{\n  stamp \{\n(.*?)^  \}\n', re.MULTILINE | re.DOTALL)
MODEL_PATTERN = re.compile(
    rf'^pose \{{\n  name: "{MODEL_NAME}"\n  id: \d+\n  position \{{\n(.*?)^  \}}\n',
    re.MULTILINE | re.DOTALL,
)


@dataclass(frozen=True)
class AircraftPose:
    """One independent model position with Gazebo's simulation timestamp."""

    time_ns: int
    east_m: float
    north_m: float
    up_m: float


def read_aircraft_poses(lines: Iterable[str]) -> Iterator[AircraftPose]:
    """Return x500_0 positions from complete Pose_V frames with advancing timestamps."""
    frame_lines: list[str] = []
    previous_stamp_ns = -1
    for line in lines:
        if line.strip():
            frame_lines.append(line)
            continue
        if not frame_lines:
            continue
        pose = parse_aircraft_frame(''.join(frame_lines))
        frame_lines.clear()
        if pose is not None:
            if pose.time_ns <= previous_stamp_ns:
                raise ValueError('Gazebo aircraft pose timestamp did not advance')
            previous_stamp_ns = pose.time_ns
            yield pose


def parse_aircraft_frame(frame: str) -> AircraftPose | None:
    """Read the stamped model position with protobuf default zeros for omitted fields."""
    stamps = STAMP_PATTERN.search(frame)
    models = list(MODEL_PATTERN.finditer(frame))
    if not models:
        return None
    if stamps is None or len(models) != 1:
        raise ValueError('Expected one timestamped x500_0 model position per Pose_V frame')
    timestamp = dict(re.findall(r'^    (sec|nsec): (\d+)\n', stamps[1], re.MULTILINE))
    seconds = int(timestamp.get('sec', '0'))
    nanoseconds = int(timestamp.get('nsec', '0'))
    if nanoseconds >= NANOSEC_PER_SEC:
        raise ValueError('Gazebo pose timestamp has an invalid nanosecond field')
    coordinates = dict(re.findall(r'^    ([xyz]): (\S+)\n', models[0][1], re.MULTILINE))
    east_m, north_m, up_m = (float(coordinates.get(axis, '0')) for axis in ('x', 'y', 'z'))
    if not all(math.isfinite(value) for value in (east_m, north_m, up_m)):
        raise ValueError('Gazebo aircraft pose contains nonfinite coordinates')
    return AircraftPose(seconds * NANOSEC_PER_SEC + nanoseconds, east_m, north_m, up_m)
