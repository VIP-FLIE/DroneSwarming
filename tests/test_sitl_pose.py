"""Verify selection and timestamp screening for Gazebo's world pose recorder."""

from __future__ import annotations

import io
import unittest

from sitl_pose import AircraftPose, read_aircraft_poses


def frame(nanoseconds: int, x_coordinate: str = '-12.3', model: str = 'x500_0') -> str:
    """Create one console Pose_V frame with other entities and omitted zero coordinates."""
    return f'''header {{
  stamp {{
    nsec: {nanoseconds}
  }}
}}
pose {{
  name: "ground_plane"
  id: 4
  position {{
    x: 255
    y: 277
  }}
}}
pose {{
  name: "{model}"
  id: 12
  position {{
    x: {x_coordinate}
    z: 0.125
  }}
}}
pose {{
  name: "rotor_0"
  id: 16
  position {{
    x: 1
  }}
}}

'''


class AircraftPoses(unittest.TestCase):
    """Ensure the scorer uses the exact model and real simulation stamps."""

    def test_exact_model_and_zero_defaults(self) -> None:
        source = io.StringIO(
            frame(10, model='external/x500_0') + frame(20) + frame(40, '-12.1')
        )
        self.assertEqual(
            list(read_aircraft_poses(source)),
            [AircraftPose(20, -12.3, 0.0, 0.125), AircraftPose(40, -12.1, 0.0, 0.125)],
        )

    def test_out_of_order_timestamp_is_rejected(self) -> None:
        with self.assertRaisesRegex(ValueError, 'timestamp did not advance'):
            list(read_aircraft_poses(io.StringIO(frame(40) + frame(20))))

    def test_nonfinite_position_is_rejected(self) -> None:
        with self.assertRaisesRegex(ValueError, 'nonfinite coordinates'):
            list(read_aircraft_poses(io.StringIO(frame(20, 'nan'))))


if __name__ == '__main__':
    unittest.main()
