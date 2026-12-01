// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <cstdint>
#include <optional>

#include "vehicle_control/coordinates.hpp"

namespace vehicle_control
{

/// Progress measured from fresh positions while the vehicle is in the orbit annulus.
struct OrbitProgressSample
{
  bool in_orbit_band{false};
  bool is_discontinuous{false};
  double radial_error_m{0.0};
  double altitude_error_m{0.0};
  double elapsed_sec{0.0};
  double displacement_m{0.0};
  double maximum_displacement_m{0.0};
  double angular_step_rad{0.0};
  double completed_revolutions{0.0};
};

/// Unwraps signed angular travel around a fixed local ENU center.
class OrbitProgress
{
public:
  /// Sets the orbit geometry and the maximum plausible speed for measured travel.
  OrbitProgress(
    Position center_enu, double radius_m, bool clockwise,
    double radial_tolerance_m, double altitude_tolerance_m, double maximum_speed_mps);

  /// Measures travel from a new estimator sample in the same local reference and epoch.
  /// An unknown sample time breaks continuity. Duplicate and older samples are ignored.
  std::optional<OrbitProgressSample> update(
    const Position & position_enu, std::uint64_t sample_timestamp_us) noexcept;

private:
  Position center_enu_;
  double radius_m_;
  double direction_sign_;
  double radial_tolerance_m_;
  double altitude_tolerance_m_;
  double maximum_speed_mps_;
  double accumulated_angle_rad_{0.0};
  std::uint64_t last_timestamp_us_{0};
  std::optional<Position> previous_position_enu_;
  double previous_angle_rad_{0.0};
};

}  // namespace vehicle_control
