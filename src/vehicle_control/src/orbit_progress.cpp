// Copyright 2026 DroneSwarming maintainers.
#include "vehicle_control/orbit_progress.hpp"

#include <algorithm>
#include <cmath>

namespace vehicle_control
{
namespace
{

constexpr double two_pi = 6.28318530717958647692;
constexpr double maximum_sample_angle_rad = two_pi / 4.0;
constexpr std::uint64_t maximum_sample_gap_us = 250'000;
constexpr double seconds_per_microsecond = 1.0e-6;
// Provisional continuity allowance for the simulation profile pending estimator qualification.
constexpr double displacement_allowance_m = 0.10;

}

OrbitProgress::OrbitProgress(
  Position center_enu, const double radius_m, const bool clockwise,
  const double radial_tolerance_m, const double altitude_tolerance_m,
  const double maximum_speed_mps)
: center_enu_(center_enu), radius_m_(radius_m), direction_sign_(clockwise ? -1.0 : 1.0),
  radial_tolerance_m_(radial_tolerance_m), altitude_tolerance_m_(altitude_tolerance_m),
  maximum_speed_mps_(maximum_speed_mps)
{
}

std::optional<OrbitProgressSample> OrbitProgress::update(
  const Position & position_enu, const std::uint64_t sample_timestamp_us) noexcept
{
  if (sample_timestamp_us == 0U) {
    previous_position_enu_.reset();
    return std::nullopt;
  }
  if (sample_timestamp_us <= last_timestamp_us_) {
    return std::nullopt;
  }
  const std::uint64_t elapsed_us = sample_timestamp_us - last_timestamp_us_;
  last_timestamp_us_ = sample_timestamp_us;

  OrbitProgressSample sample{};
  sample.completed_revolutions = std::max(0.0, accumulated_angle_rad_ / two_pi);
  const double east_offset = position_enu[0] - center_enu_[0];
  const double north_offset = position_enu[1] - center_enu_[1];
  const double radius = std::hypot(east_offset, north_offset);
  sample.radial_error_m = std::abs(radius - radius_m_);
  sample.altitude_error_m = std::abs(position_enu[2] - center_enu_[2]);
  sample.in_orbit_band = radius > 0.0 && sample.radial_error_m <= radial_tolerance_m_ &&
    sample.altitude_error_m <= altitude_tolerance_m_;
  if (!sample.in_orbit_band) {
    previous_position_enu_.reset();
    return sample;
  }

  const double angle_rad = std::atan2(north_offset, east_offset);
  if (previous_position_enu_ && elapsed_us <= maximum_sample_gap_us) {
    const double raw_angle_delta = angle_rad - previous_angle_rad_;
    const double wrapped_angle_delta = std::atan2(
      std::sin(raw_angle_delta), std::cos(raw_angle_delta));
    sample.elapsed_sec = static_cast<double>(elapsed_us) * seconds_per_microsecond;
    sample.displacement_m = distance(position_enu, *previous_position_enu_);
    sample.maximum_displacement_m = maximum_speed_mps_ * sample.elapsed_sec +
      displacement_allowance_m;
    if (sample.displacement_m > sample.maximum_displacement_m ||
      std::abs(wrapped_angle_delta) > maximum_sample_angle_rad)
    {
      sample.is_discontinuous = true;
      previous_position_enu_.reset();
      return sample;
    }
    sample.angular_step_rad = direction_sign_ * wrapped_angle_delta;
    accumulated_angle_rad_ += sample.angular_step_rad;
    sample.completed_revolutions = std::max(0.0, accumulated_angle_rad_ / two_pi);
  }
  previous_angle_rad_ = angle_rad;
  previous_position_enu_ = position_enu;
  return sample;
}

}  // namespace vehicle_control
