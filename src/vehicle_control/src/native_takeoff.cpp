// Copyright 2026 DroneSwarming maintainers.
#include "vehicle_control/native_takeoff.hpp"

#include <cmath>

#include <px4_msgs/msg/vehicle_status.hpp>

namespace vehicle_control
{
namespace
{
using VehicleStatus = px4_msgs::msg::VehicleStatus;

constexpr double maximum_settled_speed_mps = 0.3;

/// Requires a known rotary-wing flight state and one valid fused geographic observation.
bool has_takeoff_state(const VehicleTelemetry & telemetry)
{
  return telemetry.connection_epoch != 0U && telemetry.status_valid &&
    telemetry.land_state_valid && telemetry.position_valid && telemetry.geographic_position &&
    telemetry.vehicle_type == VehicleStatus::VEHICLE_TYPE_ROTARY_WING &&
    !telemetry.failsafe && !telemetry.in_transition_mode;
}

}  // namespace

bool can_start_native_takeoff(const VehicleTelemetry & telemetry)
{
  return has_takeoff_state(telemetry) && telemetry.preflight_checks_pass &&
    !telemetry.armed && telemetry.landed && !telemetry.offboard;
}

NativeTakeoffState observe_native_takeoff(
  const VehicleTelemetry & telemetry, const std::uint64_t connection_epoch,
  const double starting_altitude_amsl_m, const double requested_height_m,
  const double height_tolerance_m, const bool had_confirmed_arm, const bool had_observed_hold)
{
  const bool is_hold = telemetry.navigation_state == VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
  const bool is_takeoff = telemetry.navigation_state == VehicleStatus::NAVIGATION_STATE_AUTO_TAKEOFF;
  if (!has_takeoff_state(telemetry) || telemetry.offboard ||
    telemetry.connection_epoch != connection_epoch ||
    (!is_takeoff && !is_hold) || (had_observed_hold && !is_hold) ||
    (had_confirmed_arm && !telemetry.armed))
  {
    return NativeTakeoffState::AuthorityLost;
  }
  if (!is_hold || !telemetry.armed || telemetry.landed || !telemetry.velocity_valid) {
    return NativeTakeoffState::Waiting;
  }
  const double climbed_m = telemetry.geographic_position->altitude_amsl_m - starting_altitude_amsl_m;
  return std::abs(climbed_m - requested_height_m) <= height_tolerance_m &&
    std::hypot(telemetry.velocity_enu[0], telemetry.velocity_enu[1]) <= maximum_settled_speed_mps &&
    std::abs(telemetry.velocity_enu[2]) <= maximum_settled_speed_mps ?
    NativeTakeoffState::SettledHold : NativeTakeoffState::Waiting;
}

}  // namespace vehicle_control
