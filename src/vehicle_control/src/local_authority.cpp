// Copyright 2026 DroneSwarming maintainers.
#include "vehicle_control/local_authority.hpp"

#include <px4_msgs/msg/vehicle_status.hpp>

namespace vehicle_control
{
namespace
{
constexpr std::uint8_t orbit_mode = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_ORBIT;

/// Checks the mode expected in the current phase against the observed PX4 state.
bool has_expected_mode(const LocalAuthority & state, const VehicleTelemetry & telemetry)
{
  switch (state.phase) {
    case LocalPhase::Pending:
    case LocalPhase::Prestream:
    case LocalPhase::Entering:
      return telemetry.navigation_state == state.entry_mode;
    case LocalPhase::OffboardHandoff:
      return telemetry.navigation_state == state.entry_mode || telemetry.offboard;
    case LocalPhase::Motion:
    case LocalPhase::Hold:
      return telemetry.offboard;
    case LocalPhase::OrbitHandoff:
      return telemetry.offboard || telemetry.navigation_state == orbit_mode;
    case LocalPhase::NativeOrbit:
      return telemetry.navigation_state == orbit_mode;
    case LocalPhase::Revoked:
      return false;
  }
  return false;
}

}  // namespace

LocalPhase evaluate_local_authority(
  const LocalAuthority & state, const VehicleTelemetry & telemetry, const bool is_supervised,
  const std::chrono::steady_clock::time_point now)
{
  const bool is_prestream = state.phase == LocalPhase::Prestream ||
    state.phase == LocalPhase::Entering || state.phase == LocalPhase::OffboardHandoff;
  if (!is_supervised || !has_expected_mode(state, telemetry) ||
    !telemetry.position_valid || !telemetry.status_valid || !telemetry.land_state_valid ||
    telemetry.failsafe || telemetry.in_transition_mode ||
    (state.requires_armed && !telemetry.armed) ||
    (state.starts_disarmed && telemetry.armed && (state.phase == LocalPhase::Pending || is_prestream)) ||
    (state.requires_airborne && telemetry.landed) ||
    (state.requires_velocity && !telemetry.velocity_valid) ||
    telemetry.connection_epoch != state.connection_epoch ||
    telemetry.local_frame_revision != state.frame_revision ||
    (state.heading_revision &&
    (!telemetry.yaw_valid || telemetry.heading_revision != *state.heading_revision)) ||
    now >= state.operation_deadline || (is_prestream && now >= state.prestream_deadline))
  {
    return LocalPhase::Revoked;
  }
  if (state.phase == LocalPhase::OffboardHandoff && telemetry.offboard) {
    return LocalPhase::Motion;
  }
  if (state.phase == LocalPhase::OrbitHandoff && telemetry.navigation_state == orbit_mode) {
    return LocalPhase::NativeOrbit;
  }
  return state.phase;
}

}  // namespace vehicle_control
