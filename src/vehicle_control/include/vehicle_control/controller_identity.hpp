// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <cstdint>
#include <vector>

namespace vehicle_control
{

enum class ControllerIdentity : std::uint8_t
{
  Unknown,
  Verified,
  Conflict
};

/// Classifies the autopilot system and component reported by the configured DDS topic.
constexpr ControllerIdentity classify_px4_status_identity(
  const std::uint8_t expected_system_id, const std::uint8_t observed_system_id,
  const std::uint8_t observed_component_id) noexcept
{
  constexpr std::uint8_t primary_autopilot_component_id = 1U;
  if (observed_system_id == 0U || observed_component_id == 0U) {
    return ControllerIdentity::Unknown;
  }
  return observed_system_id == expected_system_id &&
         observed_component_id == primary_autopilot_component_id ?
         ControllerIdentity::Verified : ControllerIdentity::Conflict;
}

/// Requires exactly one live autopilot on the commissioned MAVLink connection.
inline bool has_expected_mavlink_autopilot(
  const std::uint8_t expected_system_id, const std::vector<std::uint32_t> & connected_system_ids)
{
  return connected_system_ids.size() == 1U && connected_system_ids.front() == expected_system_id;
}

}  // namespace vehicle_control
