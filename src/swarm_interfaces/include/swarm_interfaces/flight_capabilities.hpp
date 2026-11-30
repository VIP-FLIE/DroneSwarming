// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <stdexcept>
#include <string>
#include <string_view>

namespace swarm_interfaces
{

inline constexpr char native_flight_profile[] = "native";
inline constexpr char offboard_simulation_flight_profile[] = "offboard_simulation";

/// Startup selection shared by the public and internal flight action servers.
struct FlightCapabilities
{
  bool enabled{false};
  bool permits_simulation_operations{false};

  /// Validates the deployment profile, including when flight commands are disabled.
  static FlightCapabilities from_profile(bool enabled, std::string_view profile)
  {
    if (profile == native_flight_profile) {
      return {enabled, false};
    }
    if (profile == offboard_simulation_flight_profile) {
      return {enabled, true};
    }
    throw std::invalid_argument("unknown flight_capability_profile: " + std::string(profile));
  }

  /// Returns whether the master switch and profile admit the operation.
  bool allows(bool requires_simulation_profile) const noexcept
  {
    return enabled && (!requires_simulation_profile || permits_simulation_operations);
  }
};

}  // namespace swarm_interfaces
