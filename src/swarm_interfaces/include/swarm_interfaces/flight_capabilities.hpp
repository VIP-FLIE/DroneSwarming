// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <cmath>
#include <stdexcept>
#include <string>
#include <string_view>

namespace swarm_interfaces
{

inline constexpr char native_takeoff_height_parameter[] = "native_takeoff_altitude_m";
inline constexpr double maximum_takeoff_height_m = 120.0;
inline constexpr double takeoff_height_parameter_tolerance_m = 1.0e-4;

/// Compares altitude requests and PX4's float parameter within conversion tolerance.
inline bool takeoff_heights_match(const double configured_m, const double requested_m)
{
  return std::isfinite(configured_m) && std::isfinite(requested_m) &&
    configured_m > 0.0 && requested_m > 0.0 &&
    std::abs(configured_m - requested_m) <= takeoff_height_parameter_tolerance_m;
}

inline constexpr char native_flight_profile[] = "native";
inline constexpr char offboard_simulation_flight_profile[] = "offboard_simulation";

/// Startup selection shared by the public and internal flight action servers.
struct FlightCapabilities
{
  bool enabled{false};
  bool permits_simulation_operations{false};
  double native_takeoff_altitude_m{0.0};

  /// Validates the deployment profile, including when flight commands are disabled.
  static FlightCapabilities from_profile(
    bool enabled, std::string_view profile, double commissioned_height_m = 0.0)
  {
    if (!std::isfinite(commissioned_height_m) || commissioned_height_m < 0.0 ||
      commissioned_height_m > maximum_takeoff_height_m)
    {
      throw std::invalid_argument("native_takeoff_altitude_m must be between 0 and 120 meters");
    }
    if (profile == native_flight_profile) {
      return {enabled, false, commissioned_height_m};
    }
    if (profile == offboard_simulation_flight_profile) {
      if (commissioned_height_m != 0.0) {
        throw std::invalid_argument("native_takeoff_altitude_m applies only to the native profile");
      }
      return {enabled, true, 0.0};
    }
    throw std::invalid_argument("unknown flight_capability_profile: " + std::string(profile));
  }

  /// Indicates that the selected native configuration has a standalone takeoff height.
  bool uses_native_takeoff() const noexcept
  {
    return native_takeoff_altitude_m > 0.0;
  }

  /// Validates the requested standalone height against the selected flight capability.
  bool allows_takeoff(const double height_m) const noexcept
  {
    return enabled && std::isfinite(height_m) && height_m > 0.0 &&
      height_m <= maximum_takeoff_height_m &&
      (permits_simulation_operations || takeoff_heights_match(native_takeoff_altitude_m, height_m));
  }

  /// Returns whether the master switch and profile admit the operation.
  bool allows(bool requires_simulation_profile) const noexcept
  {
    return enabled && (!requires_simulation_profile || permits_simulation_operations);
  }
};

}  // namespace swarm_interfaces
