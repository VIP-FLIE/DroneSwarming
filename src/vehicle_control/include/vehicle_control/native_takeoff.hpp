// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <cstdint>

#include "vehicle_control/px4_adapter.hpp"

namespace vehicle_control
{

enum class NativeTakeoffState : std::uint8_t {Waiting, SettledHold, AuthorityLost};

/// Checks whether fresh PX4 state supports selecting native Takeoff from the ground.
bool can_start_native_takeoff(const VehicleTelemetry & telemetry);

/// Evaluates one climb observation for continuing authority and settled native Hold.
NativeTakeoffState observe_native_takeoff(
  const VehicleTelemetry & telemetry, std::uint64_t connection_epoch,
  double starting_altitude_amsl_m, double requested_height_m, double height_tolerance_m,
  bool had_confirmed_arm, bool had_observed_hold);

}  // namespace vehicle_control
