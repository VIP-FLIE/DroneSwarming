// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <chrono>
#include <cstdint>
#include <optional>

#include "vehicle_control/px4_adapter.hpp"

namespace vehicle_control
{

enum class LocalPhase : std::uint8_t
{
  Pending,
  Prestream,
  Entering,
  OffboardHandoff,
  Motion,
  OrbitHandoff,
  NativeOrbit,
  Hold,
  Revoked
};

struct LocalAuthority
{
  LocalPhase phase{LocalPhase::Pending};
  std::uint8_t entry_mode{0};
  std::uint64_t connection_epoch{0};
  std::uint64_t frame_revision{0};
  std::optional<std::uint64_t> heading_revision;
  std::chrono::steady_clock::time_point operation_deadline{};
  std::chrono::steady_clock::time_point prestream_deadline{};
  bool requires_armed{true};
  bool requires_airborne{true};
  bool requires_velocity{false};
  bool starts_disarmed{false};
};

/// Returns the next authority phase from one current observation and supervision decision.
LocalPhase evaluate_local_authority(
  const LocalAuthority & state, const VehicleTelemetry & telemetry, bool is_supervised,
  std::chrono::steady_clock::time_point now);

}  // namespace vehicle_control
