// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <swarm_interfaces/msg/trajectory_point.hpp>

#include "vehicle_control/coordinates.hpp"

namespace vehicle_control
{

/// Interpolated ENU position and yaw at one trajectory time.
struct TrajectorySample
{
  Position position_enu{};
  double yaw_enu_rad{0.0};
};

enum class TrajectoryState
{
  Tracking,
  Complete,
  MissedCheckpoint,
  ExcessiveError,
  ObservationGap
};

struct TrajectoryObservation
{
  Position position_enu;
  double elapsed_sec;
  std::uint64_t sample_timestamp_us;
  bool yaw_and_velocity_settled;
};

struct TrajectoryProgress
{
  std::size_t checkpoints_visited{0U};
  std::uint64_t last_sample_timestamp_us{0U};
  std::optional<std::uint64_t> excessive_error_since_us;
  std::optional<std::uint64_t> stable_since_us;
  TrajectoryState state{TrajectoryState::Tracking};
};

/// Checks trajectory timing, bounds, speed, acceleration, and requested yaw rate.
bool validate_trajectory(
  const std::vector<swarm_interfaces::msg::TrajectoryPoint> & points,
  bool control_yaw, std::string & failure_message);

/// Interpolates position and shortest-path yaw at elapsed seconds.
TrajectorySample interpolate_trajectory(
  const std::vector<swarm_interfaces::msg::TrajectoryPoint> & points,
  double elapsed_sec);

/// Proposes the next measured progress from one valid, same-frame estimator observation.
TrajectoryProgress advance_trajectory(
  const std::vector<swarm_interfaces::msg::TrajectoryPoint> & points,
  double position_tolerance_m, const TrajectoryObservation & observation, TrajectoryProgress progress);

}  // namespace vehicle_control
