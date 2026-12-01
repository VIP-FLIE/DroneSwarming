// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <chrono>
#include <cstddef>
#include <initializer_list>
#include <optional>
#include <geometry_msgs/msg/point.hpp>
#include <swarm_interfaces/action/execute_waypoint_mission.hpp>
#include <swarm_interfaces/action/navigate_to.hpp>
#include <swarm_interfaces/action/orbit_point.hpp>
#include <swarm_interfaces/msg/vehicle_state.hpp>

namespace mission_execution
{

/// Startup envelope for the resolved route and optional orbit.
struct MissionLimits
{
  double maximum_altitude_m{30.0};
  double maximum_distance_m{100.0};
  double maximum_orbit_radius_m{20.0};
  double maximum_orbit_speed_mps{3.0};
  double maximum_orbit_center_distance_m{100.0};
};

/// Rejects invalid startup bounds before registering any flight endpoints.
void validate_mission_limits(const MissionLimits & limits);

/// Checks the standalone Takeoff climb against the controller's hard limit.
bool is_standalone_takeoff_climb_valid(float altitude_m);
/// Checks the configured local envelope and timing bounds for a standalone orbit.
bool are_standalone_orbit_bounds_valid(
  const swarm_interfaces::action::OrbitPoint::Goal & goal, const MissionLimits & limits);

/// Effective per-item timeout and upper budget for normal mission stages.
struct MissionBudget
{
  float waypoint_timeout_sec;
  double total_sec;
};

/// Resolves relative navigation once using a captured geographic position and optional yaw.
swarm_interfaces::action::NavigateTo::Goal resolve_navigation(
  const swarm_interfaces::action::NavigateTo::Goal & goal,
  const swarm_interfaces::msg::VehicleState & start);
/// Compiles public mission input into fixed geographic destinations and clears offsets.
swarm_interfaces::action::ExecuteWaypointMission::Goal resolve_mission(
  const swarm_interfaces::action::ExecuteWaypointMission::Goal & goal,
  const swarm_interfaces::msg::VehicleState & start);
/// Validates all resolved stages before dispatch and returns the fixed vertical takeoff position.
swarm_interfaces::msg::GeographicPosition validate_mission(
  const swarm_interfaces::action::ExecuteWaypointMission::Goal & goal,
  const swarm_interfaces::msg::VehicleState & start, const MissionLimits & limits,
  bool orbit_enabled,
  const std::optional<swarm_interfaces::msg::GeographicPosition> & landing_position = std::nullopt);
/// Applies the zero waypoint timeout default and bounds takeoff, waypoint tracking, and overhead.
MissionBudget mission_budget(
  std::size_t waypoint_count, double waypoint_timeout_sec, double default_waypoint_timeout_sec,
  double overhead_sec, double maximum_budget_sec);
/// Adds normal stage allowances without exceeding the mission duration limit.
double checked_mission_duration(std::initializer_list<double> stages_sec, double maximum_sec);
/// Creates an absolute deadline only after validating its duration and clock representation.
std::chrono::steady_clock::time_point checked_deadline(
  std::chrono::steady_clock::time_point now, double duration_sec, double maximum_duration_sec);
/// Projects a geographic position into the current estimator frame for a local operation.
geometry_msgs::msg::Point local_position(
  const swarm_interfaces::msg::GeographicPosition & position,
  const swarm_interfaces::msg::VehicleState & state);
/// Projects and checks an orbit center against the backend's current local-origin limit.
geometry_msgs::msg::Point local_orbit_center(
  const swarm_interfaces::msg::GeographicPosition & position,
  const swarm_interfaces::msg::VehicleState & state, const MissionLimits & limits);

}  // namespace mission_execution
