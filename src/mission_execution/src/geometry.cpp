// Copyright 2026 DroneSwarming maintainers.
#include "mission_execution/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <swarm_geometry/geography.hpp>

namespace mission_execution
{
namespace
{
constexpr std::size_t maximum_waypoints = 256;
constexpr double hard_maximum_distance_m = 1000.0;
constexpr double hard_maximum_altitude_m = 120.0;
constexpr float maximum_position_tolerance_m = 10.0F;
constexpr double minimum_orbit_radius_m = 1.0;
constexpr double hard_maximum_orbit_speed_mps = 10.0;
constexpr double maximum_orbit_acceleration_mps2 = 2.0;
constexpr double maximum_orbit_timeout_sec = 3600.0;
constexpr double maximum_waypoint_timeout_sec = 600.0;
constexpr double full_turn_rad = 6.283185307179586;

/// Rejects a startup limit outside the supported physical envelope.
void validate_limit(const double value, const double hard_maximum, const std::string & name)
{
  if (!(value > 0.0 && value <= hard_maximum)) {
    throw std::invalid_argument(name + " must be positive and at most " + std::to_string(hard_maximum));
  }
}

/// Validates one stage's geographic coordinates and returns its displacement from launch.
swarm_geometry::Position route_offset(
  const swarm_interfaces::msg::GeographicPosition & position,
  const swarm_geometry::GlobalPosition & launch, const std::string & stage)
{
  const std::optional<swarm_geometry::Position> offset = swarm_geometry::global_to_enu(
    swarm_geometry::from_message(position), launch);
  if (!offset) {
    throw std::invalid_argument(stage + " requires valid WGS84 coordinates and AMSL altitude");
  }
  return *offset;
}

/// Bounds a stage in the launch-centered envelope, including a flown circle's swept radius.
void validate_route_offset(
  const swarm_geometry::Position & offset, const MissionLimits & limits,
  const std::string & stage, const bool requires_climb, const double radius_m = 0.0)
{
  if (std::hypot(offset[0], offset[1]) + radius_m >
    limits.maximum_distance_m + swarm_geometry::projection_tolerance_m)
  {
    throw std::invalid_argument(
      stage + " exceeds the " + std::to_string(limits.maximum_distance_m) +
      " m horizontal limit from mission start");
  }
  if (requires_climb && offset[2] <= 0.0) {
    throw std::invalid_argument(stage + " altitude must be above mission start");
  }
  if (std::abs(offset[2]) > limits.maximum_altitude_m + swarm_geometry::projection_tolerance_m) {
    throw std::invalid_argument(
      stage + " exceeds the " + std::to_string(limits.maximum_altitude_m) +
      " m vertical limit from mission start");
  }
}

/// Checks the planned orbit against backend limits before a native prefix can start.
void validate_orbit(
  const swarm_interfaces::action::ExecuteWaypointMission::Goal & goal,
  const swarm_interfaces::msg::VehicleState & start, const MissionLimits & limits,
  const swarm_geometry::GlobalPosition & launch)
{
  const double radius_m = static_cast<double>(goal.orbit_radius_m);
  const double speed_mps = static_cast<double>(goal.orbit_tangential_speed_mps);
  const double revolutions = static_cast<double>(goal.orbit_revolutions);
  const double timeout_sec = static_cast<double>(goal.orbit_timeout_sec);
  if (!(radius_m >= minimum_orbit_radius_m && radius_m <= limits.maximum_orbit_radius_m)) {
    throw std::invalid_argument(
      "Orbit radius must be at least 1 m and at most " +
      std::to_string(limits.maximum_orbit_radius_m) + " m");
  }
  validate_limit(speed_mps, limits.maximum_orbit_speed_mps, "Orbit speed (m/s)");
  if (speed_mps * speed_mps / radius_m >= maximum_orbit_acceleration_mps2) {
    throw std::invalid_argument("Orbit acceleration must be below 2 m/s^2");
  }
  validate_limit(timeout_sec, maximum_orbit_timeout_sec, "Orbit timeout (s)");
  if (!std::isfinite(revolutions) || revolutions <= 0.0) {
    throw std::invalid_argument("Orbit revolutions must be finite and positive");
  }
  if (full_turn_rad * radius_m * revolutions / speed_mps > timeout_sec) {
    throw std::invalid_argument("Orbit timeout (s) is shorter than the nominal revolution duration");
  }
  validate_route_offset(
    route_offset(goal.orbit_center_geographic, launch, "Orbit center"), limits,
    "Orbit sweep", true, radius_m);
  local_orbit_center(goal.orbit_center_geographic, start, limits);
}

/// Resolves one relative offset using the same command-start anchor for every point.
swarm_interfaces::msg::GeographicPosition resolve_offset(
  const geometry_msgs::msg::Point & point, const std::string & frame,
  const swarm_interfaces::msg::VehicleState & start, const std::string_view stage)
{
  if (!start.global_position_valid) {
    throw std::invalid_argument(std::string(stage) + " requires valid geographic position");
  }
  swarm_geometry::Position offset{point.x, point.y, point.z};
  if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z) ||
    std::hypot(point.x, point.y) > hard_maximum_distance_m ||
    std::abs(point.z) > hard_maximum_altitude_m)
  {
    throw std::invalid_argument(
      std::string(stage) + " exceeds the 1000 m horizontal or 120 m vertical bound");
  }
  if (frame == "relative_body") {
    if (!start.yaw_valid || !std::isfinite(start.yaw_rad)) {
      throw std::invalid_argument(std::string(stage) + " requires valid command-start yaw in relative_body");
    }
    offset = swarm_geometry::body_to_enu(offset, static_cast<double>(start.yaw_rad));
  } else if (!frame.empty() && frame != "relative_enu") {
    throw std::invalid_argument("Unsupported relative coordinate frame");
  }
  const std::optional<swarm_geometry::GlobalPosition> global = swarm_geometry::enu_to_global(
    offset, start.geographic_position.latitude_deg, start.geographic_position.longitude_deg,
    start.geographic_position.altitude_amsl_m);
  if (!global) {
    throw std::invalid_argument(std::string(stage) + " has an invalid destination or geographic anchor");
  }
  return swarm_geometry::to_message(*global);
}
}  // namespace

bool is_standalone_takeoff_climb_valid(const float altitude_m)
{
  return altitude_m > 0.0F && static_cast<double>(altitude_m) <= hard_maximum_altitude_m;
}

bool are_standalone_orbit_bounds_valid(
  const swarm_interfaces::action::OrbitPoint::Goal & goal, const MissionLimits & limits)
{
  const double radius_m = static_cast<double>(goal.radius_m);
  const double speed_mps = static_cast<double>(goal.tangential_speed_mps);
  return radius_m >= minimum_orbit_radius_m && radius_m <= limits.maximum_orbit_radius_m &&
         speed_mps > 0.0 && speed_mps <= limits.maximum_orbit_speed_mps &&
         speed_mps * speed_mps / radius_m < maximum_orbit_acceleration_mps2 &&
         std::hypot(goal.center_position.x, goal.center_position.y) <=
         limits.maximum_orbit_center_distance_m &&
         goal.timeout_sec > 0.0F && static_cast<double>(goal.timeout_sec) <= maximum_orbit_timeout_sec;
}

swarm_interfaces::action::NavigateTo::Goal resolve_navigation(
  const swarm_interfaces::action::NavigateTo::Goal & goal,
  const swarm_interfaces::msg::VehicleState & start)
{
  if (goal.frame_id == "wgs84" && !start.global_position_valid) {
    throw std::invalid_argument("Geographic navigation requires valid geographic vehicle position");
  }
  swarm_interfaces::action::NavigateTo::Goal resolved = goal;
  if (goal.frame_id == "relative_enu" || goal.frame_id == "relative_body") {
    resolved.geographic_target = resolve_offset(
      goal.target_position, goal.frame_id, start, "Relative navigation target");
    if (goal.look_at_target) {
      resolved.look_at_geographic_position = resolve_offset(
        goal.look_at_position, goal.frame_id, start, "Relative navigation look-at target");
    }
    resolved.frame_id = "wgs84";
    resolved.target_position = geometry_msgs::msg::Point();
    resolved.look_at_position = geometry_msgs::msg::Point();
  }
  return resolved;
}

swarm_interfaces::action::ExecuteWaypointMission::Goal resolve_mission(
  const swarm_interfaces::action::ExecuteWaypointMission::Goal & goal,
  const swarm_interfaces::msg::VehicleState & start)
{
  swarm_interfaces::action::ExecuteWaypointMission::Goal resolved = goal;
  if (!start.global_position_valid) {
    throw std::invalid_argument("Mission requires valid geographic position");
  }
  if (goal.waypoint_positions.size() > maximum_waypoints ||
    goal.waypoint_offsets.size() > maximum_waypoints)
  {
    throw std::invalid_argument("Mission exceeds the limit of 256 waypoints");
  }
  if (goal.frame_id == "wgs84") {
    if (!goal.waypoint_offsets.empty()) {
      throw std::invalid_argument("wgs84 missions do not accept relative waypoint offsets");
    }
    return resolved;
  }
  if (!goal.waypoint_positions.empty()) {
    throw std::invalid_argument("Relative missions do not accept geographic waypoints");
  }
  if (!goal.frame_id.empty() && goal.frame_id != "relative_enu" && goal.frame_id != "relative_body") {
    throw std::invalid_argument("Unsupported mission coordinate frame");
  }
  for (const geometry_msgs::msg::Point & point : goal.waypoint_offsets) {
    resolved.waypoint_positions.push_back(resolve_offset(point, goal.frame_id, start, "Waypoint offset"));
  }
  if (goal.look_at_point_of_interest) {
    resolved.look_at_geographic_position = resolve_offset(
      goal.look_at_offset, goal.frame_id, start, "Point of interest offset");
  }
  if (goal.orbit_after_waypoints) {
    resolved.orbit_center_geographic = resolve_offset(
      goal.orbit_center_offset, goal.frame_id, start, "Orbit center offset");
  }
  resolved.frame_id = "wgs84";
  resolved.waypoint_offsets.clear();
  resolved.look_at_offset = geometry_msgs::msg::Point();
  resolved.orbit_center_offset = geometry_msgs::msg::Point();
  return resolved;
}

void validate_mission_limits(const MissionLimits & limits)
{
  validate_limit(limits.maximum_altitude_m, hard_maximum_altitude_m, "Mission altitude limit (m)");
  validate_limit(limits.maximum_distance_m, hard_maximum_distance_m, "Mission horizontal limit (m)");
  validate_limit(limits.maximum_orbit_radius_m, hard_maximum_distance_m, "Orbit radius limit (m)");
  if (limits.maximum_orbit_radius_m < minimum_orbit_radius_m) {
    throw std::invalid_argument("Orbit radius limit must be at least 1 m");
  }
  validate_limit(limits.maximum_orbit_speed_mps, hard_maximum_orbit_speed_mps, "Orbit speed limit (m/s)");
  validate_limit(
    limits.maximum_orbit_center_distance_m, hard_maximum_distance_m, "Orbit local-origin limit (m)");
}

swarm_interfaces::msg::GeographicPosition validate_mission(
  const swarm_interfaces::action::ExecuteWaypointMission::Goal & goal,
  const swarm_interfaces::msg::VehicleState & start, const MissionLimits & limits,
  const bool orbit_enabled,
  const std::optional<swarm_interfaces::msg::GeographicPosition> & landing_position)
{
  validate_mission_limits(limits);
  const swarm_geometry::GlobalPosition launch = swarm_geometry::from_message(start.geographic_position);
  if (!start.global_position_valid || !swarm_geometry::is_valid(launch) ||
    goal.frame_id != "wgs84" || !goal.waypoint_offsets.empty())
  {
    throw std::invalid_argument("Preflight requires a captured geographic start and a resolved WGS84 route");
  }
  if (goal.waypoint_positions.size() > maximum_waypoints) {
    throw std::invalid_argument("Mission exceeds the limit of 256 waypoints");
  }
  const double climb_m = static_cast<double>(goal.takeoff_altitude_m);
  validate_limit(climb_m, limits.maximum_altitude_m, "Takeoff climb (m)");
  swarm_geometry::GlobalPosition takeoff = launch;
  takeoff.altitude_amsl_m += climb_m;
  if (!swarm_geometry::is_valid(takeoff) || takeoff.altitude_amsl_m <= launch.altitude_amsl_m) {
    throw std::invalid_argument("Takeoff climb must increase AMSL altitude within its numeric range");
  }
  if (!(goal.position_tolerance_m >= 0.0F &&
    goal.position_tolerance_m <= maximum_position_tolerance_m))
  {
    throw std::invalid_argument("Waypoint position tolerance must be between 0 and 10 m");
  }
  std::size_t waypoint_number = 0;
  for (const swarm_interfaces::msg::GeographicPosition & position : goal.waypoint_positions) {
    const std::string stage = "Waypoint " + std::to_string(++waypoint_number);
    validate_route_offset(route_offset(position, launch, stage), limits, stage, true);
  }
  if (goal.look_at_point_of_interest) {
    if (goal.waypoint_positions.empty()) {
      throw std::invalid_argument("Point of interest requires at least one waypoint");
    }
    validate_route_offset(
      route_offset(goal.look_at_geographic_position, launch, "Point of interest"), limits,
      "Point of interest", false);
  }
  if (goal.orbit_after_waypoints) {
    if (!orbit_enabled) {
      throw std::invalid_argument("Orbit stage is disabled by the flight capability profile");
    }
    validate_orbit(goal, start, limits, launch);
  }
  if (landing_position) {
    if (!goal.land_after_waypoints || goal.orbit_after_waypoints) {
      throw std::invalid_argument("Explicit landing position requires embedded native landing");
    }
    validate_route_offset(
      route_offset(*landing_position, launch, "Landing"), limits, "Landing", false);
  } else if (goal.land_after_waypoints && !goal.orbit_after_waypoints && goal.waypoint_positions.empty()) {
    throw std::invalid_argument("Legacy native landing requires a final waypoint");
  }
  return swarm_geometry::to_message(takeoff);
}

MissionBudget mission_budget(
  const std::size_t waypoint_count, const double waypoint_timeout_sec,
  const double default_waypoint_timeout_sec, const double overhead_sec, const double maximum_budget_sec)
{
  validate_limit(default_waypoint_timeout_sec, maximum_waypoint_timeout_sec, "Default waypoint timeout (s)");
  const double timeout_sec = waypoint_timeout_sec == 0.0 ? default_waypoint_timeout_sec : waypoint_timeout_sec;
  validate_limit(timeout_sec, maximum_waypoint_timeout_sec, "Waypoint timeout (s)");
  const float effective_timeout_sec = static_cast<float>(timeout_sec);
  if (effective_timeout_sec <= 0.0F) {
    throw std::invalid_argument("Waypoint timeout (s) becomes zero in its ROS field");
  }
  if (waypoint_count > maximum_waypoints || !std::isfinite(maximum_budget_sec) ||
    !(overhead_sec >= 0.0 && overhead_sec < maximum_budget_sec))
  {
    throw std::invalid_argument("Invalid mission waypoint count or timing overhead (s)");
  }
  const double item_count = static_cast<double>(waypoint_count + 1U);
  const double tracking_sec = std::max(timeout_sec, static_cast<double>(effective_timeout_sec));
  if (tracking_sec > (maximum_budget_sec - overhead_sec) / item_count) {
    throw std::invalid_argument("Mission tracking and overhead exceed the duration allowance (s)");
  }
  const double total_sec = overhead_sec + item_count * tracking_sec;
  if (total_sec > maximum_budget_sec) {
    throw std::invalid_argument("Mission duration exceeds the duration allowance (s)");
  }
  return {effective_timeout_sec, total_sec};
}

double checked_mission_duration(
  const std::initializer_list<double> stages_sec, const double maximum_sec)
{
  if (!std::isfinite(maximum_sec) || maximum_sec <= 0.0) {
    throw std::invalid_argument("Maximum mission duration (s) must be finite and positive");
  }
  long double total_sec = 0.0L;
  for (const double stage_sec : stages_sec) {
    if (!(stage_sec >= 0.0 && stage_sec <= maximum_sec - total_sec)) {
      throw std::invalid_argument("Normal mission stages exceed the maximum mission duration (s)");
    }
    total_sec += stage_sec;
  }
  return static_cast<double>(total_sec);
}

std::chrono::steady_clock::time_point checked_deadline(
  const std::chrono::steady_clock::time_point now, const double duration_sec,
  const double maximum_duration_sec)
{
  if (!std::isfinite(maximum_duration_sec) ||
    !(duration_sec >= 0.0 && duration_sec <= maximum_duration_sec))
  {
    throw std::invalid_argument("Deadline duration (s) is outside the operation's bounds");
  }
  using Clock = std::chrono::steady_clock;
  using FloatingTicks = std::chrono::duration<long double, Clock::period>;
  const long double ticks = FloatingTicks(std::chrono::duration<long double>(duration_sec)).count();
  const long double first_overflow_tick = std::ldexp(1.0L, std::numeric_limits<Clock::rep>::digits);
  if (ticks >= first_overflow_tick || (duration_sec > 0.0 && ticks < 1.0L)) {
    throw std::invalid_argument("Deadline duration (s) is outside the steady clock's range");
  }
  const Clock::duration duration(static_cast<Clock::rep>(ticks));
  if (now > Clock::time_point::max() - duration) {
    throw std::invalid_argument("Deadline exceeds the steady clock's range");
  }
  return now + duration;
}

geometry_msgs::msg::Point local_position(
  const swarm_interfaces::msg::GeographicPosition & position,
  const swarm_interfaces::msg::VehicleState & state)
{
  const std::optional<swarm_geometry::Position> local = swarm_geometry::global_to_enu(
    swarm_geometry::from_message(position), {state.reference_latitude_deg,
      state.reference_longitude_deg, state.reference_altitude_amsl_m});
  if (!state.global_reference_valid || !local) {
    throw std::invalid_argument("Local operation requires a valid geographic estimator reference");
  }
  geometry_msgs::msg::Point point;
  point.x = (*local)[0];
  point.y = (*local)[1];
  point.z = (*local)[2];
  return point;
}

geometry_msgs::msg::Point local_orbit_center(
  const swarm_interfaces::msg::GeographicPosition & position,
  const swarm_interfaces::msg::VehicleState & state, const MissionLimits & limits)
{
  if (!state.global_reference_valid) {
    throw std::invalid_argument("Orbit center requires a valid estimator geographic reference");
  }
  const geometry_msgs::msg::Point center = local_position(position, state);
  if (std::hypot(center.x, center.y) > limits.maximum_orbit_center_distance_m) {
    throw std::invalid_argument(
      "Orbit center exceeds the " + std::to_string(limits.maximum_orbit_center_distance_m) +
      " m local-origin limit");
  }
  return center;
}

}  // namespace mission_execution
