// Copyright 2026 DroneSwarming maintainers.
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <gtest/gtest.h>
#include <swarm_geometry/geography.hpp>
#include "mission_execution/geometry.hpp"

namespace
{
using Mission = swarm_interfaces::action::ExecuteWaypointMission;

swarm_interfaces::msg::VehicleState starting_state()
{
  swarm_interfaces::msg::VehicleState state;
  state.global_position_valid = true;
  state.global_reference_valid = true;
  state.yaw_valid = true;
  state.yaw_rad = static_cast<float>(std::acos(-1.0) / 2.0);
  state.geographic_position = swarm_geometry::to_message({47.0, 8.0, 500.0});
  state.reference_latitude_deg = 47.0;
  state.reference_longitude_deg = 8.0;
  state.reference_altitude_amsl_m = 500.0;
  return state;
}

Mission::Goal mission_with_orbit()
{
  Mission::Goal goal;
  goal.takeoff_altitude_m = 3.0F;
  geometry_msgs::msg::Point point;
  point.x = 3.0;
  point.z = 3.0;
  goal.waypoint_offsets.push_back(point);
  goal.orbit_after_waypoints = true;
  goal.orbit_center_offset = point;
  goal.orbit_radius_m = 5.0F;
  goal.orbit_tangential_speed_mps = 1.0F;
  goal.orbit_revolutions = 1.0F;
  goal.orbit_timeout_sec = 60.0F;
  return goal;
}

template<typename Operation>
void expect_invalid(const Operation & operation, const std::string_view diagnostic)
{
  try {
    operation();
    ADD_FAILURE() << "Expected rejection naming " << diagnostic;
  } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string_view(error.what()).find(diagnostic), std::string_view::npos) << error.what();
  }
}
}

TEST(MissionGeometry, ForwardUsesCapturedHeadingAndLeftUsesItsPerpendicular)
{
  const swarm_interfaces::msg::VehicleState state = starting_state();
  swarm_interfaces::action::NavigateTo::Goal goal;
  goal.frame_id = "relative_body";
  goal.target_position.x = 3.0;
  goal.target_position.y = 2.0;
  goal.target_position.z = 1.0;
  const swarm_interfaces::action::NavigateTo::Goal resolved = mission_execution::resolve_navigation(goal, state);
  const geometry_msgs::msg::Point target = mission_execution::local_position(resolved.geographic_target, state);
  EXPECT_EQ(resolved.frame_id, "wgs84");
  EXPECT_NEAR(target.x, -2.0, 1.0e-6);
  EXPECT_NEAR(target.y, 3.0, 1.0e-6);
  EXPECT_DOUBLE_EQ(target.z, 1.0);
}

TEST(MissionGeometry, EastNorthOffsetsIgnoreVehicleHeading)
{
  swarm_interfaces::action::ExecuteWaypointMission::Goal goal;
  goal.frame_id = "relative_enu";
  geometry_msgs::msg::Point point;
  point.x = 3.0;
  point.z = 2.0;
  goal.waypoint_offsets.push_back(point);
  point.y = 4.0;
  goal.waypoint_offsets.push_back(point);
  const swarm_interfaces::action::ExecuteWaypointMission::Goal resolved =
    mission_execution::resolve_mission(goal, starting_state());
  ASSERT_EQ(resolved.waypoint_positions.size(), 2U);
  EXPECT_TRUE(resolved.waypoint_offsets.empty());
  const geometry_msgs::msg::Point target = mission_execution::local_position(
    resolved.waypoint_positions[1], starting_state());
  EXPECT_NEAR(target.x, 3.0, 1.0e-8);
  EXPECT_NEAR(target.y, 4.0, 1.0e-8);
  EXPECT_DOUBLE_EQ(target.z, 2.0);
}

TEST(MissionGeometry, GeographicTargetsArePreservedExactlyAcrossOriginChanges)
{
  swarm_interfaces::action::ExecuteWaypointMission::Goal goal;
  goal.frame_id = "wgs84";
  goal.waypoint_positions.push_back(swarm_geometry::to_message({47.000123456789, 8.000234567891, 507.0}));
  swarm_interfaces::msg::VehicleState state = starting_state();
  state.reference_longitude_deg += 0.001;
  ++state.local_frame_revision;
  const swarm_interfaces::action::ExecuteWaypointMission::Goal resolved =
    mission_execution::resolve_mission(goal, state);
  EXPECT_EQ(resolved.waypoint_positions, goal.waypoint_positions);
}

TEST(MissionGeometry, RelativeCommandsRejectMissingPositionOrHeading)
{
  swarm_interfaces::msg::VehicleState state = starting_state();
  swarm_interfaces::action::NavigateTo::Goal goal;
  goal.frame_id = "relative_body";
  state.yaw_valid = false;
  EXPECT_THROW(mission_execution::resolve_navigation(goal, state), std::invalid_argument);
  state.yaw_valid = true;
  state.global_position_valid = false;
  EXPECT_THROW(mission_execution::resolve_navigation(goal, state), std::invalid_argument);
}

TEST(MissionGeometry, RejectsMixedGeographicAndRelativeMissionFields)
{
  swarm_interfaces::action::ExecuteWaypointMission::Goal goal;
  goal.frame_id = "wgs84";
  goal.waypoint_offsets.resize(1);
  EXPECT_THROW(mission_execution::resolve_mission(goal, starting_state()), std::invalid_argument);
  goal.frame_id = "relative_enu";
  goal.waypoint_positions.resize(1);
  EXPECT_THROW(mission_execution::resolve_mission(goal, starting_state()), std::invalid_argument);
}

TEST(MissionGeometry, RejectsOversizedRelativeOffsetsBeforeGeographicWrapping)
{
  swarm_interfaces::action::NavigateTo::Goal goal;
  goal.frame_id = "relative_enu";
  goal.target_position.x = 40030176.0;
  EXPECT_THROW(mission_execution::resolve_navigation(goal, starting_state()), std::invalid_argument);
}

TEST(MissionPreflight, PreservesBodyRelativeAndExplicitGeographicRoutes)
{
  const swarm_interfaces::msg::VehicleState start = starting_state();
  Mission::Goal goal = mission_with_orbit();
  goal.frame_id = "relative_body";
  Mission::Goal route = mission_execution::resolve_mission(goal, start);
  const swarm_interfaces::msg::GeographicPosition takeoff =
    mission_execution::validate_mission(route, start, {}, true);
  EXPECT_EQ(takeoff.latitude_deg, start.geographic_position.latitude_deg);
  EXPECT_EQ(takeoff.longitude_deg, start.geographic_position.longitude_deg);
  EXPECT_DOUBLE_EQ(takeoff.altitude_amsl_m, 503.0);
  const Mission::Goal geographic = mission_execution::resolve_mission(route, start);
  EXPECT_EQ(geographic.waypoint_positions, route.waypoint_positions);
  EXPECT_EQ(mission_execution::validate_mission(geographic, start, {}, true), takeoff);
  route.waypoint_positions.clear();
  EXPECT_EQ(mission_execution::validate_mission(route, start, {}, true), takeoff);
}

TEST(MissionPreflight, RejectsInvalidLaterStageWithValidNativePrefix)
{
  const swarm_interfaces::msg::VehicleState start = starting_state();
  Mission::Goal route = mission_execution::resolve_mission(mission_with_orbit(), start);
  expect_invalid([&route, &start]() {mission_execution::validate_mission(route, start, {}, false);},
    "Orbit stage");
  mission_execution::MissionLimits limits;
  limits.maximum_orbit_radius_m = 4.0;
  expect_invalid(
    [&route, &start, &limits]() {mission_execution::validate_mission(route, start, limits, true);},
    "Orbit radius");
  limits.maximum_orbit_radius_m = 20.0;
  limits.maximum_distance_m = 7.0;
  expect_invalid(
    [&route, &start, &limits]() {mission_execution::validate_mission(route, start, limits, true);},
    "Orbit sweep");
  route.orbit_timeout_sec = std::nextafter(3600.0F, std::numeric_limits<float>::infinity());
  expect_invalid([&route, &start]() {mission_execution::validate_mission(route, start, {}, true);},
    "Orbit timeout");
  route.orbit_timeout_sec = 20.0F;
  expect_invalid([&route, &start]() {mission_execution::validate_mission(route, start, {}, true);},
    "nominal revolution duration");
  Mission::Goal relative = mission_with_orbit();
  relative.orbit_center_offset.x = 1001.0;
  expect_invalid([&relative, &start]() {mission_execution::resolve_mission(relative, start);},
    "Orbit center offset exceeds the 1000 m horizontal");
}

TEST(MissionPreflight, IdentifiesTheWaypointAndRejectsInvalidRoiOrLanding)
{
  const swarm_interfaces::msg::VehicleState start = starting_state();
  Mission::Goal route = mission_execution::resolve_mission(mission_with_orbit(), start);
  route.waypoint_positions.push_back(swarm_geometry::to_message({47.0, 8.0, 500.0}));
  expect_invalid([&route, &start]() {mission_execution::validate_mission(route, start, {}, true);},
    "Waypoint 2");
  route.waypoint_positions.pop_back();
  route.look_at_point_of_interest = true;
  route.look_at_geographic_position.latitude_deg = std::numeric_limits<double>::quiet_NaN();
  expect_invalid([&route, &start]() {mission_execution::validate_mission(route, start, {}, true);},
    "Point of interest");
  route.look_at_geographic_position = start.geographic_position;
  route.land_after_waypoints = true;
  expect_invalid(
    [&route, &start]() {mission_execution::validate_mission(route, start, {}, true, start.geographic_position);},
    "requires embedded native landing");
  route.orbit_after_waypoints = false;
  EXPECT_NO_THROW(mission_execution::validate_mission(route, start, {}, true, start.geographic_position));
  const swarm_interfaces::msg::GeographicPosition outside = swarm_geometry::to_message(
    {47.0, 8.002, 500.0});
  expect_invalid(
    [&route, &start, &outside]() {mission_execution::validate_mission(route, start, {}, true, outside);},
    "Landing");
}

TEST(MissionPreflight, EmptyRouteRequiresAnExplicitDestinationForEmbeddedLanding)
{
  const swarm_interfaces::msg::VehicleState start = starting_state();
  Mission::Goal route = mission_execution::resolve_mission(mission_with_orbit(), start);
  route.orbit_after_waypoints = false;
  route.waypoint_positions.clear();
  route.land_after_waypoints = false;
  EXPECT_NO_THROW(mission_execution::validate_mission(route, start, {}, true));
  route.land_after_waypoints = true;
  expect_invalid([&route, &start]() {mission_execution::validate_mission(route, start, {}, true);},
    "requires a final waypoint");
  EXPECT_NO_THROW(mission_execution::validate_mission(route, start, {}, true, start.geographic_position));
}

TEST(MissionTiming, BoundsEffectiveTimeoutAndComposedDuration)
{
  const mission_execution::MissionBudget default_budget =
    mission_execution::mission_budget(2U, 0.0, 30.0, 10.0, 100.0);
  EXPECT_FLOAT_EQ(default_budget.waypoint_timeout_sec, 30.0F);
  EXPECT_DOUBLE_EQ(default_budget.total_sec, 100.0);
  EXPECT_THROW(mission_execution::mission_budget(2U, 0.0, 0.0, 10.0, 100.0), std::invalid_argument);
  EXPECT_THROW(mission_execution::mission_budget(2U, 1e-50, 30.0, 10.0, 100.0), std::invalid_argument);
  EXPECT_THROW(
    mission_execution::mission_budget(2U, std::nextafter(30.0, 31.0), 30.0, 10.0, 100.0),
    std::invalid_argument);
  EXPECT_THROW(
    mission_execution::mission_budget(2U, 601.0, 30.0, 10.0, 2000.0), std::invalid_argument);
  EXPECT_THROW(
    mission_execution::mission_budget(257U, 30.0, 30.0, 10.0, 10000.0), std::invalid_argument);
}

TEST(StandaloneFlightLimits, RejectsClimbAboveTheVehicleEnvelope)
{
  using mission_execution::is_standalone_takeoff_climb_valid;
  EXPECT_TRUE(is_standalone_takeoff_climb_valid(120.0F));
  EXPECT_FALSE(is_standalone_takeoff_climb_valid(
    std::nextafter(120.0F, std::numeric_limits<float>::infinity())));
  EXPECT_FALSE(is_standalone_takeoff_climb_valid(0.0F));
  EXPECT_FALSE(is_standalone_takeoff_climb_valid(std::numeric_limits<float>::quiet_NaN()));
}

TEST(StandaloneFlightLimits, AppliesEffectiveOrbitBoundsBeforeDispatch)
{
  using mission_execution::are_standalone_orbit_bounds_valid;
  swarm_interfaces::action::OrbitPoint::Goal goal{};
  goal.radius_m = 20.0F;
  goal.tangential_speed_mps = 3.0F;
  goal.timeout_sec = 3600.0F;
  const mission_execution::MissionLimits limits{};
  EXPECT_TRUE(are_standalone_orbit_bounds_valid(goal, limits));

  swarm_interfaces::action::OrbitPoint::Goal invalid = goal;
  invalid.radius_m = std::nextafter(goal.radius_m, std::numeric_limits<float>::infinity());
  EXPECT_FALSE(are_standalone_orbit_bounds_valid(invalid, limits));
  invalid = goal;
  invalid.tangential_speed_mps = std::nextafter(
    goal.tangential_speed_mps, std::numeric_limits<float>::infinity());
  EXPECT_FALSE(are_standalone_orbit_bounds_valid(invalid, limits));
  invalid = goal;
  invalid.timeout_sec = std::nextafter(goal.timeout_sec, std::numeric_limits<float>::infinity());
  EXPECT_FALSE(are_standalone_orbit_bounds_valid(invalid, limits));
  invalid = goal;
  invalid.center_position.x = limits.maximum_orbit_center_distance_m + 1.0;
  EXPECT_FALSE(are_standalone_orbit_bounds_valid(invalid, limits));
  invalid = goal;
  invalid.radius_m = 1.0F;
  EXPECT_FALSE(are_standalone_orbit_bounds_valid(invalid, limits));

  mission_execution::MissionLimits stricter = limits;
  stricter.maximum_orbit_radius_m = 5.0;
  EXPECT_FALSE(are_standalone_orbit_bounds_valid(goal, stricter));
}

TEST(MissionTiming, ChecksTheComposedAllowanceBeforeScaling)
{
  using mission_execution::checked_mission_duration;
  EXPECT_DOUBLE_EQ(100.0, checked_mission_duration({10.0, 0.0, 50.0, 40.0}, 100.0));
  EXPECT_THROW(
    checked_mission_duration({10.0, 50.0, std::nextafter(40.0, 41.0)}, 100.0),
    std::invalid_argument);
  EXPECT_THROW(checked_mission_duration({10.0, -1.0}, 100.0), std::invalid_argument);
  EXPECT_THROW(
    checked_mission_duration({10.0, std::numeric_limits<double>::quiet_NaN()}, 100.0),
    std::invalid_argument);
  EXPECT_THROW(
    checked_mission_duration({10.0, std::numeric_limits<double>::infinity()}, 100.0),
    std::invalid_argument);
  EXPECT_THROW(checked_mission_duration({10.0}, 0.0), std::invalid_argument);
}

TEST(MissionTiming, RejectsUnsupportedSecondsBeforeClockScalingOrAddition)
{
  using Clock = std::chrono::steady_clock;
  const Clock::time_point now = Clock::time_point();
  EXPECT_EQ(mission_execution::checked_deadline(now, 0.0, 3600.0), now);
  EXPECT_EQ(mission_execution::checked_deadline(now, 3600.0, 3600.0), now + std::chrono::hours(1));
  for (const double seconds : {-1.0, 1e-30, std::nextafter(3600.0, 3601.0), 3e38,
      std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()})
  {
    EXPECT_THROW(mission_execution::checked_deadline(now, seconds, 3600.0), std::invalid_argument);
  }
  EXPECT_THROW(mission_execution::checked_deadline(now, 3e38, 3e38), std::invalid_argument);
  EXPECT_THROW(
    mission_execution::checked_deadline(Clock::time_point::max(), 1.0, 3600.0),
    std::invalid_argument);
}
