// Copyright 2026 DroneSwarming maintainers.
#include "mission_execution/geographic_plan.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <regex>
#include <set>
#include <string_view>

#include <rcutils/sha256.h>
#include <swarm_geometry/site_profile.hpp>

namespace mission_execution
{
namespace
{

namespace site = swarm_geometry::solo_site;
using Position = swarm_geometry::Position;
using Step = swarm_interfaces::msg::GeographicStep;
using VehicleState = swarm_interfaces::msg::VehicleState;
using swarm_geometry::from_message;
using swarm_geometry::global_to_enu;
using swarm_geometry::projection_tolerance_m;

constexpr std::size_t minimum_route_steps = 3;
constexpr std::size_t maximum_route_steps = 256;
constexpr double guard_horizontal_radius_m = 2.0 * site::horizontal_arrival_tolerance_m;

const std::regex identifier_pattern("[A-Za-z][A-Za-z0-9_-]{0,63}");
/// Correlates the planner response to the exact file bytes in the action goal.
std::string document_digest(const std::string & document)
{
  rcutils_sha256_ctx_t context;
  rcutils_sha256_init(&context);
  // The unsigned-byte view preserves the exact representation sent by the client.
  rcutils_sha256_update(
    &context, reinterpret_cast<const std::uint8_t *>(document.data()), document.size());
  std::array<std::uint8_t, RCUTILS_SHA256_BLOCK_SIZE> digest;
  rcutils_sha256_final(&context, digest.data());
  constexpr std::string_view hexadecimal = "0123456789abcdef";
  constexpr unsigned int bits_per_nibble = 4;
  constexpr std::uint8_t low_nibble_mask = 0x0f;
  std::string encoded;
  encoded.reserve(digest.size() * 2);
  for (const std::uint8_t byte : digest) {
    encoded.push_back(hexadecimal[byte >> bits_per_nibble]);
    encoded.push_back(hexadecimal[byte & low_nibble_mask]);
  }
  return encoded;
}

/// Tests the approved geometry for measured arrivals and authored targets.
bool is_in_site(const Position & position, const double margin_m)
{
  return position[0] >= site::minimum_east_m + margin_m &&
         position[0] <= site::maximum_east_m - margin_m &&
         position[1] >= site::minimum_north_m + margin_m &&
         position[1] <= site::maximum_north_m - margin_m;
}

/// Bounds cruise height in the same AMSL datum as the pad.
bool is_cruise_altitude(const double altitude_amsl_m)
{
  return altitude_amsl_m >= site::minimum_cruise_altitude_amsl_m &&
         altitude_amsl_m <= site::maximum_cruise_altitude_amsl_m;
}

/// Returns the minimum time for one axis with settled initial and final velocities.
double minimum_axis_time_sec(
  const double distance_m, const double speed_mps, const double acceleration_mps2)
{
  return distance_m <= speed_mps * speed_mps / acceleration_mps2 ?
         2.0 * std::sqrt(distance_m / acceleration_mps2) :
         distance_m / speed_mps + speed_mps / acceleration_mps2;
}

/// Bounds a stage's declared timeout and confirms feasible travel plus settling.
bool has_feasible_timing(
  const Step & step, const Position & previous, const Position & target, const double cap_sec)
{
  if (!std::isfinite(step.timeout_sec) || step.timeout_sec <= 0.0 ||
    step.timeout_sec > cap_sec || !std::isfinite(step.hold_duration_sec) ||
    (step.action == Step::HOLD ? step.hold_duration_sec <= 0.0 : step.hold_duration_sec != 0.0))
  {
    return false;
  }
  const double horizontal_time_sec = minimum_axis_time_sec(
    std::hypot(target[0] - previous[0], target[1] - previous[1]),
    site::maximum_horizontal_speed_mps, site::maximum_horizontal_acceleration_mps2);
  const double vertical_time_sec = minimum_axis_time_sec(
    std::abs(target[2] - previous[2]), site::maximum_vertical_speed_mps,
    site::maximum_vertical_acceleration_mps2);
  return std::max(horizontal_time_sec, vertical_time_sec) + site::settling_duration_sec +
         site::command_margin_sec + step.hold_duration_sec <= step.timeout_sec;
}

}  // namespace

bool is_coherent_geographic_state(const VehicleState & state)
{
  if (state.header.frame_id != "local_enu" || !state.position_valid || !state.velocity_valid ||
    !state.global_position_valid || !state.global_reference_valid ||
    state.local_frame_revision == 0U || state.source_epoch == 0U ||
    state.source_sample_time_usec == 0U || !std::isfinite(state.position.x) ||
    !std::isfinite(state.position.y) || !std::isfinite(state.position.z) ||
    !std::isfinite(state.velocity.x) || !std::isfinite(state.velocity.y) ||
    !std::isfinite(state.velocity.z))
  {
    return false;
  }
  const swarm_geometry::GlobalPosition reference{
    state.reference_latitude_deg, state.reference_longitude_deg, state.reference_altitude_amsl_m};
  const std::optional<Position> position = global_to_enu(from_message(state.global_position), reference);
  return position && std::hypot(
    (*position)[0] - state.position.x, (*position)[1] - state.position.y,
    (*position)[2] - state.position.z) <= projection_tolerance_m;
}

swarm_geometry::GlobalPosition landing_pad()
{
  return {site::pad_latitude_deg, site::pad_longitude_deg, site::pad_altitude_amsl_m};
}

bool is_settled_geographic_state(const VehicleState & state)
{
  return std::hypot(state.velocity.x, state.velocity.y) <= site::horizontal_settling_speed_mps &&
         std::abs(state.velocity.z) <= site::vertical_settling_speed_mps;
}

bool is_grounded_at_pad(const VehicleState & state)
{
  if (!is_coherent_geographic_state(state) || !state.landed || state.armed || state.offboard ||
    !is_settled_geographic_state(state))
  {
    return false;
  }
  const std::optional<Position> offset =
    global_to_enu(from_message(state.global_position), landing_pad());
  return offset && std::hypot((*offset)[0], (*offset)[1]) <= site::maximum_start_horizontal_error_m &&
         std::abs((*offset)[2]) <= site::maximum_ground_altitude_error_m;
}

bool is_above_landing_pad(const VehicleState & state)
{
  if (!is_coherent_geographic_state(state) || !state.armed || !state.offboard || state.landed) {
    return false;
  }
  const std::optional<Position> offset =
    global_to_enu(from_message(state.global_position), landing_pad());
  return offset && std::hypot((*offset)[0], (*offset)[1]) <= guard_horizontal_radius_m &&
         state.global_position.altitude_amsl_m >=
         site::minimum_cruise_altitude_amsl_m - site::vertical_arrival_tolerance_m &&
         state.global_position.altitude_amsl_m <=
         site::maximum_cruise_altitude_amsl_m + site::vertical_arrival_tolerance_m;
}

bool confirms_geographic_stage(const VehicleState & state, const Step & step)
{
  if (!is_coherent_geographic_state(state) || !is_settled_geographic_state(state)) {
    return false;
  }
  const std::optional<Position> offset =
    global_to_enu(from_message(state.global_position), from_message(step.target));
  if (!offset) {
    return false;
  }
  const double horizontal_error_m = std::hypot((*offset)[0], (*offset)[1]);
  const double vertical_error_m = std::abs((*offset)[2]);
  if (step.action == Step::LAND) {
    return state.landed && !state.armed && !state.offboard &&
           horizontal_error_m <= site::touchdown_radius_m &&
           vertical_error_m <= site::maximum_ground_altitude_error_m;
  }
  return state.armed && state.offboard && !state.landed &&
         horizontal_error_m <= site::horizontal_arrival_tolerance_m &&
         vertical_error_m <= site::vertical_arrival_tolerance_m;
}

bool is_valid_geographic_plan(
  const swarm_interfaces::srv::PlanFlight::Response & plan, const VehicleState & starting_state,
  const std::string & vehicle_id, const std::string & site_profile, const std::string & plan_json,
  const double maximum_plan_altitude_m, const double maximum_plan_distance_m)
{
  if (!plan.success || plan.validation_code != plan.OK || plan.vehicle_id != vehicle_id ||
    plan.site_profile != site_profile || !std::regex_match(plan.mission_id, identifier_pattern) ||
    plan.plan_sha256 != document_digest(plan_json) ||
    !std::isfinite(plan.mission_timeout_sec) || plan.mission_timeout_sec <= 0.0 ||
    plan.mission_timeout_sec > site::maximum_mission_timeout_sec ||
    plan.steps.size() < minimum_route_steps || plan.steps.size() > maximum_route_steps ||
    plan.steps.front().action != Step::TAKEOFF || plan.steps.back().action != Step::LAND)
  {
    return false;
  }

  const std::optional<Position> start =
    global_to_enu(from_message(starting_state.global_position), landing_pad());
  if (!start) {
    return false;
  }
  Position previous = *start;
  std::set<std::string> feature_ids;
  std::size_t waypoint_count = 0;
  long double reserved_sec = 0.0L;
  for (std::size_t index = 0; index < plan.steps.size(); ++index) {
    const Step & step = plan.steps[index];
    const std::optional<Position> target = global_to_enu(from_message(step.target), landing_pad());
    if (step.sequence != index + 1 || !std::regex_match(step.feature_id, identifier_pattern) ||
      !feature_ids.insert(step.feature_id).second || !target ||
      !is_in_site(*target, site::containment_margin_m) || (*target)[2] > maximum_plan_altitude_m ||
      std::hypot((*target)[0], (*target)[1]) > maximum_plan_distance_m ||
      (step.action != Step::LAND && !is_cruise_altitude(step.target.altitude_amsl_m)))
    {
      return false;
    }
    const double pad_distance_m = std::hypot((*target)[0], (*target)[1]);
    double stage_cap_sec = 0.0;
    switch (step.action) {
      case Step::TAKEOFF:
        if (index != 0 || pad_distance_m > projection_tolerance_m) {
          return false;
        }
        stage_cap_sec = site::maximum_takeoff_timeout_sec;
        break;
      case Step::GOTO:
        ++waypoint_count;
        stage_cap_sec = site::maximum_goto_timeout_sec;
        break;
      case Step::HOLD:
        if (*target != previous) {
          return false;
        }
        stage_cap_sec = site::maximum_hold_timeout_sec;
        break;
      case Step::LAND:
        if (index + 1 != plan.steps.size() || pad_distance_m > projection_tolerance_m ||
          std::abs((*target)[2]) > projection_tolerance_m ||
          std::hypot(previous[0], previous[1]) >
          site::horizontal_arrival_tolerance_m)
        {
          return false;
        }
        stage_cap_sec = site::maximum_land_timeout_sec;
        break;
      default:
        return false;
    }
    if (!has_feasible_timing(step, previous, *target, stage_cap_sec)) {
      return false;
    }
    reserved_sec += static_cast<long double>(step.timeout_sec);
    previous = *target;
  }
  return waypoint_count > 0U && static_cast<double>(reserved_sec) <= plan.mission_timeout_sec;
}

}  // namespace mission_execution
