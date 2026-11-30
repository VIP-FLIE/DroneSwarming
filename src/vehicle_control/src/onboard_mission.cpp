// Copyright 2026 DroneSwarming maintainers.
#include "vehicle_control/onboard_mission.hpp"

#include "vehicle_control/controller_identity.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>

#include <json/json.h>
#include <mavsdk/mavlink_include.hpp>
#include <mavsdk/plugins/param/param.hpp>

namespace vehicle_control
{
namespace
{
constexpr std::size_t maximum_waypoints = 256;
constexpr double maximum_distance_m = 1000.0;
constexpr double maximum_altitude_m = 120.0;
constexpr double maximum_tolerance_m = 10.0;
constexpr double start_position_tolerance_m = 1.0;
constexpr float waypoint_dwell_sec = 0.5F;
constexpr double command_timeout_sec = 1.0;
constexpr float maximum_waypoint_timeout_sec = 600.0F;
constexpr double coordinate_scale = 1.0e7;
constexpr std::chrono::milliseconds protocol_poll_interval(50);
constexpr std::chrono::seconds protocol_deadline(10);
constexpr std::chrono::seconds transfer_drain_deadline(3);
constexpr std::chrono::seconds current_message_timeout(4);

using RawResult = mavsdk::MissionRaw::Result;
using MissionItem = mavsdk::MissionRaw::MissionItem;
using MavlinkMessage = mavsdk::MavlinkDirect::MavlinkMessage;
using Clock = std::chrono::steady_clock;
using Readback = std::pair<RawResult, std::vector<MissionItem>>;

/// Parses unsigned integers from the SDK JSON envelope after matching the source system.
std::optional<Json::Value> mission_fields(const MavlinkMessage & message)
{
  const Json::CharReaderBuilder builder;
  const std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
  Json::Value fields;
  const char * const start = message.fields_json.data();
  if (!reader->parse(start, start + message.fields_json.size(), &fields, nullptr) || !fields.isObject()) {
    return std::nullopt;
  }
  return fields;
}

/// Parses bounded MISSION_CURRENT fields used by the pinned PX4 mission protocol.
std::optional<MissionCurrent> mission_current(const Json::Value & fields)
{
  if (!fields["mission_id"].isUInt() || !fields["seq"].isUInt() || !fields["total"].isUInt() ||
    !fields["mission_state"].isUInt() ||
    fields["seq"].asUInt() > std::numeric_limits<std::uint16_t>::max() ||
    fields["total"].asUInt() > std::numeric_limits<std::uint16_t>::max() ||
    fields["mission_state"].asUInt() > MISSION_STATE_COMPLETE)
  {
    return std::nullopt;
  }
  return MissionCurrent{fields["mission_id"].asUInt(),
    static_cast<std::uint16_t>(fields["seq"].asUInt()),
    static_cast<std::uint16_t>(fields["total"].asUInt()),
    static_cast<std::uint8_t>(fields["mission_state"].asUInt())};
}

/// Waits for exactly one SDK transaction and blocks replacement until late completion.
template<typename Result>
Result wait_for_transfer(
  const std::shared_future<Result> & response, const std::function<bool()> & is_cancelled,
  const std::function<RawResult()> & cancel_transfer, std::function<bool()> & has_pending_transfer,
  const std::string & operation)
{
  has_pending_transfer = [response]() {
      return response.wait_for(std::chrono::seconds::zero()) != std::future_status::ready;
    };
  const Clock::time_point deadline = Clock::now() + protocol_deadline;
  while (has_pending_transfer() && !is_cancelled() && Clock::now() < deadline) {
    response.wait_for(protocol_poll_interval);
  }
  if (has_pending_transfer() || is_cancelled()) {
    std::ostringstream diagnostic;
    diagnostic << operation << " interrupted or timed out";
    if (has_pending_transfer() && cancel_transfer) {
      diagnostic << ", cancellation result " << cancel_transfer();
    }
    if (response.wait_for(transfer_drain_deadline) == std::future_status::ready) {
      has_pending_transfer = {};
    } else {
      diagnostic << ", transfer outcome unconfirmed";
    }
    throw std::runtime_error(diagnostic.str());
  }
  has_pending_transfer = {};
  return response.get();
}

/// Surfaces SDK failure with its protocol operation name.
void require_protocol_success(const RawResult result, const std::string & operation)
{
  if (result != RawResult::Success) {
    std::ostringstream diagnostic;
    diagnostic << operation << " failed: " << result;
    throw std::runtime_error(diagnostic.str());
  }
}

/// Maps PX4's integer and non-integer encodings of the absolute-altitude frame.
std::uint32_t normalized_frame(const std::uint32_t frame)
{
  return frame == MAV_FRAME_GLOBAL_INT ? static_cast<std::uint32_t>(MAV_FRAME_GLOBAL) : frame;
}

/// Matches finite stored values and the unused heading sentinel.
bool matches_mission_parameter(const float expected, const float stored)
{
  return (std::isfinite(expected) && expected == stored) ||
         (std::isnan(expected) && std::isnan(stored));
}

/// Encodes a fixed geographic destination without consulting the estimator's local origin.
mavsdk::MissionRaw::MissionItem global_item(
  const swarm_interfaces::msg::GeographicPosition & position, const std::uint32_t command)
{
  if (!swarm_geometry::is_valid(swarm_geometry::from_message(position)) ||
    std::abs(position.altitude_amsl_m) > static_cast<double>(std::numeric_limits<float>::max()))
  {
    throw std::invalid_argument("Mission geographic position or AMSL altitude is invalid");
  }
  mavsdk::MissionRaw::MissionItem item{};
  item.frame = MAV_FRAME_GLOBAL;
  item.command = command;
  item.autocontinue = 1;
  item.param4 = std::numeric_limits<float>::quiet_NaN();
  item.x = static_cast<std::int32_t>(std::llround(position.latitude_deg * coordinate_scale));
  item.y = static_cast<std::int32_t>(std::llround(position.longitude_deg * coordinate_scale));
  item.z = static_cast<float>(position.altitude_amsl_m);
  return item;
}

}  // namespace

void validate_onboard_limits(const OnboardLimits & limits)
{
  if (!(limits.maximum_altitude_m > 0.0 && limits.maximum_altitude_m <= maximum_altitude_m) ||
    !(limits.maximum_distance_m > 0.0 && limits.maximum_distance_m <= maximum_distance_m))
  {
    throw std::invalid_argument("Native route limits must be within 120 m vertical and 1000 m horizontal");
  }
}

OnboardPlan build_onboard_plan(
  const swarm_interfaces::action::FlyMission::Goal & goal,
  const VehicleTelemetry & reference, const double default_tolerance_m, const OnboardLimits & limits)
{
  validate_onboard_limits(limits);
  const auto within_route_limits = [&limits](const std::optional<Position> & offset) {
      return offset && std::abs((*offset)[2]) <=
             limits.maximum_altitude_m + swarm_geometry::projection_tolerance_m &&
             std::hypot((*offset)[0], (*offset)[1]) <=
             limits.maximum_distance_m + swarm_geometry::projection_tolerance_m;
    };
  const std::optional<GlobalPosition> current = reference.geographic_position;
  const GlobalPosition start = swarm_geometry::from_message(goal.starting_position);
  const std::optional<Position> start_offset = current ? global_to_enu(*current, start) : std::nullopt;
  const std::optional<Position> takeoff_offset = global_to_enu(
    swarm_geometry::from_message(goal.takeoff_position), start);
  if (!current || !start_offset || distance(*start_offset, {0.0, 0.0, 0.0}) > start_position_tolerance_m + swarm_geometry::projection_tolerance_m ||
    goal.waypoint_positions.size() > maximum_waypoints ||
    !std::isfinite(goal.position_tolerance_m) || goal.position_tolerance_m < 0.0F ||
    static_cast<double>(goal.position_tolerance_m) > maximum_tolerance_m ||
    !std::isfinite(default_tolerance_m) || default_tolerance_m <= 0.0 ||
    default_tolerance_m > maximum_tolerance_m ||
    !std::isfinite(goal.waypoint_timeout_sec) || goal.waypoint_timeout_sec <= 0.0F ||
    goal.waypoint_timeout_sec > maximum_waypoint_timeout_sec)
  {
    throw std::invalid_argument("Onboard mission requires a valid geographic start and bounded inputs");
  }
  const float effective_tolerance_m = goal.position_tolerance_m == 0.0F ?
    static_cast<float>(default_tolerance_m) : goal.position_tolerance_m;
  if (effective_tolerance_m <= 0.0F) {
    throw std::invalid_argument("Native waypoint tolerance must encode as positive");
  }
  if (!within_route_limits(takeoff_offset) || (*takeoff_offset)[2] <= 0.0 ||
    std::hypot((*takeoff_offset)[0], (*takeoff_offset)[1]) > start_position_tolerance_m + swarm_geometry::projection_tolerance_m)
  {
    throw std::invalid_argument("Mission takeoff must be a positive vertical climb within the configured route limits");
  }
  OnboardPlan plan;
  plan.items.push_back(global_item(goal.takeoff_position, MAV_CMD_NAV_TAKEOFF));
  if (goal.look_at_point_of_interest) {
    if (goal.waypoint_positions.empty()) {
      throw std::invalid_argument("Mission point of interest requires at least one waypoint");
    }
    const std::optional<Position> offset = global_to_enu(
      swarm_geometry::from_message(goal.look_at_position), start);
    if (!within_route_limits(offset)) {
      throw std::invalid_argument("Mission point of interest exceeds the configured route limits");
    }
    plan.items.push_back(global_item(goal.look_at_position, MAV_CMD_DO_SET_ROI_LOCATION));
  }
  for (const swarm_interfaces::msg::GeographicPosition & point : goal.waypoint_positions) {
    const std::optional<Position> offset = global_to_enu(swarm_geometry::from_message(point), start);
    if (!within_route_limits(offset) || (*offset)[2] <= 0.0) {
      throw std::invalid_argument("Mission waypoint climb or position exceeds the configured route limits");
    }
    mavsdk::MissionRaw::MissionItem item = global_item(point, MAV_CMD_NAV_WAYPOINT);
    item.param1 = waypoint_dwell_sec;
    item.param2 = effective_tolerance_m;
    plan.waypoint_indexes.push_back(static_cast<std::int32_t>(plan.items.size()));
    plan.items.push_back(item);
  }
  if (goal.look_at_point_of_interest) {
    mavsdk::MissionRaw::MissionItem clear_roi{};
    clear_roi.frame = MAV_FRAME_MISSION;
    clear_roi.command = MAV_CMD_DO_SET_ROI_NONE;
    clear_roi.autocontinue = 1;
    plan.items.push_back(clear_roi);
  }
  if (goal.has_explicit_landing_position && !goal.land_after_waypoints) {
    throw std::invalid_argument("Explicit landing position requires embedded native landing");
  }
  if (goal.land_after_waypoints) {
    if (!goal.has_explicit_landing_position && goal.waypoint_positions.empty()) {
      throw std::invalid_argument("Legacy native landing requires a final waypoint");
    }
    const swarm_interfaces::msg::GeographicPosition & landing = goal.has_explicit_landing_position ?
      goal.landing_position : goal.waypoint_positions.back();
    const std::optional<Position> offset = global_to_enu(swarm_geometry::from_message(landing), start);
    if (!within_route_limits(offset)) {
      throw std::invalid_argument("Mission landing exceeds the configured route limits");
    }
    plan.items.push_back(global_item(landing, MAV_CMD_NAV_LAND));
  }
  for (std::size_t index = 0; index < plan.items.size(); ++index) {
    plan.items[index].seq = static_cast<std::uint32_t>(index);
    plan.items[index].current = index == 0 ? 1U : 0U;
  }
  return plan;
}

bool matches_stored_mission(
  const std::vector<MissionItem> & expected, const std::vector<MissionItem> & stored)
{
  return expected.size() == stored.size() && std::equal(expected.begin(), expected.end(), stored.begin(),
    [](const MissionItem & sent, const MissionItem & received) {
      // PX4 regenerates the selection flag and zeroes the unused ROI-location heading.
      return sent.seq == received.seq && sent.command == received.command &&
             normalized_frame(sent.frame) == normalized_frame(received.frame) &&
             sent.autocontinue == received.autocontinue && sent.mission_type == received.mission_type &&
             sent.x == received.x && sent.y == received.y && std::isfinite(sent.z) && sent.z == received.z &&
             matches_mission_parameter(sent.param1, received.param1) &&
             matches_mission_parameter(sent.param2, received.param2) &&
             matches_mission_parameter(sent.param3, received.param3) &&
             (sent.command == MAV_CMD_DO_SET_ROI_LOCATION ? received.param4 == 0.0F :
             matches_mission_parameter(sent.param4, received.param4));
    });
}

MissionProgress advance_mission_progress(
  MissionProgress previous, const MissionCurrent & current,
  const std::uint32_t plan_id, const std::uint16_t item_count,
  const std::uint16_t final_position_index)
{
  if (previous.phase == MissionProgressPhase::Uncertain || plan_id == 0U || item_count == 0U ||
    final_position_index >= item_count || current.plan_id != plan_id || current.total != item_count ||
    current.sequence >= item_count ||
    current.sequence < previous.selected_item)
  {
    previous.phase = MissionProgressPhase::Uncertain;
    return previous;
  }
  if (previous.phase == MissionProgressPhase::AwaitingEntry) {
    if (current.state == MISSION_STATE_ACTIVE && current.sequence == 0U) {
      return {MissionProgressPhase::Active, 0};
    }
    if (current.state == MISSION_STATE_ACTIVE) {
      previous.phase = MissionProgressPhase::Uncertain;
    }
    return previous;
  }
  if (current.state == MISSION_STATE_COMPLETE && current.sequence == item_count - 1U &&
    previous.selected_item >= final_position_index)
  {
    return {MissionProgressPhase::Complete, current.sequence};
  }
  if (previous.phase == MissionProgressPhase::Active && current.state == MISSION_STATE_ACTIVE) {
    return {MissionProgressPhase::Active, current.sequence};
  }
  previous.phase = MissionProgressPhase::Uncertain;
  return previous;
}

/// Owns observations for one upload and its subsequent execution window.
struct OnboardMission::RouteObservation
{
  RouteObservation(const std::uint16_t count, const std::uint16_t final_position)
  : item_count(count), final_position_index(final_position) {}

  /// Requires current item zero and a fresh observation of the verified stored identity.
  bool is_ready(const Clock::time_point now) const
  {
    return !is_uncertain && plan_id != 0U && current && current->plan_id == plan_id &&
           current->total == item_count && current->sequence == 0U &&
           (current->state == MISSION_STATE_NOT_STARTED || current->state == MISSION_STATE_PAUSED) &&
           now - received_at <= current_message_timeout;
  }

  std::mutex mutex;
  const std::uint16_t item_count;
  const std::uint16_t final_position_index;
  std::uint32_t acknowledged_plan_id{0};
  std::uint32_t plan_id{0};
  std::optional<MissionCurrent> current;
  Clock::time_point received_at{};
  MissionProgress progress;
  bool is_uncertain{false};
  bool has_started{false};
};

OnboardMission::OnboardMission(
  const std::string & connection_url, const std::uint8_t system_id,
  const bool require_unique_autopilot)
: system_id_(system_id), require_unique_autopilot_(require_unique_autopilot)
{
  sdk_.set_timeout_s(command_timeout_sec);
  if (sdk_.add_any_connection(connection_url) != mavsdk::ConnectionResult::Success) {
    throw std::runtime_error("Cannot open mission MAVLink connection: " + connection_url);
  }
}

OnboardMission::~OnboardMission()
{
  end_execution();
}

void OnboardMission::discover(const std::function<bool()> & is_cancelled)
{
  const Clock::time_point deadline = Clock::now() + protocol_deadline;
  while (!is_cancelled() && Clock::now() < deadline) {
    if (require_unique_autopilot_ && !has_verified_mavlink_identity()) {
      throw std::runtime_error("Commissioned MAVLink connection lost its expected sole autopilot");
    }
    if (system_ && system_->is_connected()) {
      return;
    }
    for (const std::shared_ptr<mavsdk::System> & candidate : sdk_.systems()) {
      if (candidate->get_system_id() == system_id_ && candidate->has_autopilot() && candidate->is_connected()) {
        listener_.reset();
        mission_.reset();
        system_ = candidate;
        mission_ = std::make_unique<mavsdk::MissionRaw>(system_);
        listener_ = std::make_unique<mavsdk::MavlinkDirect>(system_);
        return;
      }
    }
    std::this_thread::sleep_for(protocol_poll_interval);
  }
  throw std::runtime_error("Mission MAVLink discovery interrupted or timed out for configured system ID");
}

float OnboardMission::read_takeoff_height(const std::function<bool()> & is_cancelled)
{
  discover(is_cancelled);
  const mavsdk::Param parameters(system_);
  const std::pair<mavsdk::Param::Result, float> height = parameters.get_param_float("MIS_TAKEOFF_ALT");
  if (is_cancelled() || !system_->is_connected() || height.first != mavsdk::Param::Result::Success ||
    !std::isfinite(height.second) || height.second <= 0.0F)
  {
    throw std::runtime_error("Cannot verify live PX4 MIS_TAKEOFF_ALT");
  }
  return height.second;
}

bool OnboardMission::has_verified_mavlink_identity() const
{
  std::vector<std::uint32_t> connected_system_ids;
  for (const std::shared_ptr<mavsdk::System> & candidate : sdk_.systems()) {
    if (candidate->has_autopilot() && candidate->is_connected()) {
      connected_system_ids.push_back(candidate->get_system_id());
    }
  }
  return has_expected_mavlink_autopilot(system_id_, connected_system_ids);
}

std::uint32_t OnboardMission::upload(const OnboardPlan & plan, const std::function<bool()> & is_cancelled)
{
  if (has_pending_transfer_ && has_pending_transfer_()) {
    throw std::runtime_error("A previous mission transfer still has an unconfirmed outcome");
  }
  if (plan.items.empty() || plan.items.size() > std::numeric_limits<std::uint16_t>::max()) {
    throw std::invalid_argument("Mission transfer requires a nonempty bounded item list");
  }
  const std::uint16_t item_count = static_cast<std::uint16_t>(plan.items.size());
  const std::int32_t final_waypoint = plan.waypoint_indexes.empty() ? 0 : plan.waypoint_indexes.back();
  if (final_waypoint < 0 || final_waypoint >= item_count) {
    throw std::invalid_argument("Invalid final geographic waypoint index for mission upload");
  }
  const std::uint16_t final_position_index = plan.items.back().command == MAV_CMD_NAV_LAND ?
    static_cast<std::uint16_t>(item_count - 1U) : static_cast<std::uint16_t>(final_waypoint);
  end_execution();
  discover(is_cancelled);
  route_ = std::make_shared<RouteObservation>(item_count, final_position_index);
  const std::shared_ptr<RouteObservation> route = route_;
  connection_handle_ = system_->subscribe_is_connected([route](const bool is_connected) {
    if (!is_connected) {
      std::lock_guard<std::mutex> lock(route->mutex);
      route->is_uncertain = true;
    }
  });
  upload_ack_handle_ = listener_->subscribe_message("MISSION_ACK",
    [route, system_id = system_id_, companion_system = sdk_configuration_.get_system_id(),
    companion_component = sdk_configuration_.get_component_id()](const MavlinkMessage & message) {
      if (message.system_id != system_id || message.component_id != MAV_COMP_ID_AUTOPILOT1 ||
        message.target_system_id != companion_system || message.target_component_id != companion_component)
      {
        return;
      }
      const std::optional<Json::Value> fields = mission_fields(message);
      if (!fields || !(*fields)["opaque_id"].isUInt() || !(*fields)["type"].isUInt() ||
        (*fields)["type"].asUInt() != MAV_MISSION_ACCEPTED ||
        !(*fields)["mission_type"].isUInt() || (*fields)["mission_type"].asUInt() != MAV_MISSION_TYPE_MISSION)
      {
        return;
      }
      const std::uint32_t acknowledged_id = (*fields)["opaque_id"].asUInt();
      std::lock_guard<std::mutex> lock(route->mutex);
      if (acknowledged_id != 0U && route->acknowledged_plan_id != 0U &&
        route->acknowledged_plan_id != acknowledged_id)
      {
        route->is_uncertain = true;
      }
      route->acknowledged_plan_id = acknowledged_id;
    });
  mission_current_handle_ = listener_->subscribe_message("MISSION_CURRENT",
    [route, system_id = system_id_](const MavlinkMessage & message) {
      if (message.system_id != system_id || message.component_id != MAV_COMP_ID_AUTOPILOT1) {
        return;
      }
      const Clock::time_point received_at = Clock::now();
      const std::optional<Json::Value> fields = mission_fields(message);
      const std::optional<MissionCurrent> current = fields ? mission_current(*fields) : std::nullopt;
      if (!current) {
        return;
      }
      std::lock_guard<std::mutex> lock(route->mutex);
      if (received_at < route->received_at) {
        return;
      }
      route->current = current;
      route->received_at = received_at;
      if (route->plan_id != 0U && (current->plan_id != route->plan_id || current->total != route->item_count)) {
        route->is_uncertain = true;
      }
      if (route->has_started) {
        route->progress = advance_mission_progress(
          route->progress, *current, route->plan_id, route->item_count, route->final_position_index);
      }
    });

  if (is_cancelled()) {
    throw std::runtime_error("Mission upload canceled before transfer");
  }
  const std::shared_ptr<std::promise<RawResult>> upload_result = std::make_shared<std::promise<RawResult>>();
  const std::shared_future<RawResult> uploaded = upload_result->get_future().share();
  mission_->upload_mission_async(plan.items, [upload_result](const RawResult outcome) {
    upload_result->set_value(outcome);
  });
  require_protocol_success(wait_for_transfer(uploaded, is_cancelled,
    [this]() {return mission_->cancel_mission_upload();}, has_pending_transfer_, "Mission upload"),
    "Mission upload");

  if (is_cancelled()) {
    throw std::runtime_error("Mission canceled before readback");
  }
  const std::shared_ptr<std::promise<Readback>> readback_result = std::make_shared<std::promise<Readback>>();
  const std::shared_future<Readback> read = readback_result->get_future().share();
  mission_->download_mission_async([readback_result](const RawResult outcome, std::vector<MissionItem> items) {
    readback_result->set_value({outcome, std::move(items)});
  });
  const Readback readback = wait_for_transfer(read, is_cancelled,
    [this]() {return mission_->cancel_mission_download();}, has_pending_transfer_, "Mission readback");
  require_protocol_success(readback.first, "Mission readback");
  if (!matches_stored_mission(plan.items, readback.second)) {
    throw std::runtime_error("Stored PX4 mission differs from the uploaded route");
  }

  if (is_cancelled()) {
    throw std::runtime_error("Mission canceled before first-item selection");
  }
  const std::shared_ptr<std::promise<RawResult>> select_result = std::make_shared<std::promise<RawResult>>();
  const std::shared_future<RawResult> selected = select_result->get_future().share();
  const Clock::time_point selection_started_at = Clock::now();
  mission_->set_current_mission_item_async(0, [select_result](const RawResult outcome) {
    select_result->set_value(outcome);
  });
  require_protocol_success(wait_for_transfer(selected, is_cancelled, {}, has_pending_transfer_,
    "First mission item selection"), "First mission item selection");
  const Clock::time_point identity_deadline = Clock::now() + protocol_deadline;
  while (!is_cancelled() && system_->is_connected() && Clock::now() < identity_deadline) {
    {
      std::lock_guard<std::mutex> lock(route->mutex);
      if (route->is_uncertain) {
        throw std::runtime_error("MAVLink connection or upload identity changed during verification");
      }
      if (route->acknowledged_plan_id != 0U && route->received_at > selection_started_at &&
        route->current && route->current->plan_id == route->acknowledged_plan_id &&
        route->current->total == route->item_count && route->current->sequence == 0U &&
        (route->current->state == MISSION_STATE_NOT_STARTED || route->current->state == MISSION_STATE_PAUSED))
      {
        route->plan_id = route->acknowledged_plan_id;
        return route->plan_id;
      }
    }
    std::this_thread::sleep_for(protocol_poll_interval);
  }
  throw std::runtime_error("Mission verification did not confirm targeted plan ID and first item");
}

void OnboardMission::require_ready() const
{
  if (!route_ || !system_->is_connected()) {
    throw std::runtime_error("MAVLink mission binding is unavailable before startup");
  }
  std::lock_guard<std::mutex> lock(route_->mutex);
  if (!route_->is_ready(Clock::now())) {
    throw std::runtime_error("Stored PX4 mission identity or first item changed before startup");
  }
}

void OnboardMission::begin_execution()
{
  if (!route_ || !system_->is_connected()) {
    throw std::runtime_error("MAVLink mission binding is unavailable before mode entry");
  }
  std::lock_guard<std::mutex> lock(route_->mutex);
  if (!route_->is_ready(Clock::now()) || route_->has_started) {
    throw std::runtime_error("Stored PX4 mission identity or first item changed before mode entry");
  }
  route_->has_started = true;
}

std::int32_t OnboardMission::current_item() const
{
  if (!route_ || !system_->is_connected()) {
    throw std::runtime_error("PX4 mission monitoring lost the bound MAVLink connection");
  }
  std::lock_guard<std::mutex> lock(route_->mutex);
  const MissionProgress & progress = route_->progress;
  if (route_->is_uncertain || progress.phase == MissionProgressPhase::Uncertain) {
    std::ostringstream diagnostic;
    diagnostic << "PX4 mission progress is inconsistent with stored plan " << route_->plan_id;
    if (route_->current) {
      diagnostic << ", received plan " << route_->current->plan_id << " with item " <<
        route_->current->sequence << '/' << route_->current->total << " and state " <<
        static_cast<unsigned int>(route_->current->state);
    }
    throw std::runtime_error(diagnostic.str());
  }
  if (Clock::now() - route_->received_at > current_message_timeout) {
    throw std::runtime_error("PX4 mission progress expired for stored plan " + std::to_string(route_->plan_id));
  }
  return progress.phase == MissionProgressPhase::Complete ? route_->item_count : progress.selected_item;
}

void OnboardMission::end_execution()
{
  if (upload_ack_handle_.valid()) {
    listener_->unsubscribe_message(upload_ack_handle_);
    upload_ack_handle_ = {};
  }
  if (mission_current_handle_.valid()) {
    listener_->unsubscribe_message(mission_current_handle_);
    mission_current_handle_ = {};
  }
  if (connection_handle_.valid()) {
    system_->unsubscribe_is_connected(connection_handle_);
    connection_handle_ = {};
  }
  route_.reset();
}

}  // namespace vehicle_control
