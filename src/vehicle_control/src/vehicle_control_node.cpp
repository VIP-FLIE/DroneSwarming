// Copyright 2026 DroneSwarming maintainers.
#include "vehicle_control/vehicle_control_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include <swarm_geometry/site_profile.hpp>

namespace vehicle_control
{
namespace
{

constexpr std::uint8_t command_accepted = 0;
constexpr int maximum_command_attempts = 3;
constexpr std::chrono::milliseconds worker_poll_interval(50);
constexpr std::chrono::milliseconds feedback_interval(200);
constexpr double minimum_setpoint_rate_hz = 2.0;
constexpr double maximum_setpoint_rate_hz = 100.0;
constexpr double prestream_duration_sec = 1.1;
constexpr double minimum_land_freshness_sec = 2.0;
constexpr double minimum_telemetry_timeout_sec = 0.05;
constexpr double maximum_telemetry_timeout_sec = 5.0;
constexpr double maximum_transition_wait_sec = 60.0;
constexpr float auto_custom_mode = 4.0F;
constexpr float auto_loiter_sub_mode = 3.0F;
constexpr float custom_mode_enabled = 1.0F;
constexpr float disarm_command_value = 0.0F;

/// Checks that all three position coordinates are finite.
bool is_finite_position(const Position & position)
{
  return std::isfinite(position[0]) && std::isfinite(position[1]) && std::isfinite(position[2]);
}

/// Builds a steady-clock deadline duration_sec into the future.
std::chrono::steady_clock::time_point deadline_after(const double duration_sec)
{
  return std::chrono::steady_clock::now() +
         std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(duration_sec));
}

/// Returns the PX4 command acknowledgment result name for action error messages.
std::string command_acknowledgement_result_name(const std::uint8_t result)
{
  using VehicleCommandAck = px4_msgs::msg::VehicleCommandAck;
  switch (result) {
    case VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED:
      return "accepted";
    case VehicleCommandAck::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED:
      return "temporarily rejected";
    case VehicleCommandAck::VEHICLE_CMD_RESULT_DENIED:
      return "denied";
    case VehicleCommandAck::VEHICLE_CMD_RESULT_UNSUPPORTED:
      return "unsupported";
    case VehicleCommandAck::VEHICLE_CMD_RESULT_FAILED:
      return "failed";
    case VehicleCommandAck::VEHICLE_CMD_RESULT_IN_PROGRESS:
      return "in progress";
    case VehicleCommandAck::VEHICLE_CMD_RESULT_CANCELLED:
      return "cancelled";
    default:
      return "unknown";
  }
}

}  // namespace

VehicleControlNode::VehicleControlNode()
: Node("vehicle_control")
{
  enable_flight_commands_ = declare_parameter<bool>("enable_flight_commands", false);
  const std::string topic_prefix = declare_parameter<std::string>("px4_topic_prefix", "/fmu");
  const std::int64_t configured_system_id = declare_parameter<std::int64_t>("px4_system_id", 1);
  vehicle_id_ = declare_parameter<std::string>("vehicle_id", "");
  if (vehicle_id_.empty()) {
    vehicle_id_ = get_namespace() == std::string("/") ? "uav_1" :
      std::string(get_namespace()).substr(1);
    std::replace(vehicle_id_.begin(), vehicle_id_.end(), '/', '_');
  }
  if (!std::regex_match(vehicle_id_, std::regex("[A-Za-z][A-Za-z0-9_-]{0,63}"))) {
    throw std::invalid_argument("invalid application vehicle_id");
  }
  const std::string site_profile = declare_parameter<std::string>(
    "site_profile", std::string(swarm_geometry::solo_site::site_profile));
  if (site_profile != swarm_geometry::solo_site::site_profile) {
    throw std::invalid_argument("unrecognized geographic site_profile: " + site_profile);
  }
  setpoint_rate_hz_ = declare_parameter<double>("setpoint_rate_hz", 20.0);
  telemetry_timeout_sec_ = declare_parameter<double>("telemetry_timeout_sec", 1.0);
  command_ack_timeout_sec_ = declare_parameter<double>("command_ack_timeout_sec", 2.0);
  transition_timeout_sec_ = declare_parameter<double>("transition_timeout_sec", 5.0);

  if (configured_system_id < 1 || configured_system_id > 255) {
    throw std::invalid_argument("px4_system_id must be between 1 and 255");
  }
  px4_system_id_ = static_cast<std::uint8_t>(configured_system_id);
  if (!std::isfinite(setpoint_rate_hz_) || setpoint_rate_hz_ < minimum_setpoint_rate_hz ||
    setpoint_rate_hz_ > maximum_setpoint_rate_hz)
  {
    throw std::invalid_argument("setpoint_rate_hz must be between 2 and 100");
  }
  if (!std::isfinite(telemetry_timeout_sec_) ||
    telemetry_timeout_sec_ < minimum_telemetry_timeout_sec ||
    telemetry_timeout_sec_ > maximum_telemetry_timeout_sec)
  {
    throw std::invalid_argument("telemetry_timeout_sec must be between 0.05 and 5 seconds");
  }
  if (!std::isfinite(command_ack_timeout_sec_) || command_ack_timeout_sec_ <= 0.0 ||
    command_ack_timeout_sec_ > maximum_transition_wait_sec ||
    !std::isfinite(transition_timeout_sec_) || transition_timeout_sec_ <= 0.0 ||
    transition_timeout_sec_ > maximum_transition_wait_sec)
  {
    throw std::invalid_argument(
            "command acknowledgement and transition timeouts must be positive and at most 60 seconds");
  }

  px4_adapter_ = std::make_shared<Px4Adapter>(
    *this, topic_prefix, px4_system_id_, std::chrono::duration<double>(telemetry_timeout_sec_));
  state_publisher_ = create_publisher<swarm_interfaces::msg::VehicleState>("vehicle_state", 10);
  control_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(1.0 / setpoint_rate_hz_)),
    std::bind(&VehicleControlNode::publish_control_setpoint, this));
  state_timer_ = create_wall_timer(
    std::chrono::milliseconds(100), std::bind(&VehicleControlNode::publish_state, this));

  takeoff_server_ = rclcpp_action::create_server<Takeoff>(
    this, "vehicle_control/takeoff",
    [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Takeoff::Goal> goal) {
      const bool is_valid = goal->use_geographic_target && std::isfinite(goal->timeout_sec) &&
        goal->timeout_sec > 0.0F && static_cast<double>(goal->timeout_sec) <=
        swarm_geometry::solo_site::maximum_takeoff_timeout_sec;
      return is_valid && reserve_goal(GoalKind::Takeoff,
        swarm_geometry::from_message(goal->geographic_target)) ?
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
    },
    [](const std::shared_ptr<TakeoffHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this](const std::shared_ptr<TakeoffHandle> handle) {
      {
        std::lock_guard<std::mutex> lock(control_mutex_);
        stream_requested_ = true;
      }
      enqueue([this, handle]() {execute_geographic_takeoff(handle);});
    });

  navigation_server_ = rclcpp_action::create_server<NavigateTo>(
    this, "vehicle_control/navigate_to",
    [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateTo::Goal> goal) {
      const bool is_valid = goal->use_geographic_target && !goal->look_at_target &&
        std::isfinite(goal->timeout_sec) && goal->timeout_sec > 0.0F &&
        static_cast<double>(goal->timeout_sec) <= swarm_geometry::solo_site::maximum_goto_timeout_sec;
      return is_valid && reserve_goal(GoalKind::Navigate,
        swarm_geometry::from_message(goal->geographic_target)) ?
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
    },
    [](const std::shared_ptr<NavigateHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this](const std::shared_ptr<NavigateHandle> handle) {
      enqueue([this, handle]() {execute_geographic_navigation(handle);});
    });

  hold_server_ = rclcpp_action::create_server<HoldGeographic>(
    this, "vehicle_control/hold_geographic",
    [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const HoldGeographic::Goal> goal) {
      const double duration_sec = static_cast<double>(goal->duration_sec);
      const double timeout_sec = static_cast<double>(goal->timeout_sec);
      const bool is_valid = std::isfinite(duration_sec) && duration_sec > 0.0 &&
        std::isfinite(timeout_sec) &&
        timeout_sec >= duration_sec + swarm_geometry::solo_site::settling_duration_sec &&
        timeout_sec <= swarm_geometry::solo_site::maximum_hold_timeout_sec;
      return is_valid && reserve_goal(
        GoalKind::Hold, swarm_geometry::from_message(goal->geographic_target)) ?
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
    },
    [](const std::shared_ptr<HoldHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this](const std::shared_ptr<HoldHandle> handle) {
      enqueue([this, handle]() {execute_geographic_hold(handle);});
    });

  land_server_ = rclcpp_action::create_server<Land>(
    this, "vehicle_control/land",
    [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Land::Goal> goal) {
      if (goal->use_geographic_target) {
        const bool is_valid = std::isfinite(goal->timeout_sec) && goal->timeout_sec > 0.0F &&
          static_cast<double>(goal->timeout_sec) <= swarm_geometry::solo_site::maximum_land_timeout_sec;
        return is_valid && reserve_goal(
          GoalKind::Land, swarm_geometry::from_message(goal->geographic_target)) ?
          rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
      }
      if (!std::isfinite(goal->timeout_sec) || goal->timeout_sec < 0.0F) {
        RCLCPP_WARN(
          get_logger(), "Rejecting landing: timeout must be finite and nonnegative "
          "(timeout=%.2f s)", static_cast<double>(goal->timeout_sec));
        return rclcpp_action::GoalResponse::REJECT;
      }
      return reserve_goal(GoalKind::Land) ?
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
    },
    [this](const std::shared_ptr<LandHandle>) {
      std::lock_guard<std::mutex> lock(control_mutex_);
      return landing_command_started_ ? rclcpp_action::CancelResponse::REJECT :
        rclcpp_action::CancelResponse::ACCEPT;
    },
    [this](const std::shared_ptr<LandHandle> handle) {
      enqueue([this, handle]() {
        if (handle->get_goal()->use_geographic_target) {
          execute_geographic_land(handle);
        } else {
          execute_land(handle);
        }
      });
    });

  worker_thread_ = std::thread(&VehicleControlNode::worker_loop, this);
  RCLCPP_INFO(
    get_logger(), "PX4 adapter uses %s; flight actions are %s.",
    normalize_px4_topic_prefix(topic_prefix).c_str(),
    enable_flight_commands_ ? "enabled" : "disabled");
}

VehicleControlNode::~VehicleControlNode()
{
  {
    std::lock_guard<std::mutex> lock(worker_mutex_);
    worker_stopping_ = true;
  }
  worker_condition_.notify_all();
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
}

bool VehicleControlNode::reserve_goal(
  const GoalKind kind, const std::optional<GlobalPosition> target)
{
  if (!enable_flight_commands_) {
    RCLCPP_WARN(get_logger(), "Rejecting goal: flight commands are disabled");
    return false;
  }
  const VehicleTelemetry telemetry = px4_adapter_->telemetry();
  std::lock_guard<std::mutex> lock(control_mutex_);
  if (goal_active_) {
    RCLCPP_WARN(get_logger(), "Rejecting goal: another flight goal is active");
    return false;
  }
  if (target) {
    if (!can_reserve_geographic(kind, *target, telemetry)) {
      RCLCPP_WARN(get_logger(), "Rejecting goal: geographic envelope or PX4 authority is invalid");
      return false;
    }
  } else if (kind != GoalKind::Land || geographic_motion_ ||
    !has_fresh_control_telemetry(telemetry, true) || (!telemetry.armed && !telemetry.landed))
  {
    RCLCPP_WARN(get_logger(), "Rejecting explicit landing: incompatible authority or PX4 state");
    return false;
  }

  if (kind == GoalKind::Takeoff) {
    const GlobalPosition start = *geographic_position(telemetry);
    const Position position_site = *swarm_geometry::global_to_enu(
      start, GlobalPosition{
        swarm_geometry::solo_site::pad_latitude_deg, swarm_geometry::solo_site::pad_longitude_deg,
        swarm_geometry::solo_site::pad_altitude_amsl_m});
    geographic_motion_ = GeographicMotion{
      start, position_site, {}, start, telemetry.source_sample_time_usec, telemetry.source_epoch,
      std::chrono::steady_clock::now(), telemetry.navigation_state, false, false};
    stream_seen_armed_ = false;
  }
  goal_active_ = true;
  reserved_source_epoch_ = telemetry.source_epoch;
  return true;
}

bool VehicleControlNode::has_fresh_control_telemetry(
  const VehicleTelemetry & telemetry, const bool require_land_state) const
{
  const std::chrono::steady_clock::time_point current_time = std::chrono::steady_clock::now();
  const std::function<bool(const std::chrono::steady_clock::time_point &, double)> is_recent =
    [&current_time](
      const std::chrono::steady_clock::time_point & received, const double timeout_sec) {
      const std::chrono::steady_clock::duration age = current_time - received;
      return age >= std::chrono::steady_clock::duration::zero() &&
             age <= std::chrono::duration<double>(timeout_sec);
    };
  return has_fresh_position(telemetry) && telemetry.has_status &&
         is_recent(telemetry.status_received, telemetry_timeout_sec_) &&
         (!require_land_state ||
         (telemetry.has_land_state && is_recent(
           telemetry.land_state_received, std::max(telemetry_timeout_sec_, minimum_land_freshness_sec))));
}

bool VehicleControlNode::has_fresh_position(const VehicleTelemetry & telemetry) const
{
  const std::chrono::steady_clock::duration age =
    std::chrono::steady_clock::now() - telemetry.position_received;
  return telemetry.has_position && telemetry.position_valid &&
         is_finite_position(telemetry.position_enu) &&
         age >= std::chrono::steady_clock::duration::zero() &&
         age <= std::chrono::duration<double>(telemetry_timeout_sec_);
}

bool VehicleControlNode::wait_until(
  const std::function<bool(const VehicleTelemetry &)> & predicate,
  const std::chrono::steady_clock::time_point & deadline,
  const std::function<bool()> & is_cancelled, const bool require_land_state,
  std::string & failure_message)
{
  while (std::chrono::steady_clock::now() < deadline) {
    if (is_cancelled()) {
      failure_message = "goal canceled";
      return false;
    }
    const VehicleTelemetry telemetry = px4_adapter_->telemetry();
    if (!has_fresh_control_telemetry(telemetry, require_land_state)) {
      failure_message = "PX4 telemetry became stale or invalid";
      return false;
    }
    if (predicate(telemetry)) {
      return true;
    }
    std::this_thread::sleep_for(worker_poll_interval);
  }

  failure_message = "transition timed out";
  return false;
}

bool VehicleControlNode::wait_for_command_acknowledgement(
  const std::uint32_t command, const std::uint64_t generation,
  const std::chrono::steady_clock::time_point & deadline,
  const std::function<bool()> & is_cancelled, std::string & failure_message)
{
  while (std::chrono::steady_clock::now() < deadline) {
    if (is_cancelled()) {
      failure_message = "goal canceled";
      return false;
    }
    const std::optional<CommandAcknowledgement> acknowledgement =
      px4_adapter_->acknowledgement_after(command, generation);
    if (acknowledgement) {
      if (acknowledgement->result != command_accepted) {
        failure_message = "PX4 command acknowledgement result=" +
          std::to_string(acknowledgement->result) + " (" +
          command_acknowledgement_result_name(acknowledgement->result) + "), result_param1=" +
          std::to_string(acknowledgement->result_parameter_1) + ", result_param2=" +
          std::to_string(acknowledgement->result_parameter_2);
        return false;
      }
      return true;
    }
    std::this_thread::sleep_for(worker_poll_interval);
  }
  failure_message = "command acknowledgement timed out";
  return false;
}

bool VehicleControlNode::request_transition(
  const std::string & transition_name, const std::uint32_t command,
  const float parameter_1, const float parameter_2, const float parameter_3,
  const std::function<bool(const VehicleTelemetry &)> & predicate,
  const std::function<bool()> & is_cancelled, std::string & failure_message,
  const std::chrono::steady_clock::time_point deadline)
{
  RCLCPP_INFO(
    get_logger(), "Requesting PX4 %s transition (command=%u, max_attempts=%d)",
    transition_name.c_str(), static_cast<unsigned int>(command), maximum_command_attempts);
  for (int attempt = 0; attempt < maximum_command_attempts; ++attempt) {
    if (std::chrono::steady_clock::now() >= deadline) {
      failure_message = "goal deadline elapsed before PX4 " + transition_name;
      return false;
    }
    if (is_cancelled()) {
      failure_message = "goal canceled before requesting PX4 " + transition_name + " transition";
      return false;
    }
    RCLCPP_DEBUG(
      get_logger(), "Publishing PX4 %s command attempt %d/%d", transition_name.c_str(),
      attempt + 1, maximum_command_attempts);
    const std::int64_t timestamp_us = get_clock()->now().nanoseconds() / 1000;
    const std::uint64_t generation = px4_adapter_->publish_vehicle_command(
      command, parameter_1, parameter_2, parameter_3, timestamp_us);
    const std::chrono::steady_clock::time_point acknowledgement_deadline =
      std::min(deadline, deadline_after(command_ack_timeout_sec_));
    if (!wait_for_command_acknowledgement(
        command, generation, acknowledgement_deadline, is_cancelled, failure_message))
    {
      if (failure_message == "command acknowledgement timed out") {
        if (attempt + 1 == maximum_command_attempts) {
          failure_message = "PX4 did not acknowledge " + transition_name + " transition (command " +
            std::to_string(command) + ") after " + std::to_string(maximum_command_attempts) +
            " attempts";
          RCLCPP_ERROR(get_logger(), "%s", failure_message.c_str());
          return false;
        }
        RCLCPP_WARN(
          get_logger(), "No PX4 acknowledgement for %s (command=%u, attempt=%d/%d); retrying",
          transition_name.c_str(), static_cast<unsigned int>(command), attempt + 1,
          maximum_command_attempts);
        continue;
      }
      if (failure_message != "goal canceled") {
        failure_message = "PX4 did not accept " + transition_name + " transition (command " +
          std::to_string(command) + "): " + failure_message;
        RCLCPP_ERROR(get_logger(), "%s", failure_message.c_str());
      } else {
        failure_message = "goal canceled while waiting for PX4 " + transition_name +
          " acknowledgement";
      }
      return false;
    }
    RCLCPP_INFO(
      get_logger(), "PX4 acknowledged %s command (command=%u, attempt=%d/%d)",
      transition_name.c_str(), static_cast<unsigned int>(command), attempt + 1,
      maximum_command_attempts);

    const std::chrono::steady_clock::time_point transition_deadline =
      std::min(deadline, deadline_after(transition_timeout_sec_));
    if (wait_until(predicate, transition_deadline, is_cancelled, false, failure_message)) {
      RCLCPP_INFO(
        get_logger(), "PX4 confirmed %s transition (command=%u)", transition_name.c_str(),
        static_cast<unsigned int>(command));
      return true;
    }
    if (failure_message != "transition timed out") {
      if (failure_message != "goal canceled") {
        failure_message = "PX4 " + transition_name + " transition failed: " + failure_message;
        RCLCPP_ERROR(get_logger(), "%s", failure_message.c_str());
      } else {
        failure_message = "goal canceled while waiting for PX4 " + transition_name + " transition";
      }
      return false;
    }
    if (attempt + 1 == maximum_command_attempts) {
      failure_message = "PX4 acknowledged " + transition_name + " transition command " +
        std::to_string(command) + " but telemetry did not confirm the transition after " +
        std::to_string(maximum_command_attempts) + " attempts";
      RCLCPP_ERROR(get_logger(), "%s", failure_message.c_str());
      return false;
    }
    RCLCPP_WARN(
      get_logger(), "PX4 acknowledged %s but telemetry did not confirm the transition within %.1f s; "
      "retrying (%d/%d)", transition_name.c_str(), transition_timeout_sec_, attempt + 1,
      maximum_command_attempts);
  }
  failure_message = "PX4 " + transition_name + " transition failed after bounded retries";
  return false;
}

bool VehicleControlNode::wait_for_prestream(
  const std::chrono::steady_clock::time_point & deadline,
  const std::function<bool()> & is_cancelled, std::string & failure_message)
{
  while (std::chrono::steady_clock::now() < deadline) {
    if (is_cancelled()) {
      failure_message = "goal canceled";
      return false;
    }
    if (!has_fresh_control_telemetry(px4_adapter_->telemetry(), false)) {
      failure_message = "PX4 telemetry became stale or invalid before Offboard entry";
      return false;
    }
    std::this_thread::sleep_for(worker_poll_interval);
  }
  return true;
}

void VehicleControlNode::publish_state()
{
  const VehicleTelemetry telemetry = px4_adapter_->telemetry();
  state_publisher_->publish(make_state(telemetry));
}

swarm_interfaces::msg::VehicleState VehicleControlNode::make_state(const VehicleTelemetry & telemetry)
{
  swarm_interfaces::msg::VehicleState state{};
  state.header.stamp = now();
  state.header.frame_id = "local_enu";
  state.position.x = telemetry.position_enu[0];
  state.position.y = telemetry.position_enu[1];
  state.position.z = telemetry.position_enu[2];
  state.velocity.x = telemetry.velocity_enu[0];
  state.velocity.y = telemetry.velocity_enu[1];
  state.velocity.z = telemetry.velocity_enu[2];
  state.position_valid = has_fresh_position(telemetry);
  state.velocity_valid = telemetry.velocity_valid && state.position_valid;
  state.yaw_rad = static_cast<float>(telemetry.yaw_enu_rad);
  state.yaw_valid = telemetry.yaw_valid && state.position_valid;
  state.setpoint_publication_count = telemetry.setpoint_publication_count;
  state.local_frame_revision = telemetry.local_frame_revision;
  state.vehicle_id = vehicle_id_;
  state.source_epoch = telemetry.source_epoch;
  state.source_sample_time_usec = telemetry.source_sample_time_usec;
  state.global_reference_valid = state.position_valid && geographic_reference(telemetry).has_value();
  if (has_fresh_geographic_state(telemetry)) {
    state.global_position_valid = true;
    state.global_position = swarm_geometry::to_message(*geographic_position(telemetry));
  }
  state.reference_latitude_deg = telemetry.reference_latitude_deg;
  state.reference_longitude_deg = telemetry.reference_longitude_deg;
  state.reference_altitude_amsl_m = telemetry.reference_altitude_amsl_m;
  const std::chrono::steady_clock::time_point current_time = std::chrono::steady_clock::now();
  const std::chrono::steady_clock::duration status_age = current_time - telemetry.status_received;
  const std::chrono::steady_clock::duration land_age = current_time - telemetry.land_state_received;
  const std::chrono::duration<double> freshness(telemetry_timeout_sec_);
  state.armed = telemetry.has_status && status_age <= freshness && telemetry.armed;
  state.offboard = telemetry.has_status && status_age <= freshness && telemetry.offboard;
  const std::chrono::duration<double> land_freshness(
    std::max(telemetry_timeout_sec_, minimum_land_freshness_sec));
  state.landed = telemetry.has_land_state && land_age <= land_freshness && telemetry.landed;
  state.battery_available = telemetry.battery_available;
  state.battery_percentage = telemetry.battery_percentage;
  return state;
}

void VehicleControlNode::publish_control_setpoint()
{
  const VehicleTelemetry telemetry = px4_adapter_->telemetry();
  std::lock_guard<std::mutex> lock(control_mutex_);
  if (!enable_flight_commands_ || !stream_requested_ || is_stopping()) {
    return;
  }
  if (!geographic_motion_ || !has_fresh_control_telemetry(telemetry, false) ||
    telemetry.failsafe || telemetry.source_epoch != geographic_motion_->source_epoch ||
    (stream_mode_established_ && !telemetry.offboard) || (stream_seen_armed_ && !telemetry.armed))
  {
    RCLCPP_WARN(get_logger(), "Withdrawing Offboard stream after loss of telemetry or authority");
    revoke_stream();
    return;
  }
  stream_seen_armed_ = stream_seen_armed_ || telemetry.armed;
  const GeographicMotion & motion = *geographic_motion_;
  if (!stream_mode_established_ &&
    telemetry.navigation_state != motion.initial_navigation_state &&
    (!motion.offboard_entry_requested || !telemetry.offboard))
  {
    RCLCPP_WARN(get_logger(), "PX4 changed mode during geographic prestream");
    revoke_stream();
    return;
  }
  if (telemetry.armed && !motion.arming_requested) {
    RCLCPP_WARN(get_logger(), "PX4 armed before the geographic startup requested arming");
    revoke_stream();
    return;
  }
  stream_mode_established_ = stream_mode_established_ ||
    (motion.offboard_entry_requested && telemetry.offboard);
  const std::optional<Position> paced = geographic_setpoint(telemetry);
  if (!paced) {
    RCLCPP_WARN(
      get_logger(), "Withdrawing Offboard stream after invalid geographic projection or motion");
    revoke_stream();
    return;
  }
  const std::int64_t timestamp_us = get_clock()->now().nanoseconds() / 1000;
  px4_adapter_->publish_position_setpoint(*paced, timestamp_us);
}

void VehicleControlNode::finish_goal()
{
  const VehicleTelemetry telemetry = px4_adapter_->telemetry();
  std::lock_guard<std::mutex> lock(control_mutex_);
  goal_active_ = false;
  landing_command_started_ = false;
  if (!has_fresh_control_telemetry(telemetry, false) || !telemetry.offboard ||
    !telemetry.armed || telemetry.failsafe)
  {
    revoke_stream();
  }
}

bool VehicleControlNode::is_stopping() const
{
  return worker_stopping_.load() || !rclcpp::ok();
}

void VehicleControlNode::enqueue(std::function<void()> job)
{
  {
    std::lock_guard<std::mutex> lock(worker_mutex_);
    worker_jobs_.push_back(std::move(job));
  }
  worker_condition_.notify_one();
}

void VehicleControlNode::worker_loop()
{
  for (;;) {
    std::function<void()> job;
    {
      std::unique_lock<std::mutex> lock(worker_mutex_);
      worker_condition_.wait(lock, [this]() {return worker_stopping_ || !worker_jobs_.empty();});
      if (worker_stopping_ && worker_jobs_.empty()) {
        return;
      }
      job = std::move(worker_jobs_.front());
      worker_jobs_.pop_front();
    }
    try {
      job();
    } catch (const std::exception & exception) {
      RCLCPP_ERROR(get_logger(), "Unhandled flight-action error: %s", exception.what());
      finish_goal();
    }
  }
}

void VehicleControlNode::execute_land(const std::shared_ptr<LandHandle> & goal_handle)
{
  std::shared_ptr<Land::Result> result = std::make_shared<Land::Result>();
  result->landed = false;
  const std::shared_ptr<const Land::Goal> goal = goal_handle->get_goal();
  const double timeout = goal->timeout_sec == 0.0F ?
    transition_timeout_sec_ * 6.0 : static_cast<double>(goal->timeout_sec);
  const std::chrono::steady_clock::time_point deadline = deadline_after(timeout);
  const std::function<bool()> is_cancelled =
    [this, goal_handle]() {return goal_handle->is_canceling() || is_stopping();};
  const std::function<bool()> is_shutdown = [this]() {return is_stopping();};
  std::string failure_message;
  RCLCPP_INFO(get_logger(), "Starting landing action (timeout=%.1f s)", timeout);

  try {
    VehicleTelemetry telemetry = px4_adapter_->telemetry();
    if (is_cancelled()) {
      failure_message = "goal canceled";
      throw std::runtime_error(failure_message);
    }
    {
      std::lock_guard<std::mutex> lock(control_mutex_);
      landing_command_started_ = true;
    }
    if (!telemetry.landed) {
      const bool already_in_auto_land =
        telemetry.navigation_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LAND;
      if (!already_in_auto_land && !request_transition(
          "Auto Land mode",
          px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND, 0.0F, 0.0F, 0.0F,
          [](const VehicleTelemetry & current) {
            return current.navigation_state ==
                   px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LAND;
          }, is_cancelled, failure_message))
      {
        throw std::runtime_error(failure_message);
      }

      while (std::chrono::steady_clock::now() < deadline) {
        if (is_cancelled()) {
          failure_message = "goal canceled during landing";
          throw std::runtime_error(failure_message);
        }
        telemetry = px4_adapter_->telemetry();
        if (!has_fresh_control_telemetry(telemetry, true)) {
          failure_message = "PX4 telemetry became stale or invalid during landing";
          throw std::runtime_error(failure_message);
        }
        std::shared_ptr<Land::Feedback> feedback = std::make_shared<Land::Feedback>();
        feedback->status = telemetry.landed ? "landed" : "PX4 landing in progress";
        goal_handle->publish_feedback(feedback);
        if (telemetry.landed) {
          break;
        }
        std::this_thread::sleep_for(feedback_interval);
      }
      if (!telemetry.landed) {
        failure_message = "landing timed out before PX4 reported landed";
        throw std::runtime_error(failure_message);
      }
    }

    telemetry = px4_adapter_->telemetry();
    if (!has_fresh_control_telemetry(telemetry, true) || !telemetry.landed) {
      throw std::runtime_error("PX4 landing confirmation became stale");
    }
    if (telemetry.armed && !request_transition(
        "disarming after landing",
        px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM,
        disarm_command_value, 0.0F, 0.0F,
        [](const VehicleTelemetry & current) {return !current.armed;},
        is_shutdown, failure_message))
    {
      throw std::runtime_error(failure_message);
    }

    telemetry = px4_adapter_->telemetry();
    const bool already_in_auto_loiter = telemetry.navigation_state ==
      px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
    if (!already_in_auto_loiter && !request_transition(
        "Auto Loiter hold",
        px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE,
        custom_mode_enabled, auto_custom_mode, auto_loiter_sub_mode,
        [](const VehicleTelemetry & current) {
          return current.navigation_state ==
                 px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
        }, is_shutdown, failure_message))
    {
      throw std::runtime_error(failure_message);
    }

    if (!wait_until(
        [](const VehicleTelemetry & current) {
          return current.landed && !current.armed && !current.offboard &&
                 current.navigation_state ==
                 px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
        }, deadline_after(transition_timeout_sec_), is_shutdown, true, failure_message))
    {
      throw std::runtime_error("PX4 did not confirm landed, disarmed Auto Loiter: " +
        failure_message);
    }
    result->success = true;
    result->landed = true;
    result->message = "PX4 reported landed, disarmed, and in Auto Loiter";
    RCLCPP_INFO(get_logger(), "Landing succeeded: landed, disarmed, and in Auto Loiter");
    goal_handle->succeed(result);
    finish_goal();
  } catch (const std::exception & exception) {
    result->success = false;
    const VehicleTelemetry telemetry = px4_adapter_->telemetry();
    result->landed = telemetry.landed;
    const double altitude_m = telemetry.position_valid &&
      is_finite_position(telemetry.position_enu) ? telemetry.position_enu[2] :
      std::numeric_limits<double>::quiet_NaN();
    std::ostringstream diagnostic;
    diagnostic << exception.what() << " (armed=" << (telemetry.armed ? "true" : "false")
               << ", offboard=" << (telemetry.offboard ? "true" : "false")
               << ", landed=" << (telemetry.landed ? "true" : "false")
               << ", auto_loiter=" << (telemetry.navigation_state ==
      px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER ? "true" : "false")
               << ", altitude=" << altitude_m
               << " m, position_valid=" << (telemetry.position_valid ? "true" : "false")
               << ", nav_state=" << static_cast<unsigned int>(telemetry.navigation_state)
               << ", timeout=" << timeout << " s)";
    result->message = diagnostic.str();
    const bool was_cancelled = is_cancelled();
    if (was_cancelled) {
      RCLCPP_WARN(get_logger(), "Landing canceled: %s", result->message.c_str());
      goal_handle->canceled(result);
    } else {
      RCLCPP_ERROR(get_logger(), "Landing failed: %s", result->message.c_str());
      goal_handle->abort(result);
    }
    finish_goal();
  }
}

}  // namespace vehicle_control
