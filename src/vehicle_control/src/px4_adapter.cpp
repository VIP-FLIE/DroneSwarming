// Copyright 2026 DroneSwarming maintainers.
#include "vehicle_control/px4_adapter.hpp"

#include "vehicle_control/controller_identity.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <future>
#include <limits>
#include <stdexcept>
#include <utility>

#include <px4_msgs/msg/battery_status.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_global_position.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/srv/vehicle_command.hpp>

#include "swarm_geometry/geography.hpp"

namespace vehicle_control
{
namespace
{

using SteadyClock = std::chrono::steady_clock;
using Timeout = std::chrono::duration<double>;
using PublisherId = std::array<std::uint8_t, RMW_GID_STORAGE_SIZE>;

// LandDetector and the DDS BatteryStatus mapping allow one-second publication intervals.
constexpr std::chrono::seconds slow_stream_timeout(2);
constexpr std::chrono::milliseconds minimum_confirmation_interval(5);
constexpr std::uint64_t unix_year_2000_us = 946684800000000ULL;
constexpr std::size_t acknowledgement_history_depth = 16;
constexpr std::uint8_t command_requester_system = 255;
constexpr std::uint8_t command_requester_component = 1;
constexpr std::uint8_t autopilot_component = 1;
using Px4Command = px4_msgs::msg::VehicleCommand;
using Px4Acknowledgement = px4_msgs::msg::VehicleCommandAck;
using Px4CommandService = px4_msgs::srv::VehicleCommand;
using Px4CommandClient = rclcpp::Client<Px4CommandService>;
constexpr std::array<std::uint32_t, 5> supported_commands{
  Px4Command::VEHICLE_CMD_COMPONENT_ARM_DISARM, Px4Command::VEHICLE_CMD_DO_SET_MODE,
  Px4Command::VEHICLE_CMD_NAV_LAND, Px4Command::VEHICLE_CMD_DO_ORBIT,
  Px4Command::VEHICLE_CMD_NAV_TAKEOFF};

struct PendingCommand
{
  std::uint32_t command;
  CommandExchange exchange;
  bool has_previous_send;
  std::optional<CommandAcknowledgement> acknowledgement;
  std::optional<Px4CommandClient::FutureAndRequestId> service_request{};
};

bool fits_px4_float(const double value)
{
  return std::abs(value) <= static_cast<double>(std::numeric_limits<float>::max());
}

struct IncomingObservation
{
  TelemetryObservation timing;
  PublisherId publisher;
};

struct StreamHistory
{
  std::optional<IncomingObservation> accepted;
  std::optional<IncomingObservation> candidate;
};

/// Checks both publication order and estimator sample order where available.
bool advances(const TelemetryObservation & current, const TelemetryObservation & previous)
{
  return current.source_timestamp_us > previous.source_timestamp_us &&
         (!current.sample_timestamp_us || !previous.sample_timestamp_us ||
         *current.sample_timestamp_us > *previous.sample_timestamp_us);
}

/// Bounds clock discontinuity and backlog using elapsed time on the local steady clock.
Timeout source_lead(const TelemetryObservation & current, const TelemetryObservation & previous)
{
  const double source_elapsed_us = current.source_timestamp_us >= previous.source_timestamp_us ?
    static_cast<double>(current.source_timestamp_us - previous.source_timestamp_us) :
    -static_cast<double>(previous.source_timestamp_us - current.source_timestamp_us);
  return std::chrono::duration<double, std::micro>(source_elapsed_us) -
         (current.received - previous.received);
}

/// Rejects retained DDS data and, with XRCE time synchronization, aged PX4 publications.
bool is_recent_publication(const IncomingObservation & incoming, const Timeout timeout)
{
  const std::int64_t wall_now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  const std::int64_t tolerance_us =
    std::chrono::duration_cast<std::chrono::microseconds>(timeout).count();
  const std::int64_t wall_now_us = wall_now_ns / 1000;
  if (incoming.timing.dds_timestamp_ns > 0 &&
    (incoming.timing.dds_timestamp_ns / 1000 < wall_now_us - tolerance_us ||
    incoming.timing.dds_timestamp_ns / 1000 > wall_now_us + tolerance_us))
  {
    return false;
  }
  const std::uint64_t source_us = incoming.timing.source_timestamp_us;
  if (source_us >= unix_year_2000_us &&
    (source_us < static_cast<std::uint64_t>(wall_now_us - tolerance_us) ||
    source_us > static_cast<std::uint64_t>(wall_now_us + tolerance_us)))
  {
    return false;
  }
  const std::optional<std::uint64_t> sample_us = incoming.timing.sample_timestamp_us;
  return source_us != 0 && (!sample_us || (*sample_us <= source_us &&
         source_us - *sample_us <= static_cast<std::uint64_t>(tolerance_us)));
}

/// Returns best-effort QoS settings for PX4 streaming topics.
rclcpp::QoS px4_stream_qos()
{
  return rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().transient_local();
}

/// Returns reliable QoS settings for PX4 command topics.
rclcpp::QoS px4_command_qos()
{
  return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
}

/// Classifies the PX4 result while preserving unknown protocol values for diagnostics.
CommandAcknowledgementKind acknowledgement_kind(const std::uint8_t result)
{
  switch (result) {
    case Px4Acknowledgement::VEHICLE_CMD_RESULT_ACCEPTED:
      return CommandAcknowledgementKind::Accepted;
    case Px4Acknowledgement::VEHICLE_CMD_RESULT_IN_PROGRESS:
      return CommandAcknowledgementKind::InProgress;
    case Px4Acknowledgement::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED:
    case Px4Acknowledgement::VEHICLE_CMD_RESULT_DENIED:
    case Px4Acknowledgement::VEHICLE_CMD_RESULT_UNSUPPORTED:
    case Px4Acknowledgement::VEHICLE_CMD_RESULT_FAILED:
    case Px4Acknowledgement::VEHICLE_CMD_RESULT_CANCELLED:
      return CommandAcknowledgementKind::Rejected;
    default:
      return CommandAcknowledgementKind::Unknown;
  }
}

}  // namespace

bool TelemetryObservation::is_fresh(const SteadyClock::time_point now, const Timeout timeout)
const noexcept
{
  return source_timestamp_us != 0U && received <= now && now - received <= timeout;
}

/// Owns PX4 endpoints and decodes subscribed messages into telemetry.
struct Px4Adapter::Implementation
{
  /// Creates publishers and subscriptions under the normalized PX4 prefix.
  Implementation(
    rclcpp::Node & node, const std::string & prefix,
    const std::uint8_t configured_system_id, const Timeout configured_timeout,
    const bool require_verified_identity, const Px4CommandTransport command_transport)
  : timeout(configured_timeout), slow_timeout(std::max(timeout, Timeout(slow_stream_timeout))),
    system_id(configured_system_id), require_verified_status_identity(require_verified_identity),
    logger(node.get_logger())
  {
    // A reconnecting PX4 reader must never receive a retained control target.
    const rclcpp::QoS setpoint_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    offboard_mode_publisher = node.create_publisher<px4_msgs::msg::OffboardControlMode>(
      prefix + "/in/offboard_control_mode", setpoint_qos);
    setpoint_publisher = node.create_publisher<px4_msgs::msg::TrajectorySetpoint>(
      prefix + "/in/trajectory_setpoint", setpoint_qos);
    local_position_subscription = node.create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      prefix + "/out/vehicle_local_position_v1", px4_stream_qos(),
      [this](const px4_msgs::msg::VehicleLocalPosition & message, const rclcpp::MessageInfo & info) {
        std::lock_guard<std::mutex> lock(mutex);
        const bool is_first_observation = telemetry.local_observation.source_timestamp_us == 0U;
        if (!accept(local_history, telemetry.local_observation, message.timestamp,
          message.timestamp_sample, info, timeout))
        {
          return;
        }
        const bool has_frame_changed = is_first_observation ||
          message.ref_timestamp != telemetry.reference_timestamp ||
          message.xy_reset_counter != telemetry.xy_reset_counter ||
          message.z_reset_counter != telemetry.z_reset_counter ||
          message.xy_global != telemetry.xy_global || message.z_global != telemetry.z_global ||
          (message.xy_global &&
          (message.ref_lat != telemetry.reference_latitude_deg ||
          message.ref_lon != telemetry.reference_longitude_deg)) ||
          (message.z_global &&
          static_cast<double>(message.ref_alt) != telemetry.reference_altitude_amsl_m);
        if (has_frame_changed) {
          ++telemetry.local_frame_revision;
        }
        if (is_first_observation || message.heading_reset_counter != telemetry.heading_reset_counter) {
          ++telemetry.heading_revision;
        }
        telemetry.heading_reset_counter = message.heading_reset_counter;
        telemetry.position_enu = ned_to_enu({
          static_cast<double>(message.x), static_cast<double>(message.y),
          static_cast<double>(message.z)});
        telemetry.velocity_enu = ned_to_enu({
          static_cast<double>(message.vx), static_cast<double>(message.vy),
          static_cast<double>(message.vz)});
        telemetry.position_valid = message.xy_valid && message.z_valid &&
          std::isfinite(message.x) && std::isfinite(message.y) && std::isfinite(message.z);
        telemetry.velocity_valid = message.v_xy_valid && message.v_z_valid &&
          std::isfinite(message.vx) && std::isfinite(message.vy) && std::isfinite(message.vz);
        telemetry.yaw_valid = message.heading_good_for_control && std::isfinite(message.heading);
        if (telemetry.yaw_valid) {
          constexpr double half_pi = 1.57079632679489661923;
          telemetry.yaw_enu_rad = std::atan2(
            std::sin(half_pi - static_cast<double>(message.heading)),
            std::cos(half_pi - static_cast<double>(message.heading)));
        }
        telemetry.xy_global = message.xy_global;
        telemetry.z_global = message.z_global;
        telemetry.reference_latitude_deg = message.ref_lat;
        telemetry.reference_longitude_deg = message.ref_lon;
        telemetry.reference_altitude_amsl_m = message.ref_alt;
        telemetry.reference_timestamp = message.ref_timestamp;
        telemetry.xy_reset_counter = message.xy_reset_counter;
        telemetry.z_reset_counter = message.z_reset_counter;
      });

    status_subscription = node.create_subscription<px4_msgs::msg::VehicleStatus>(
      prefix + "/out/vehicle_status_v1", px4_stream_qos(),
      [this](const px4_msgs::msg::VehicleStatus & message, const rclcpp::MessageInfo & info) {
        std::lock_guard<std::mutex> lock(mutex);
        if (!accept(
            status_history, telemetry.status_observation, message.timestamp, 0U, info, timeout))
        {
          return;
        }
        if (require_verified_status_identity) {
          const ControllerIdentity identity = classify_px4_status_identity(
            system_id, message.system_id, message.component_id);
          if (identity == ControllerIdentity::Conflict) {
            status_identity_conflict = true;
            finish_pending_command();
            RCLCPP_ERROR(
              logger, "DDS controller identity conflict: expected system %u, received system %u "
              "component %u", static_cast<unsigned int>(system_id),
              static_cast<unsigned int>(message.system_id),
              static_cast<unsigned int>(message.component_id));
          }
          if (identity != ControllerIdentity::Verified) {
            telemetry.status_valid = false;
            return;
          }
          bound_status_publisher = status_history.accepted->publisher;
        }
        telemetry.status_valid =
          (message.arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED ||
          message.arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED) &&
          message.nav_state < px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_MAX;
        telemetry.preflight_checks_pass = message.pre_flight_checks_pass;
        telemetry.armed = message.arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
        telemetry.offboard = message.nav_state ==
          px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
        telemetry.failsafe = message.failsafe;
        telemetry.in_transition_mode = message.in_transition_mode;
        telemetry.vehicle_type = message.vehicle_type;
        telemetry.navigation_state = message.nav_state;
      });

    land_state_subscription = node.create_subscription<px4_msgs::msg::VehicleLandDetected>(
      prefix + "/out/vehicle_land_detected", px4_stream_qos(),
      [this](const px4_msgs::msg::VehicleLandDetected & message, const rclcpp::MessageInfo & info) {
        std::lock_guard<std::mutex> lock(mutex);
        if (!accept(
            land_history, telemetry.land_observation, message.timestamp, 0U, info, slow_timeout))
        {
          return;
        }
        telemetry.landed = message.landed;
      });

    global_position_subscription = node.create_subscription<px4_msgs::msg::VehicleGlobalPosition>(
      prefix + "/out/vehicle_global_position", px4_stream_qos(),
      [this](const px4_msgs::msg::VehicleGlobalPosition & message, const rclcpp::MessageInfo & info) {
        std::lock_guard<std::mutex> lock(mutex);
        if (!accept(global_history, telemetry.global_observation, message.timestamp,
          message.timestamp_sample, info, timeout))
        {
          return;
        }
        const GlobalPosition position{message.lat, message.lon, message.alt};
        telemetry.geographic_position.reset();
        if (message.lat_lon_valid && message.alt_valid && !message.dead_reckoning &&
          swarm_geometry::is_valid(position) &&
          std::isfinite(message.eph) && message.eph >= 0.0F &&
          std::isfinite(message.epv) && message.epv >= 0.0F)
        {
          telemetry.geographic_position = position;
          telemetry.horizontal_position_uncertainty_m = message.eph;
          telemetry.vertical_position_uncertainty_m = message.epv;
        }
      });

    battery_subscription = node.create_subscription<px4_msgs::msg::BatteryStatus>(
      prefix + "/out/battery_status_v1", px4_stream_qos(),
      [this](const px4_msgs::msg::BatteryStatus & message, const rclcpp::MessageInfo & info) {
        std::lock_guard<std::mutex> lock(mutex);
        if (!accept(battery_history, telemetry.battery_observation, message.timestamp, 0U, info,
          slow_timeout))
        {
          return;
        }
        telemetry.battery_available = message.connected && std::isfinite(message.remaining) &&
          message.remaining >= 0.0F && message.remaining <= 1.0F;
        telemetry.battery_percentage = message.remaining * 100.0F;
      });

    if (command_transport == Px4CommandTransport::Service) {
      command_client = node.create_client<Px4CommandService>(prefix + "/vehicle_command");
      return;
    }
    command_publisher = node.create_publisher<Px4Command>(
      prefix + "/in/vehicle_command", px4_command_qos());
    acknowledgement_subscription = node.create_subscription<Px4Acknowledgement>(
      prefix + "/out/vehicle_command_ack",
      rclcpp::QoS(rclcpp::KeepLast(acknowledgement_history_depth)).best_effort().durability_volatile(),
      [this](const px4_msgs::msg::VehicleCommandAck & message, const rclcpp::MessageInfo & info) {
        // PX4 v1.17 leaves this command-origin flag unset in acknowledgements.
        if (message.target_system != command_requester_system ||
          message.target_component != command_requester_component)
        {
          return;
        }
        std::lock_guard<std::mutex> lock(mutex);
        const std::int64_t source_timestamp_ns = info.get_rmw_message_info().source_timestamp;
        if (!pending_command || message.command != pending_command->command ||
          telemetry.connection_epoch != pending_command->exchange.connection_epoch ||
          SteadyClock::now() >= pending_command->exchange.acknowledgement_deadline ||
          status_history.candidate ||
          (source_timestamp_ns > 0 && source_timestamp_ns < pending_command->exchange.send_wall_time_ns))
        {
          return;
        }
        const std::optional<CommandAcknowledgement> & prior = pending_command->acknowledgement;
        if (prior && (prior->kind == CommandAcknowledgementKind::Accepted ||
          prior->kind == CommandAcknowledgementKind::Rejected))
        {
          return;
        }
        pending_command->acknowledgement = CommandAcknowledgement{
          acknowledgement_kind(message.result), message.result, message.result_param1,
          message.result_param2, pending_command->has_previous_send || source_timestamp_ns <= 0};
      });
  }

  /// Releases any outstanding client request when the adapter is destroyed.
  ~Implementation()
  {
    std::lock_guard<std::mutex> lock(mutex);
    finish_pending_command();
  }

  /// Accepts ordered samples and requires paced status evidence to replace a connection epoch.
  bool accept(
    StreamHistory & history, TelemetryObservation & observation, const std::uint64_t timestamp_us,
    const std::uint64_t sample_us, const rclcpp::MessageInfo & info, const Timeout stream_timeout)
  {
    const rmw_message_info_t & metadata = info.get_rmw_message_info();
    IncomingObservation incoming{{SteadyClock::now(), timestamp_us, std::nullopt,
      metadata.source_timestamp}, {}};
    if (sample_us != 0U) {
      incoming.timing.sample_timestamp_us = sample_us;
    }
    std::copy_n(metadata.publisher_gid.data, incoming.publisher.size(), incoming.publisher.begin());
    const bool is_status = &history == &status_history;
    if ((incoming.timing.dds_timestamp_ns > 0 &&
      incoming.timing.dds_timestamp_ns < epoch_dds_start_ns) ||
      (is_status && retired_status_publisher == incoming.publisher) ||
      !is_recent_publication(incoming, stream_timeout))
    {
      return false;
    }
    if (require_verified_status_identity && is_status) {
      if (status_identity_conflict) {
        return false;
      }
      if (bound_status_publisher && *bound_status_publisher != incoming.publisher) {
        status_identity_conflict = true;
        finish_pending_command();
        RCLCPP_ERROR(logger, "DDS status publisher changed for the commissioned controller");
        return false;
      }
    }

    const bool is_connection_pending = (status_history.accepted && status_history.candidate) ||
      (require_verified_status_identity && (!bound_status_publisher || status_identity_conflict));
    const SteadyClock::time_point now = incoming.timing.received;
    const bool has_connection_gap = status_history.accepted &&
      !telemetry.status_observation.is_fresh(now, timeout) &&
      !telemetry.local_observation.is_fresh(now, timeout) &&
      !telemetry.global_observation.is_fresh(now, timeout);
    if (!is_status && (is_connection_pending || has_connection_gap)) {
      return false;
    }

    if (history.accepted) {
      const IncomingObservation & previous = *history.accepted;
      const Timeout lead = source_lead(incoming.timing, previous.timing);
      const bool is_same_publisher = incoming.publisher == previous.publisher;
      if (!has_connection_gap && is_same_publisher && advances(incoming.timing, previous.timing) &&
        lead >= -stream_timeout && lead <= stream_timeout)
      {
        history.accepted = incoming;
        history.candidate.reset();
        observation = incoming.timing;
        return true;
      }
      // Late samples cannot establish a new clock. Status rollback requires a gap and a second sample.
      const bool is_rollback = timestamp_us < previous.timing.source_timestamp_us &&
        !previous.timing.is_fresh(incoming.timing.received, stream_timeout);
      if (!is_status ||
        (is_same_publisher && !is_rollback && !has_connection_gap && lead <= stream_timeout)) {
        return false;
      }
    }

    if (!history.candidate || history.candidate->publisher != incoming.publisher ||
      !history.candidate->timing.is_fresh(incoming.timing.received, stream_timeout))
    {
      history.candidate = incoming;
      return false;
    }
    const IncomingObservation & baseline = *history.candidate;
    if (!advances(incoming.timing, baseline.timing) ||
      incoming.timing.received - baseline.timing.received < minimum_confirmation_interval)
    {
      return false;
    }
    if (std::abs(source_lead(incoming.timing, baseline.timing).count()) > stream_timeout.count()) {
      history.candidate = incoming;
      return false;
    }

    if (history.accepted) {
      if (history.accepted->publisher != incoming.publisher) {
        retired_status_publisher = history.accepted->publisher;
      }
      begin_epoch(incoming.timing.dds_timestamp_ns);
    } else if (telemetry.connection_epoch == 0U) {
      ++telemetry.connection_epoch;
    }
    history.accepted = incoming;
    history.candidate.reset();
    observation = incoming.timing;
    return true;
  }

  /// Drops estimates and command observations from before the confirmed status discontinuity.
  void begin_epoch(const std::int64_t dds_timestamp_ns)
  {
    VehicleTelemetry next{};
    next.connection_epoch = telemetry.connection_epoch + 1U;
    next.local_frame_revision = telemetry.local_frame_revision;
    next.heading_revision = telemetry.heading_revision;
    next.setpoint_publication_count = telemetry.setpoint_publication_count;
    telemetry = next;
    epoch_dds_start_ns = dds_timestamp_ns;
    local_history = {};
    global_history = {};
    land_history = {};
    battery_history = {};
    finish_pending_command();
  }

  /// Evaluates all stream ages at one instant while holding the telemetry mutex.
  VehicleTelemetry snapshot() const
  {
    std::lock_guard<std::mutex> lock(mutex);
    return snapshot_at(SteadyClock::now());
  }

  /// Evaluates current telemetry freshness while the caller holds the adapter mutex.
  VehicleTelemetry snapshot_at(const SteadyClock::time_point now) const
  {
    VehicleTelemetry result = telemetry;
    result.status_valid &= result.status_observation.is_fresh(now, timeout);
    const bool is_connection_pending = (status_history.accepted && status_history.candidate) ||
      (require_verified_status_identity &&
      (!bound_status_publisher || status_identity_conflict || !result.status_valid));
    const bool has_fresh_local = !is_connection_pending &&
      result.local_observation.is_fresh(now, timeout);
    result.position_valid &= has_fresh_local;
    result.velocity_valid &= has_fresh_local;
    result.yaw_valid &= has_fresh_local;
    result.status_valid &= !is_connection_pending;
    result.land_state_valid = !is_connection_pending &&
      result.land_observation.is_fresh(now, slow_timeout);
    result.battery_available &= !is_connection_pending &&
      result.battery_observation.is_fresh(now, slow_timeout);
    if (!has_fresh_local) {
      result.xy_global = false;
      result.z_global = false;
    }
    if (!result.status_valid) {
      result.armed = false;
      result.offboard = false;
      result.failsafe = false;
      result.in_transition_mode = false;
      result.vehicle_type = px4_msgs::msg::VehicleStatus::VEHICLE_TYPE_UNSPECIFIED;
      result.navigation_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_MAX;
    }
    if (!result.land_state_valid) {
      result.landed = false;
    }
    if (!result.battery_available) {
      result.battery_percentage = std::numeric_limits<float>::quiet_NaN();
    }
    if (is_connection_pending || !result.global_observation.is_fresh(now, timeout)) {
      result.geographic_position.reset();
    }
    return result;
  }

  /// Publishes Offboard position-control intent without a position target.
  void publish_offboard_heartbeat(const std::int64_t timestamp)
  {
    if (timestamp <= 0) {
      return;
    }
    px4_msgs::msg::OffboardControlMode control_mode{};
    control_mode.position = true;
    control_mode.timestamp = static_cast<std::uint64_t>(timestamp);
    offboard_mode_publisher->publish(control_mode);
  }

  /// Publishes the current ENU position and heading in the PX4 NED frame.
  bool publish_position_setpoint(
    const Position & position_enu, const std::int64_t timestamp,
    const std::optional<double> yaw_enu_rad)
  {
    if (timestamp <= 0 || !can_encode_position_setpoint(position_enu, yaw_enu_rad)) {
      return false;
    }
    const Position position_ned = enu_to_ned(position_enu);
    const float unset = std::numeric_limits<float>::quiet_NaN();
    px4_msgs::msg::TrajectorySetpoint setpoint{};
    setpoint.position = {
      static_cast<float>(position_ned[0]), static_cast<float>(position_ned[1]),
      static_cast<float>(position_ned[2])};
    setpoint.velocity = {unset, unset, unset};
    setpoint.acceleration = {unset, unset, unset};
    setpoint.jerk = {unset, unset, unset};
    if (yaw_enu_rad) {
      constexpr double half_pi = 1.57079632679489661923;
      const double yaw_ned_rad = std::atan2(
        std::sin(half_pi - *yaw_enu_rad), std::cos(half_pi - *yaw_enu_rad));
      setpoint.yaw = static_cast<float>(yaw_ned_rad);
    } else {
      setpoint.yaw = unset;
    }
    setpoint.yawspeed = unset;
    setpoint.timestamp = static_cast<std::uint64_t>(timestamp);
    publish_offboard_heartbeat(timestamp);
    setpoint_publisher->publish(setpoint);
    {
      std::lock_guard<std::mutex> lock(mutex);
      ++telemetry.setpoint_publication_count;
    }
    return true;
  }

  /// Reserves one exchange and publishes against the final matching telemetry snapshot.
  std::optional<CommandExchange> begin_command(
    const CommandRequest & request, const std::int64_t timestamp, const std::uint64_t operation,
    const VehicleTelemetry & expected, const SteadyClock::time_point acknowledgement_deadline,
    const SteadyClock::time_point transition_deadline)
  {
    const std::array<std::uint32_t, supported_commands.size()>::const_iterator command =
      std::find(supported_commands.begin(), supported_commands.end(), request.command);
    if (command == supported_commands.end() || timestamp <= 0 || operation == 0U) {
      return std::nullopt;
    }

    Px4Command message{};
    message.timestamp = static_cast<std::uint64_t>(timestamp);
    message.param1 = request.parameter_1;
    message.param2 = request.parameter_2;
    message.param3 = request.parameter_3;
    message.param4 = request.parameter_4;
    message.param5 = request.parameter_5;
    message.param6 = request.parameter_6;
    message.param7 = request.parameter_7;
    message.command = request.command;
    message.target_system = system_id;
    message.target_component = autopilot_component;
    message.source_system = command_requester_system;
    message.source_component = command_requester_component;
    message.from_external = true;

    std::lock_guard<std::mutex> lock(mutex);
    const SteadyClock::time_point now = SteadyClock::now();
    const VehicleTelemetry current = snapshot_at(now);
    if (pending_command || now >= acknowledgement_deadline ||
      acknowledgement_deadline > transition_deadline || !current.status_valid ||
      !current.position_valid || !current.land_state_valid || current.failsafe ||
      current.in_transition_mode || current.connection_epoch != expected.connection_epoch ||
      current.navigation_state != expected.navigation_state || current.armed != expected.armed ||
      current.landed != expected.landed || current.local_frame_revision != expected.local_frame_revision ||
      current.heading_revision != expected.heading_revision || !is_command_transport_ready())
    {
      return std::nullopt;
    }
    const std::int64_t send_wall_time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    ++command_generation;
    const std::size_t command_index = static_cast<std::size_t>(command - supported_commands.begin());
    pending_command = PendingCommand{request.command, {
        command_generation, operation, current.connection_epoch, SteadyClock::now(),
        acknowledgement_deadline, transition_deadline, send_wall_time_ns,
        current.status_observation.source_timestamp_us, current.navigation_state, false},
      command_was_sent[command_index], std::nullopt};
    try {
      if (command_client) {
        const Px4CommandClient::SharedRequest service_message =
          std::make_shared<Px4CommandService::Request>();
        service_message->request = message;
        pending_command->service_request.emplace(command_client->async_send_request(service_message));
      } else {
        command_was_sent[command_index] = true;
        command_publisher->publish(message);
      }
    } catch (const rclcpp::exceptions::RCLError & error) {
      pending_command->exchange.publication_error = true;
      RCLCPP_ERROR(logger, "PX4 command send error: %s", error.what());
    }
    return pending_command->exchange;
  }

  /// Checks availability for the selected transport without waiting for discovery.
  bool is_command_transport_ready() const
  {
    return command_client ? command_client->service_is_ready() :
           command_publisher->get_subscription_count() != 0U;
  }

  /// Polls a request-correlated reply without waiting on the ROS executor.
  void collect_service_reply()
  {
    if (!pending_command->service_request) {
      return;
    }
    if (SteadyClock::now() >= pending_command->exchange.acknowledgement_deadline ||
      telemetry.connection_epoch != pending_command->exchange.connection_epoch ||
      status_history.candidate)
    {
      remove_service_request();
      return;
    }
    if (pending_command->service_request->wait_for(std::chrono::seconds(0)) !=
      std::future_status::ready)
    {
      return;
    }
    const Px4CommandClient::SharedResponse response = pending_command->service_request->get();
    pending_command->service_request.reset();
    const Px4Acknowledgement & reply = response->reply;
    const bool matches_command = reply.command == pending_command->command &&
      reply.target_system == command_requester_system &&
      reply.target_component == command_requester_component;
    pending_command->acknowledgement = CommandAcknowledgement{
      matches_command ? acknowledgement_kind(reply.result) : CommandAcknowledgementKind::Unknown,
      reply.result, reply.result_param1, reply.result_param2, !matches_command};
  }

  /// Releases Jazzy's pending response state while retaining the transition observation window.
  void remove_service_request()
  {
    if (pending_command && pending_command->service_request) {
      command_client->remove_pending_request(*pending_command->service_request);
      pending_command->service_request.reset();
    }
  }

  /// Retires the exchange after removing any pending response from the ROS client.
  void finish_pending_command()
  {
    remove_service_request();
    pending_command.reset();
  }

  /// Checks identity without relying on a topic reply or a recycled operation.
  bool owns_command(const CommandExchange & exchange) const
  {
    return pending_command && pending_command->exchange.generation == exchange.generation &&
           pending_command->exchange.operation == exchange.operation &&
           pending_command->exchange.connection_epoch == exchange.connection_epoch;
  }

  VehicleTelemetry telemetry{};
  mutable std::mutex mutex;
  const Timeout timeout;
  const Timeout slow_timeout;
  StreamHistory local_history;
  StreamHistory status_history;
  StreamHistory land_history;
  StreamHistory global_history;
  StreamHistory battery_history;
  std::optional<PublisherId> retired_status_publisher;
  std::int64_t epoch_dds_start_ns{0};
  std::uint64_t command_generation{0};
  std::optional<PendingCommand> pending_command;
  std::array<bool, supported_commands.size()> command_was_sent{};
  std::uint8_t system_id;
  const bool require_verified_status_identity;
  const rclcpp::Logger logger;
  std::optional<PublisherId> bound_status_publisher;
  bool status_identity_conflict{false};
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_mode_publisher;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr setpoint_publisher;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr command_publisher;
  Px4CommandClient::SharedPtr command_client;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_position_subscription;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_subscription;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_state_subscription;
  rclcpp::Subscription<px4_msgs::msg::VehicleGlobalPosition>::SharedPtr global_position_subscription;
  rclcpp::Subscription<px4_msgs::msg::BatteryStatus>::SharedPtr battery_subscription;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr acknowledgement_subscription;
};

Px4Adapter::Px4Adapter(
  rclcpp::Node & node, std::string topic_prefix, const std::uint8_t system_id,
  const Timeout telemetry_timeout, const bool require_verified_identity,
  const Px4CommandTransport command_transport)
: implementation_(std::make_shared<Implementation>(
    node, normalize_px4_topic_prefix(topic_prefix), system_id, telemetry_timeout,
    require_verified_identity, command_transport))
{
}

VehicleTelemetry Px4Adapter::telemetry() const
{
  return implementation_->snapshot();
}

void Px4Adapter::publish_offboard_heartbeat(const std::int64_t timestamp_us)
{
  implementation_->publish_offboard_heartbeat(timestamp_us);
}

bool can_encode_position_setpoint(
  const Position & position_enu, const std::optional<double> yaw_enu_rad)
{
  return std::all_of(position_enu.begin(), position_enu.end(), fits_px4_float) &&
         (!yaw_enu_rad || std::isfinite(*yaw_enu_rad));
}

bool Px4Adapter::publish_position_setpoint(
  const Position & position_enu, const std::int64_t timestamp_us,
  const std::optional<double> yaw_enu_rad)
{
  return implementation_->publish_position_setpoint(position_enu, timestamp_us, yaw_enu_rad);
}

CommandRequest orbit_command(
  const double signed_radius_m, const float tangential_speed_mps,
  const std::uint8_t yaw_behavior, const GlobalPosition & center)
{
  if (!fits_px4_float(signed_radius_m) || !std::isfinite(tangential_speed_mps) ||
    tangential_speed_mps <= 0.0F || !swarm_geometry::is_valid(center) ||
    !fits_px4_float(center.altitude_amsl_m))
  {
    throw std::invalid_argument("Native orbit is outside the PX4 numeric range");
  }
  const float encoded_radius_m = static_cast<float>(signed_radius_m);
  if (encoded_radius_m == 0.0F) {
    throw std::invalid_argument("Native orbit radius encodes as zero");
  }
  return {
    px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_ORBIT,
    encoded_radius_m, tangential_speed_mps,
    static_cast<float>(yaw_behavior), std::numeric_limits<float>::quiet_NaN(),
    center.latitude_deg, center.longitude_deg,
    static_cast<float>(center.altitude_amsl_m)};
}

std::optional<CommandExchange> Px4Adapter::begin_command(
  const CommandRequest & request, const std::int64_t timestamp_us, const std::uint64_t operation,
  const VehicleTelemetry & expected, const SteadyClock::time_point acknowledgement_deadline,
  const SteadyClock::time_point transition_deadline)
{
  return implementation_->begin_command(
    request, timestamp_us, operation, expected, acknowledgement_deadline, transition_deadline);
}

std::optional<CommandAcknowledgement> Px4Adapter::command_acknowledgement(
  const CommandExchange & exchange) const
{
  std::lock_guard<std::mutex> lock(implementation_->mutex);
  if (!implementation_->owns_command(exchange)) {
    return std::nullopt;
  }
  implementation_->collect_service_reply();
  return implementation_->pending_command->acknowledgement;
}

void Px4Adapter::finish_command(const CommandExchange & exchange)
{
  std::lock_guard<std::mutex> lock(implementation_->mutex);
  if (implementation_->owns_command(exchange)) {
    implementation_->finish_pending_command();
  }
}

std::string normalize_px4_topic_prefix(const std::string & topic_prefix)
{
  const std::size_t first_segment = topic_prefix.find_first_not_of('/');
  if (first_segment == std::string::npos) {
    throw std::invalid_argument("px4_topic_prefix must include at least one topic segment");
  }
  const std::size_t last_segment = topic_prefix.find_last_not_of('/');
  const std::string normalized = topic_prefix.substr(
    first_segment, last_segment - first_segment + 1);
  if (normalized.find("//") != std::string::npos ||
    normalized.find_first_of(" \t\n") != std::string::npos)
  {
    throw std::invalid_argument("px4_topic_prefix contains an invalid topic segment");
  }
  return "/" + normalized;
}

}  // namespace vehicle_control
