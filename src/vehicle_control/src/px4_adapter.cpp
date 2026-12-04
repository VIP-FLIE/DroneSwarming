// Copyright 2026 DroneSwarming maintainers.
#include "vehicle_control/px4_adapter.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include <px4_msgs/msg/battery_status.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

namespace vehicle_control
{
namespace
{

using Clock = std::chrono::steady_clock;
using Duration = std::chrono::duration<double>;
using PublisherId = std::array<std::uint8_t, RMW_GID_STORAGE_SIZE>;

constexpr std::uint64_t unix_2000_usec = 946684800000000ULL;
constexpr std::chrono::seconds minimum_land_freshness(2);
constexpr std::chrono::milliseconds minimum_epoch_confirmation_interval(5);
constexpr Duration minimum_telemetry_timeout(0.05);
constexpr Duration maximum_telemetry_timeout(5.0);

/// Tracks the original source clock and DDS writer for each PX4 topic.
struct SourceTime
{
  std::uint64_t publication_usec{0};
  std::uint64_t sample_usec{0};
  std::int64_t dds_timestamp_ns{0};
  Clock::time_point received{};
  PublisherId publisher{};
};

/// Rejects retained DDS samples and stale publications on synchronized PX4 clocks.
bool is_recent(const SourceTime & sample, const Duration timeout)
{
  const std::int64_t wall_usec = std::chrono::duration_cast<std::chrono::microseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  const std::int64_t tolerance_usec =
    std::chrono::duration_cast<std::chrono::microseconds>(timeout).count();
  const std::int64_t earliest = wall_usec - tolerance_usec;
  const std::int64_t latest = wall_usec + tolerance_usec;
  return sample.publication_usec != 0U && sample.sample_usec != 0U &&
         sample.sample_usec <= sample.publication_usec &&
         sample.publication_usec - sample.sample_usec <= static_cast<std::uint64_t>(tolerance_usec) &&
         (sample.dds_timestamp_ns <= 0 ||
         (sample.dds_timestamp_ns / 1000 >= earliest && sample.dds_timestamp_ns / 1000 <= latest)) &&
         (sample.publication_usec < unix_2000_usec ||
         (sample.publication_usec >= static_cast<std::uint64_t>(earliest) &&
         sample.publication_usec <= static_cast<std::uint64_t>(latest)));
}

/// Preserves one writer, source order, and bounded backlog within a telemetry stream.
bool advances(const SourceTime & sample, const SourceTime & previous, const Duration timeout)
{
  if (sample.publisher != previous.publisher || sample.sample_usec <= previous.sample_usec ||
    sample.publication_usec <= previous.publication_usec)
  {
    return false;
  }
  const std::chrono::duration<double, std::micro> elapsed_sample(
    static_cast<double>(sample.publication_usec - previous.publication_usec));
  return std::chrono::abs(elapsed_sample - (sample.received - previous.received)) <= timeout;
}

/// Captures the DDS metadata before making a source-order decision.
SourceTime source_time(
  const std::uint64_t publication_usec, const std::uint64_t sample_usec,
  const rclcpp::MessageInfo & info)
{
  const rmw_message_info_t & metadata = info.get_rmw_message_info();
  SourceTime sample{publication_usec, sample_usec, metadata.source_timestamp, Clock::now(), {}};
  std::copy_n(metadata.publisher_gid.data, sample.publisher.size(), sample.publisher.begin());
  return sample;
}

/// Returns best-effort QoS settings for PX4 streaming topics.
rclcpp::QoS px4_stream_qos()
{
  return rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().transient_local();
}

/// Returns reliable QoS settings for PX4 command topics.
rclcpp::QoS px4_command_qos()
{
  return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
}

}  // namespace

/// Owns PX4 endpoints and decodes subscribed messages into telemetry.
struct Px4Adapter::Implementation
{
  /// Creates publishers and subscriptions under the normalized PX4 prefix.
  Implementation(
    rclcpp::Node & node, const std::string & prefix,
    const std::uint8_t configured_system_id, const Duration configured_timeout)
  : timeout(configured_timeout), land_timeout(std::max(timeout, Duration(minimum_land_freshness))),
    system_id(configured_system_id)
  {
    if (!std::isfinite(timeout.count()) || timeout < minimum_telemetry_timeout ||
      timeout > maximum_telemetry_timeout)
    {
      throw std::invalid_argument("telemetry timeout must be between 0.05 and 5 seconds");
    }
    offboard_mode_publisher = node.create_publisher<px4_msgs::msg::OffboardControlMode>(
      prefix + "/in/offboard_control_mode", px4_stream_qos());
    setpoint_publisher = node.create_publisher<px4_msgs::msg::TrajectorySetpoint>(
      prefix + "/in/trajectory_setpoint", px4_stream_qos());
    command_publisher = node.create_publisher<px4_msgs::msg::VehicleCommand>(
      prefix + "/in/vehicle_command", px4_command_qos());

    local_position_subscription = node.create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      prefix + "/out/vehicle_local_position_v1", px4_stream_qos(),
      [this](const px4_msgs::msg::VehicleLocalPosition & message, const rclcpp::MessageInfo & info) {
        const SourceTime sample = source_time(message.timestamp, message.timestamp_sample, info);
        std::lock_guard<std::mutex> lock(mutex);
        if (!accept(sample, local_source, timeout)) {
          return;
        }
        const bool has_frame_changed = !telemetry.has_position ||
          message.ref_timestamp != telemetry.reference_timestamp ||
          message.xy_reset_counter != telemetry.xy_reset_counter ||
          message.z_reset_counter != telemetry.z_reset_counter ||
          message.xy_global != telemetry.xy_global || message.z_global != telemetry.z_global ||
          (message.xy_global && message.z_global &&
          (message.ref_lat != telemetry.reference_latitude_deg ||
          message.ref_lon != telemetry.reference_longitude_deg ||
          static_cast<double>(message.ref_alt) != telemetry.reference_altitude_amsl_m));
        if (has_frame_changed) {
          ++telemetry.local_frame_revision;
        }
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
        telemetry.has_position = true;
        telemetry.position_received = sample.received;
        telemetry.source_sample_time_usec = sample.sample_usec;
      });

    status_subscription = node.create_subscription<px4_msgs::msg::VehicleStatus>(
      prefix + "/out/vehicle_status_v1", px4_stream_qos(),
      [this](const px4_msgs::msg::VehicleStatus & message, const rclcpp::MessageInfo & info) {
        using Status = px4_msgs::msg::VehicleStatus;
        if (message.system_id != system_id || message.component_id != 1U ||
          (message.arming_state != Status::ARMING_STATE_DISARMED &&
          message.arming_state != Status::ARMING_STATE_ARMED) ||
          message.nav_state >= Status::NAVIGATION_STATE_MAX)
        {
          return;
        }
        const SourceTime sample = source_time(message.timestamp, message.timestamp, info);
        std::lock_guard<std::mutex> lock(mutex);
        if (!accept_status(sample)) {
          return;
        }
        telemetry.armed = message.arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
        telemetry.offboard = message.nav_state ==
          px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
        telemetry.failsafe = message.failsafe;
        telemetry.preflight_checks_pass = message.pre_flight_checks_pass;
        telemetry.in_transition_mode = message.in_transition_mode;
        telemetry.vehicle_type = message.vehicle_type;
        telemetry.navigation_state = message.nav_state;
        telemetry.has_status = true;
        telemetry.status_received = sample.received;
        telemetry.status_source_time_usec = sample.sample_usec;
      });

    land_state_subscription = node.create_subscription<px4_msgs::msg::VehicleLandDetected>(
      prefix + "/out/vehicle_land_detected", px4_stream_qos(),
      [this](const px4_msgs::msg::VehicleLandDetected & message, const rclcpp::MessageInfo & info) {
        const SourceTime sample = source_time(message.timestamp, message.timestamp, info);
        std::lock_guard<std::mutex> lock(mutex);
        if (!accept(sample, land_source, land_timeout)) {
          return;
        }
        telemetry.landed = message.landed;
        telemetry.has_land_state = true;
        telemetry.land_state_received = sample.received;
        telemetry.land_source_time_usec = sample.sample_usec;
      });

    battery_subscription = node.create_subscription<px4_msgs::msg::BatteryStatus>(
      prefix + "/out/battery_status_v1", px4_stream_qos(),
      [this](const px4_msgs::msg::BatteryStatus & message) {
        std::lock_guard<std::mutex> lock(mutex);
        telemetry.battery_available = std::isfinite(message.remaining) && message.remaining >= 0.0F;
        telemetry.battery_percentage = telemetry.battery_available ?
          std::clamp(message.remaining * 100.0F, 0.0F, 100.0F) : 0.0F;
      });

    acknowledgement_subscription = node.create_subscription<px4_msgs::msg::VehicleCommandAck>(
      prefix + "/out/vehicle_command_ack", px4_stream_qos(),
      [this](const px4_msgs::msg::VehicleCommandAck & message, const rclcpp::MessageInfo & info) {
        // PX4 v1.17 leaves this command-origin flag unset in acknowledgements.
        if (message.target_system != 255U || message.target_component != 1U)
        {
          return;
        }
        std::lock_guard<std::mutex> lock(mutex);
        const SourceTime sample = source_time(message.timestamp, message.timestamp, info);
        if (!accept(sample, acknowledgement_source, timeout)) {
          return;
        }
        ++acknowledgement_generation;
        last_acknowledgement = CommandAcknowledgement{
          message.command, message.result, message.result_param1, message.result_param2,
          acknowledgement_generation};
      });
  }

  /// Requires current-epoch writer identity and advancing source timestamps.
  bool accept(const SourceTime & sample, SourceTime & previous, const Duration freshness) const
  {
    if ((sample.dds_timestamp_ns > 0 && sample.dds_timestamp_ns < epoch_dds_start_ns) ||
      (status_candidate.has_value() && status_source.sample_usec != 0U) ||
      !is_recent(sample, freshness) ||
      (previous.sample_usec != 0U && !advances(sample, previous, freshness)))
    {
      return false;
    }
    previous = sample;
    return true;
  }

  /// Fences a controller restart with a stale gap and two new status observations.
  bool accept_status(const SourceTime & sample)
  {
    if (!is_recent(sample, timeout) ||
      (retired_status_publisher && sample.publisher == *retired_status_publisher) ||
      (sample.dds_timestamp_ns > 0 && sample.dds_timestamp_ns < epoch_dds_start_ns))
    {
      return false;
    }
    const bool source_gap = status_source.sample_usec != 0U &&
      sample.received - status_source.received > timeout;
    if (status_source.sample_usec != 0U && !source_gap) {
      if (!advances(sample, status_source, timeout)) {
        return false;
      }
      status_source = sample;
      return true;
    }
    if (!status_candidate || !advances(sample, *status_candidate, timeout) ||
      sample.received - status_candidate->received > timeout)
    {
      status_candidate = sample;
      return false;
    }
    if (sample.received - status_candidate->received < minimum_epoch_confirmation_interval) {
      return false;
    }
    if (source_gap) {
      if (status_source.publisher != sample.publisher) {
        retired_status_publisher = status_source.publisher;
      }
      VehicleTelemetry next{};
      next.local_frame_revision = telemetry.local_frame_revision;
      next.setpoint_publication_count = telemetry.setpoint_publication_count;
      next.source_epoch = telemetry.source_epoch + 1U;
      telemetry = next;
      epoch_dds_start_ns = sample.dds_timestamp_ns;
      local_source = {};
      land_source = {};
      acknowledgement_source = {};
      last_acknowledgement.reset();
    } else {
      const Clock::duration epoch = Clock::now().time_since_epoch();
      telemetry.source_epoch = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(epoch).count());
    }
    status_candidate.reset();
    status_source = sample;
    return true;
  }

  /// Publishes the Offboard mode and a position setpoint in PX4 NED.
  void publish_position_setpoint(
    const Position & position_enu, const std::int64_t timestamp,
    const std::optional<double> yaw_enu_rad)
  {
    constexpr double float_limit = static_cast<double>(std::numeric_limits<float>::max());
    if (timestamp < 0 || std::any_of(
        position_enu.begin(), position_enu.end(),
        [](const double axis) {return !std::isfinite(axis) || std::abs(axis) > float_limit;}))
    {
      return;
    }
    const Position position_ned = enu_to_ned(position_enu);
    px4_msgs::msg::OffboardControlMode control_mode{};
    control_mode.position = true;
    control_mode.timestamp = static_cast<std::uint64_t>(timestamp);
    offboard_mode_publisher->publish(control_mode);

    const float unset = std::numeric_limits<float>::quiet_NaN();
    px4_msgs::msg::TrajectorySetpoint setpoint{};
    setpoint.position = {
      static_cast<float>(position_ned[0]), static_cast<float>(position_ned[1]),
      static_cast<float>(position_ned[2])};
    setpoint.velocity = {unset, unset, unset};
    setpoint.acceleration = {unset, unset, unset};
    setpoint.jerk = {unset, unset, unset};
    if (yaw_enu_rad && std::isfinite(*yaw_enu_rad)) {
      constexpr double half_pi = 1.57079632679489661923;
      const double yaw_ned_rad = std::atan2(
        std::sin(half_pi - *yaw_enu_rad), std::cos(half_pi - *yaw_enu_rad));
      setpoint.yaw = static_cast<float>(yaw_ned_rad);
    } else {
      setpoint.yaw = unset;
    }
    setpoint.yawspeed = unset;
    setpoint.timestamp = static_cast<std::uint64_t>(timestamp);
    setpoint_publisher->publish(setpoint);
    {
      std::lock_guard<std::mutex> lock(mutex);
      ++telemetry.setpoint_publication_count;
    }
  }

  /// Publishes one PX4 command and returns the prior acknowledgment generation.
  std::uint64_t publish_vehicle_command(
    const std::uint32_t command, const float parameter_1, const float parameter_2,
    const std::int64_t timestamp)
  {
    return publish_vehicle_command(
      command, parameter_1, parameter_2, 0.0F, timestamp);
  }

  /// Publishes a PX4 command with a custom sub-mode and returns its prior acknowledgment
  /// generation.
  std::uint64_t publish_vehicle_command(
    const std::uint32_t command, const float parameter_1, const float parameter_2,
    const float parameter_3, const std::int64_t timestamp)
  {
    return publish_vehicle_command(
      command, parameter_1, parameter_2, parameter_3, 0.0F, 0.0, 0.0, 0.0F, timestamp);
  }

  /// Publishes a full PX4 command and returns the preceding acknowledgment generation.
  std::uint64_t publish_vehicle_command(
    const std::uint32_t command, const float parameter_1, const float parameter_2,
    const float parameter_3, const float parameter_4, const double parameter_5,
    const double parameter_6, const float parameter_7, const std::int64_t timestamp)
  {
    std::uint64_t generation_before_publish = 0;
    {
      std::lock_guard<std::mutex> lock(mutex);
      generation_before_publish = acknowledgement_generation;
    }

    px4_msgs::msg::VehicleCommand message{};
    message.timestamp = static_cast<std::uint64_t>(timestamp);
    message.param1 = parameter_1;
    message.param2 = parameter_2;
    message.param3 = parameter_3;
    message.param4 = parameter_4;
    message.param5 = parameter_5;
    message.param6 = parameter_6;
    message.param7 = parameter_7;
    message.command = command;
    message.target_system = system_id;
    message.target_component = 1;
    message.source_system = 255;
    message.source_component = 1;
    message.from_external = true;
    command_publisher->publish(message);
    return generation_before_publish;
  }

  VehicleTelemetry telemetry{};
  Duration timeout;
  Duration land_timeout;
  SourceTime local_source;
  SourceTime status_source;
  SourceTime land_source;
  SourceTime acknowledgement_source;
  std::optional<SourceTime> status_candidate;
  std::optional<PublisherId> retired_status_publisher;
  std::int64_t epoch_dds_start_ns{0};
  mutable std::mutex mutex;
  std::uint64_t acknowledgement_generation{0};
  std::optional<CommandAcknowledgement> last_acknowledgement;
  std::uint8_t system_id;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_mode_publisher;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr setpoint_publisher;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr command_publisher;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_position_subscription;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_subscription;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_state_subscription;
  rclcpp::Subscription<px4_msgs::msg::BatteryStatus>::SharedPtr battery_subscription;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr acknowledgement_subscription;
};

Px4Adapter::Px4Adapter(
  rclcpp::Node & node, std::string topic_prefix, const std::uint8_t system_id,
  const std::chrono::duration<double> telemetry_timeout)
: implementation_(std::make_shared<Implementation>(
    node, normalize_px4_topic_prefix(topic_prefix), system_id, telemetry_timeout))
{
}

VehicleTelemetry Px4Adapter::telemetry() const
{
  std::lock_guard<std::mutex> lock(implementation_->mutex);
  return implementation_->telemetry;
}

void Px4Adapter::publish_position_setpoint(
  const Position & position_enu, const std::int64_t timestamp_us,
  const std::optional<double> yaw_enu_rad)
{
  implementation_->publish_position_setpoint(position_enu, timestamp_us, yaw_enu_rad);
}

std::uint64_t Px4Adapter::publish_orbit_command(
  const double signed_radius_m, const float tangential_speed_mps,
  const std::uint8_t yaw_behavior, const GlobalPosition & center,
  const std::int64_t timestamp_us)
{
  return implementation_->publish_vehicle_command(
    px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_ORBIT,
    static_cast<float>(signed_radius_m), tangential_speed_mps,
    static_cast<float>(yaw_behavior), std::numeric_limits<float>::quiet_NaN(),
    center.latitude_deg, center.longitude_deg,
    static_cast<float>(center.altitude_amsl_m), timestamp_us);
}

std::uint64_t Px4Adapter::publish_land_command(const std::int64_t timestamp_us)
{
  return implementation_->publish_vehicle_command(
    px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND,
    0.0F, 0.0F, 0.0F, std::numeric_limits<float>::quiet_NaN(),
    std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<float>::quiet_NaN(), timestamp_us);
}

std::uint64_t Px4Adapter::publish_vehicle_command(
  const std::uint32_t command, const float parameter_1, const float parameter_2,
  const std::int64_t timestamp_us)
{
  return implementation_->publish_vehicle_command(command, parameter_1, parameter_2, timestamp_us);
}

std::uint64_t Px4Adapter::publish_vehicle_command(
  const std::uint32_t command, const float parameter_1, const float parameter_2,
  const float parameter_3, const std::int64_t timestamp_us)
{
  return implementation_->publish_vehicle_command(
    command, parameter_1, parameter_2, parameter_3, timestamp_us);
}

std::optional<CommandAcknowledgement> Px4Adapter::acknowledgement_after(
  const std::uint32_t command, const std::uint64_t generation) const
{
  std::lock_guard<std::mutex> lock(implementation_->mutex);
  if (implementation_->last_acknowledgement &&
    implementation_->last_acknowledgement->generation > generation &&
    implementation_->last_acknowledgement->command == command)
  {
    return implementation_->last_acknowledgement;
  }
  return std::nullopt;
}

std::optional<GlobalPosition> geographic_reference(const VehicleTelemetry & telemetry) noexcept
{
  const GlobalPosition reference{
    telemetry.reference_latitude_deg, telemetry.reference_longitude_deg,
    telemetry.reference_altitude_amsl_m};
  if (!telemetry.xy_global || !telemetry.z_global || telemetry.reference_timestamp == 0U ||
    !swarm_geometry::is_valid(reference))
  {
    return std::nullopt;
  }
  return reference;
}

std::optional<GlobalPosition> geographic_position(const VehicleTelemetry & telemetry) noexcept
{
  const std::optional<GlobalPosition> reference = geographic_reference(telemetry);
  if (!telemetry.position_valid || !reference) {
    return std::nullopt;
  }
  return enu_to_global(
    telemetry.position_enu, reference->latitude_deg, reference->longitude_deg,
    reference->altitude_amsl_m);
}

std::optional<Position> project_geographic_target(
  const GlobalPosition & target, const VehicleTelemetry & telemetry) noexcept
{
  const std::optional<GlobalPosition> reference = geographic_reference(telemetry);
  return reference ? swarm_geometry::global_to_enu(target, *reference) : std::nullopt;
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
