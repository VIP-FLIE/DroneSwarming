// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "vehicle_control/coordinates.hpp"

#include <rclcpp/rclcpp.hpp>

namespace vehicle_control
{

/// Timing of the last accepted sample in one PX4 stream. Zero source time means unknown.
struct TelemetryObservation
{
  std::chrono::steady_clock::time_point received{};
  std::uint64_t source_timestamp_us{0};
  std::optional<std::uint64_t> sample_timestamp_us;
  std::int64_t dds_timestamp_ns{0};

  /// Checks the receive age against a deadline in the adapter's monotonic clock.
  bool is_fresh(
    std::chrono::steady_clock::time_point now, std::chrono::duration<double> timeout) const noexcept;
};

/// Snapshot of PX4 telemetry decoded into application coordinates.
struct VehicleTelemetry
{
  TelemetryObservation local_observation;
  TelemetryObservation status_observation;
  TelemetryObservation land_observation;
  TelemetryObservation global_observation;
  TelemetryObservation battery_observation;
  std::uint64_t connection_epoch{0};
  Position position_enu{};
  Position velocity_enu{};
  double yaw_enu_rad{0.0};
  bool position_valid{false};
  bool velocity_valid{false};
  bool yaw_valid{false};
  bool status_valid{false};
  bool land_state_valid{false};
  bool armed{false};
  bool preflight_checks_pass{false};
  bool offboard{false};
  bool failsafe{false};
  bool in_transition_mode{false};
  std::uint8_t vehicle_type{0};
  std::uint8_t navigation_state{0};
  bool xy_global{false};
  bool z_global{false};
  double reference_latitude_deg{0.0};
  double reference_longitude_deg{0.0};
  double reference_altitude_amsl_m{0.0};
  std::uint64_t reference_timestamp{0};
  std::uint8_t xy_reset_counter{0};
  std::uint8_t z_reset_counter{0};
  std::uint8_t heading_reset_counter{0};
  std::uint64_t local_frame_revision{0};
  std::uint64_t heading_revision{0};
  std::uint64_t setpoint_publication_count{0};
  std::optional<GlobalPosition> geographic_position;
  float horizontal_position_uncertainty_m{0.0F};
  float vertical_position_uncertainty_m{0.0F};
  bool landed{false};
  bool battery_available{false};
  float battery_percentage{0.0F};
};

enum class CommandAcknowledgementKind : std::uint8_t
{
  Accepted,
  InProgress,
  Rejected,
  Unknown
};

enum class Px4CommandTransport : std::uint8_t
{
  Topic,
  Service
};

/// Raw PX4 command result and the local confidence in its correlation.
struct CommandAcknowledgement
{
  CommandAcknowledgementKind kind{CommandAcknowledgementKind::Unknown};
  std::uint8_t result{0};
  std::uint8_t result_parameter_1{0};
  std::int32_t result_parameter_2{0};
  bool is_ambiguous{true};
};

/// Parameters encoded into one PX4 command topic message.
struct CommandRequest
{
  std::uint32_t command;
  float parameter_1{0.0F};
  float parameter_2{0.0F};
  float parameter_3{0.0F};
  float parameter_4{0.0F};
  double parameter_5{0.0};
  double parameter_6{0.0};
  float parameter_7{0.0F};
};

/// Identity, timing, and pre-send status captured under the adapter mutex.
struct CommandExchange
{
  std::uint64_t generation;
  std::uint64_t operation;
  std::uint64_t connection_epoch;
  std::chrono::steady_clock::time_point sent_at;
  std::chrono::steady_clock::time_point acknowledgement_deadline;
  std::chrono::steady_clock::time_point transition_deadline;
  std::int64_t send_wall_time_ns;
  std::uint64_t preceding_status_timestamp_us;
  std::uint8_t initial_navigation_state;
  bool publication_error{false};
};

/// Encodes a native orbit using a WGS84 center and signed radius.
CommandRequest orbit_command(
  double signed_radius_m, float tangential_speed_mps, std::uint8_t yaw_behavior,
  const GlobalPosition & center);

/// Checks an ENU target before encoding position control or prestreaming its heartbeat.
bool can_encode_position_setpoint(const Position & position_enu, std::optional<double> yaw_enu_rad);

/// Owns PX4 topic translation, telemetry decoding, and command publishing.
class Px4Adapter
{
public:
  /// Creates telemetry endpoints and one fixed command transport for the configured PX4 identity.
  Px4Adapter(
    rclcpp::Node & node, std::string topic_prefix, std::uint8_t system_id,
    std::chrono::duration<double> telemetry_timeout = std::chrono::seconds(1),
    bool require_verified_identity = false,
    Px4CommandTransport command_transport = Px4CommandTransport::Topic);

  /// Returns one synchronized snapshot with validity evaluated at a common monotonic instant.
  VehicleTelemetry telemetry() const;
  /// Announces support for position control before entering Offboard.
  void publish_offboard_heartbeat(std::int64_t timestamp_us);
  /// Publishes heartbeat and target after validating their numeric representation.
  bool publish_position_setpoint(
    const Position & position_enu, std::int64_t timestamp_us,
    std::optional<double> yaw_enu_rad = std::nullopt);
  /// Publishes only if the expected status and epoch still hold and the exchange slot is free.
  std::optional<CommandExchange> begin_command(
    const CommandRequest & request, std::int64_t timestamp_us, std::uint64_t operation,
    const VehicleTelemetry & expected, std::chrono::steady_clock::time_point acknowledgement_deadline,
    std::chrono::steady_clock::time_point transition_deadline);
  /// Returns the current exchange's best available acknowledgment for diagnostics.
  std::optional<CommandAcknowledgement> command_acknowledgement(const CommandExchange & exchange) const;
  /// Releases the owned exchange and ignores any further acknowledgments for it.
  void finish_command(const CommandExchange & exchange);

private:
  struct Implementation;
  std::shared_ptr<Implementation> implementation_;
};

/// Validates a PX4 topic prefix and normalizes it to one leading slash.
std::string normalize_px4_topic_prefix(const std::string & topic_prefix);

}  // namespace vehicle_control
