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

/// Snapshot of PX4 telemetry decoded into application coordinates.
struct VehicleTelemetry
{
  Position position_enu{};
  Position velocity_enu{};
  double yaw_enu_rad{0.0};
  bool position_valid{false};
  bool velocity_valid{false};
  bool yaw_valid{false};
  bool armed{false};
  bool failsafe{false};
  bool preflight_checks_pass{false};
  bool offboard{false};
  bool in_transition_mode{false};
  std::uint8_t vehicle_type{0};
  std::uint8_t navigation_state{0};
  bool xy_global{false};
  bool z_global{false};
  double reference_latitude_deg{0.0};
  double reference_longitude_deg{0.0};
  double reference_altitude_amsl_m{0.0};
  std::uint64_t reference_timestamp{0};
  std::uint64_t source_epoch{0};
  std::uint64_t source_sample_time_usec{0};
  std::uint64_t status_source_time_usec{0};
  std::uint64_t land_source_time_usec{0};
  std::uint8_t xy_reset_counter{0};
  std::uint8_t z_reset_counter{0};
  std::uint64_t local_frame_revision{0};
  std::uint64_t setpoint_publication_count{0};
  bool landed{false};
  bool battery_available{false};
  float battery_percentage{0.0F};
  bool has_position{false};
  bool has_status{false};
  bool has_land_state{false};
  std::chrono::steady_clock::time_point position_received{};
  std::chrono::steady_clock::time_point status_received{};
  std::chrono::steady_clock::time_point land_state_received{};
};

/// PX4 command result paired with its receive generation.
struct CommandAcknowledgement
{
  std::uint32_t command{0};
  std::uint8_t result{0};
  std::uint8_t result_parameter_1{0};
  std::int32_t result_parameter_2{0};
  std::uint64_t generation{0};
};

/// Owns PX4 topic translation, telemetry decoding, and command publishing.
class Px4Adapter
{
public:
  /// Creates PX4 topic endpoints under topic_prefix for system_id.
  Px4Adapter(
    rclcpp::Node & node, std::string topic_prefix, std::uint8_t system_id,
    std::chrono::duration<double> telemetry_timeout = std::chrono::seconds(1));

  /// Returns a synchronized snapshot of the latest decoded telemetry.
  VehicleTelemetry telemetry() const;
  /// Publishes an ENU position target as a PX4 NED Offboard setpoint.
  void publish_position_setpoint(
    const Position & position_enu, std::int64_t timestamp_us,
    std::optional<double> yaw_enu_rad = std::nullopt);
  /// Publishes a PX4 orbit command with its center expressed in WGS84.
  std::uint64_t publish_orbit_command(
    double signed_radius_m, float tangential_speed_mps, std::uint8_t yaw_behavior,
    const GlobalPosition & center, std::int64_t timestamp_us);
  /// Requests PX4's current-position descent at the confirmed landing approach.
  std::uint64_t publish_land_command(std::int64_t timestamp_us);
  /// Publishes a PX4 command and returns the preceding acknowledgment generation.
  std::uint64_t publish_vehicle_command(
    std::uint32_t command, float parameter_1, float parameter_2, std::int64_t timestamp_us);
  /// Publishes a PX4 command with a custom sub-mode and returns its prior acknowledgment
  /// generation.
  std::uint64_t publish_vehicle_command(
    std::uint32_t command, float parameter_1, float parameter_2, float parameter_3,
    std::int64_t timestamp_us);
  /// Returns a matching acknowledgment received after generation, if available.
  std::optional<CommandAcknowledgement> acknowledgement_after(
    std::uint32_t command, std::uint64_t generation) const;

private:
  struct Implementation;
  std::shared_ptr<Implementation> implementation_;
};

/// Checks the WGS84 reference of one coherent estimator observation.
std::optional<GlobalPosition> geographic_reference(const VehicleTelemetry & telemetry) noexcept;
/// Inverts the observation's current local position about its WGS84 reference.
std::optional<GlobalPosition> geographic_position(const VehicleTelemetry & telemetry) noexcept;
/// Projects a fixed geographic target into the current PX4 local ENU frame.
std::optional<Position> project_geographic_target(
  const GlobalPosition & target, const VehicleTelemetry & telemetry) noexcept;

/// Validates a PX4 topic prefix and normalizes it to one leading slash.
std::string normalize_px4_topic_prefix(const std::string & topic_prefix);

}  // namespace vehicle_control
