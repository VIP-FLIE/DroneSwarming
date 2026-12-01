// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <mavsdk/mavsdk.hpp>
#include <mavsdk/plugins/mavlink_direct/mavlink_direct.hpp>
#include <mavsdk/system.hpp>
#include <mavsdk/plugins/mission_raw/mission_raw.hpp>
#include <swarm_interfaces/action/fly_mission.hpp>

#include "vehicle_control/px4_adapter.hpp"

namespace vehicle_control
{

/// Uploaded items and the raw indexes corresponding to application waypoints.
struct OnboardPlan
{
  std::vector<mavsdk::MissionRaw::MissionItem> items;
  std::vector<std::int32_t> waypoint_indexes;
};

/// Launch-centered limits for native route validation.
struct OnboardLimits
{
  double maximum_altitude_m{120.0};
  double maximum_distance_m{1000.0};
};

/// Checks configured native bounds against the controller's hard limits.
void validate_onboard_limits(const OnboardLimits & limits);

/// Validates geographic inputs and encodes one immutable native mission.
OnboardPlan build_onboard_plan(
  const swarm_interfaces::action::FlyMission::Goal & goal,
  const VehicleTelemetry & reference, double default_tolerance_m, const OnboardLimits & limits = {});

/// PX4 mission progress at the point it was received on the bound MAVLink link.
struct MissionCurrent
{
  std::uint32_t plan_id;
  std::uint16_t sequence;
  std::uint16_t total;
  std::uint8_t state;
};

enum class MissionProgressPhase {AwaitingEntry, Active, Complete, Uncertain};

/// Ordered progress after the stored route was selected on the ground.
struct MissionProgress
{
  MissionProgressPhase phase{MissionProgressPhase::AwaitingEntry};
  std::int32_t selected_item{-1};
};

/// Compares immutable mission data after applying pinned PX4 readback normalization.
bool matches_stored_mission(
  const std::vector<mavsdk::MissionRaw::MissionItem> & expected,
  const std::vector<mavsdk::MissionRaw::MissionItem> & stored);

/// Reduces an ordered, sender-verified observation for one selected plan.
MissionProgress advance_mission_progress(
  MissionProgress previous, const MissionCurrent & current,
  std::uint32_t plan_id, std::uint16_t item_count, std::uint16_t final_position_index);

/// Produces the native mode request only for an uninterrupted, consistent arming transition.
std::optional<CommandRequest> onboard_mission_start_request(
  const VehicleTelemetry & before_arming, const VehicleTelemetry & after_arming,
  bool is_interrupted);

/// Owns the MAVLink mission protocol; flight-mode commands remain in the PX4 adapter.
class OnboardMission
{
public:
  /// Binds a MAVLink endpoint and selects only the configured PX4 system ID.
  OnboardMission(
    const std::string & connection_url, std::uint8_t system_id,
    bool require_unique_autopilot = false);
  /// Stops callbacks before destroying the SDK connection.
  ~OnboardMission();
  /// Reads the current configured PX4 native takeoff height through MAVLink.
  float read_takeoff_height(const std::function<bool()> & is_cancelled);
  /// Verifies targeted acceptance, readback, and first-item selection before arming.
  std::uint32_t upload(const OnboardPlan & plan, const std::function<bool()> & is_cancelled);
  /// Confirms that the verified plan still has item zero selected on the bound link.
  void require_ready() const;
  /// Opens this route's progress window immediately before requesting Mission mode.
  void begin_execution();
  /// Returns fresh selected progress or the item count after verified completion.
  std::int32_t current_item() const;
  /// Discards route callbacks without modifying the stored PX4 mission.
  void end_execution();
  /// Checks for exactly one connected autopilot with the commissioned system ID.
  bool has_verified_mavlink_identity() const;

private:
  struct RouteObservation;

  /// Finds the expected live autopilot and constructs both mission plugins.
  void discover(const std::function<bool()> & is_cancelled);

  const mavsdk::Mavsdk::Configuration sdk_configuration_{mavsdk::ComponentType::CompanionComputer};
  mavsdk::Mavsdk sdk_{sdk_configuration_};
  const std::uint8_t system_id_;
  const bool require_unique_autopilot_;
  std::shared_ptr<mavsdk::System> system_;
  std::unique_ptr<mavsdk::MissionRaw> mission_;
  std::unique_ptr<mavsdk::MavlinkDirect> listener_;
  std::shared_ptr<RouteObservation> route_;
  std::function<bool()> has_pending_transfer_;
  mavsdk::MavlinkDirect::MessageHandle upload_ack_handle_{};
  mavsdk::MavlinkDirect::MessageHandle mission_current_handle_{};
  mavsdk::System::IsConnectedHandle connection_handle_{};
};

}  // namespace vehicle_control
