// Copyright 2026 DroneSwarming maintainers.
#include "vehicle_control/vehicle_control_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <utility>

#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include "vehicle_control/native_takeoff.hpp"
#include "vehicle_control/orbit_progress.hpp"

namespace vehicle_control
{
namespace
{
namespace supervision = swarm_interfaces::local_supervision;
constexpr double maximum_navigation_distance_m = 1000.0;
constexpr double maximum_navigation_height_change_m = 120.0;

/// Checks the position envelope relative to the current estimator-local position.
bool is_navigation_target_in_bounds(const Position & target, const VehicleTelemetry & telemetry)
{
  return telemetry.position_valid &&
    std::hypot(target[0] - telemetry.position_enu[0], target[1] - telemetry.position_enu[1]) <=
    maximum_navigation_distance_m + swarm_geometry::projection_tolerance_m &&
    std::abs(target[2] - telemetry.position_enu[2]) <=
    maximum_navigation_height_change_m + swarm_geometry::projection_tolerance_m;
}

/// Resolves a bounded local or geographic navigation target at the PX4 boundary.
std::optional<swarm_interfaces::action::NavigateTo::Goal> local_navigation_goal(
  const swarm_interfaces::action::NavigateTo::Goal & goal, const VehicleTelemetry & telemetry)
{
  if (goal.frame_id == "local_enu") {
    const Position target{goal.target_position.x, goal.target_position.y, goal.target_position.z};
    return is_navigation_target_in_bounds(target, telemetry) ?
      std::optional<swarm_interfaces::action::NavigateTo::Goal>(goal) : std::nullopt;
  }
  if (goal.frame_id != "wgs84" || !telemetry.geographic_position ||
    !telemetry.position_valid || !telemetry.xy_global || !telemetry.z_global)
  {
    return std::nullopt;
  }
  const GlobalPosition reference{telemetry.reference_latitude_deg,
    telemetry.reference_longitude_deg, telemetry.reference_altitude_amsl_m};
  const std::optional<Position> target = global_to_enu(
    swarm_geometry::from_message(goal.geographic_target), reference);
  if (!target || !is_navigation_target_in_bounds(*target, telemetry)) {
    return std::nullopt;
  }
  swarm_interfaces::action::NavigateTo::Goal resolved = goal;
  resolved.frame_id = "local_enu";
  resolved.target_position.x = (*target)[0];
  resolved.target_position.y = (*target)[1];
  resolved.target_position.z = (*target)[2];
  if (goal.look_at_target) {
    const std::optional<Position> look_at = global_to_enu(
      swarm_geometry::from_message(goal.look_at_geographic_position), reference);
    if (!look_at) {
      return std::nullopt;
    }
    resolved.look_at_position.x = (*look_at)[0];
    resolved.look_at_position.y = (*look_at)[1];
    resolved.look_at_position.z = (*look_at)[2];
  }
  return resolved;
}


constexpr std::chrono::milliseconds worker_poll_interval(50);
constexpr std::chrono::milliseconds feedback_interval(200);
constexpr double minimum_setpoint_rate_hz = 2.0;
constexpr double maximum_setpoint_rate_hz = 100.0;
constexpr double maximum_timeout_sec = 3600.0;
constexpr double maximum_native_takeoff_start_drift_m = 1.0;
// PX4 LandDetector republishes unchanged state once per second.
constexpr double minimum_land_state_timeout_sec = 2.0;
constexpr std::chrono::seconds prestream_duration(1);
constexpr std::chrono::seconds maximum_prestream_duration(8);
constexpr std::chrono::milliseconds supervisor_poll_period(20);
constexpr std::chrono::seconds supervisor_claim_timeout(2);
constexpr double minimum_trajectory_settle_duration_sec = 0.5;
constexpr double minimum_navigation_yaw_settle_duration_sec = 0.5;
constexpr double navigation_cancel_hold_timeout_sec = 12.0;
constexpr double maximum_navigation_position_tolerance_m = 10.0;
constexpr double minimum_look_at_distance_m = 0.1;
constexpr double maximum_look_at_yaw_rate_radps = 2.0;
constexpr double maximum_trajectory_yaw_tolerance_rad = 1.0;
constexpr double default_orbit_yaw_tolerance_rad = 0.5235987755982988;
constexpr std::chrono::seconds orbit_yaw_error_duration(2);
constexpr double maximum_trajectory_position_tolerance_m = 2.0;
constexpr double maximum_trajectory_goal_timeout_sec = 240.0;
constexpr double max_orbit_centripetal_acceleration_mps2 = 2.0;
constexpr double maximum_configured_orbit_distance_m = 1000.0;
constexpr double maximum_configured_orbit_speed_mps = 10.0;
constexpr double orbit_radial_tolerance_floor_m = 0.5;
constexpr double orbit_relative_radial_tolerance = 0.1;
constexpr double orbit_altitude_tolerance_m = 0.5;
constexpr double orbit_hold_velocity_tolerance_mps = 0.3;
constexpr std::uint8_t orbit_yaw_face_center =
  px4_msgs::msg::VehicleCommand::ORBIT_YAW_BEHAVIOUR_HOLD_FRONT_TO_CIRCLE_CENTER;
constexpr std::uint8_t orbit_yaw_uncontrolled =
  px4_msgs::msg::VehicleCommand::ORBIT_YAW_BEHAVIOUR_UNCONTROLLED;
constexpr std::chrono::milliseconds orbit_mode_confirmation_duration(500);
constexpr std::chrono::milliseconds hold_settle_duration(500);
constexpr float offboard_custom_mode = 6.0F;
constexpr float auto_custom_mode = 4.0F;
constexpr float auto_loiter_sub_mode = 3.0F;
constexpr float custom_mode_enabled = 1.0F;
constexpr float arm_command_value = 1.0F;
constexpr float disarm_command_value = 0.0F;
//PX4 Auto Loiter uses the AUTO main mode and LOITER sub-mode.

/// Checks that all three position coordinates are finite.
bool is_finite_position(const Position & position)
{
  return std::isfinite(position[0]) && std::isfinite(position[1]) && std::isfinite(position[2]);
}

/// Returns the shortest signed difference between two ENU yaw angles.
double angular_error(const double target_yaw_rad, const double current_yaw_rad)
{
  return std::atan2(
    std::sin(target_yaw_rad - current_yaw_rad),
    std::cos(target_yaw_rad - current_yaw_rad));
}

/// Returns the ENU yaw toward a point when its horizontal bearing is defined.
std::optional<double> yaw_toward_position(
  const Position & position_enu, const Position & look_at_position_enu)
{
  const double east_offset_m = look_at_position_enu[0] - position_enu[0];
  const double north_offset_m = look_at_position_enu[1] - position_enu[1];
  //a point directly overhead has no horizontal yaw bearing.
  if (std::hypot(east_offset_m, north_offset_m) <= minimum_look_at_distance_m) {
    return std::nullopt;
  }
  return std::atan2(north_offset_m, east_offset_m);
}

/// Returns the horizontal speed of a local ENU velocity vector.
double horizontal_speed(const Position & velocity)
{
  return std::hypot(velocity[0], velocity[1]);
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

/// Describes command disposition and raw acknowledgment fields for the action result.
std::string describe_command_outcome(
  const std::string & transition_name, const std::uint32_t command, const CommandOutcome & outcome)
{
  std::string message = "PX4 " + transition_name + " (command " + std::to_string(command) + ")";
  switch (outcome.kind) {
    case CommandOutcomeKind::Unavailable: message += " was unavailable"; break;
    case CommandOutcomeKind::AlreadySatisfied: message += " was already satisfied"; break;
    case CommandOutcomeKind::Rejected: message += " was rejected"; break;
    case CommandOutcomeKind::Confirmed: message += " was observed"; break;
    case CommandOutcomeKind::AcceptedUnconfirmed:
      message += " reported acceptance without a confirmed transition";
      break;
    case CommandOutcomeKind::InProgressUnconfirmed:
      message += " reported progress without a confirmed transition";
      break;
    case CommandOutcomeKind::Unknown: message += " outcome is unknown"; break;
  }
  switch (outcome.interruption) {
    case CommandInterruption::None: break;
    case CommandInterruption::Canceled: message += " (goal canceled or node stopping)"; break;
    case CommandInterruption::AuthorityLost: message += " (flight authority lost)"; break;
    case CommandInterruption::ConnectionChanged: message += " (PX4 connection changed)"; break;
    case CommandInterruption::TelemetryUnavailable: message += " (telemetry unavailable)"; break;
    case CommandInterruption::Takeover: message += " (PX4 selected another mode)"; break;
    case CommandInterruption::Failsafe: message += " (PX4 failsafe)"; break;
  }
  if (outcome.acknowledgement) {
    const CommandAcknowledgement & reply = *outcome.acknowledgement;
    message += ". PX4 command acknowledgement result=" + std::to_string(reply.result) + " (" +
      command_acknowledgement_result_name(reply.result) + "), result_param1=" +
      std::to_string(reply.result_parameter_1) + ", result_param2=" +
      std::to_string(reply.result_parameter_2);
    if (reply.is_ambiguous) {
      message += ", correlation ambiguous";
    }
  }
  return message;
}

struct CommandCleanup
{
  Px4Adapter & adapter;
  const CommandExchange & exchange;

  /// Stops collecting acknowledgments on exit from the command poll.
  ~CommandCleanup()
  {
    adapter.finish_command(exchange);
  }
};

}  // namespace

VehicleControlNode::VehicleControlNode()
: Node("vehicle_control")
{
  rcl_interfaces::msg::ParameterDescriptor startup_setting;
  startup_setting.read_only = true;
  startup_setting.description = "Master switch for vehicle flight commands";
  const bool enable_flight_commands =
    declare_parameter<bool>("enable_flight_commands", false, startup_setting);
  startup_setting.description = "Flight operations available when the master switch is enabled";
  startup_setting.additional_constraints = "native or offboard_simulation";
  const std::string capability_profile = declare_parameter<std::string>(
    "flight_capability_profile", swarm_interfaces::native_flight_profile, startup_setting);
  startup_setting.description = "Commissioned PX4 native takeoff height in meters";
  startup_setting.additional_constraints = "Zero disables standalone native takeoff";
  const double native_takeoff_altitude_m = declare_parameter<double>(
    swarm_interfaces::native_takeoff_height_parameter, 0.0, startup_setting);
  flight_capabilities_ = swarm_interfaces::FlightCapabilities::from_profile(
    enable_flight_commands, capability_profile, native_takeoff_altitude_m);
  startup_setting.description = "Absolute path to the authenticated local Offboard supervisor";
  startup_setting.additional_constraints = "Socket in a directory owned by the node UID with mode 0700";
  const std::string supervisor_path =
    declare_parameter<std::string>(supervision::socket_parameter, "", startup_setting);
  if (flight_capabilities_.allows(true)) {
    local_supervisor_ = std::make_unique<LocalSupervisor>(supervisor_path);
  }
  startup_setting.additional_constraints.clear();
  startup_setting.description = "Require a fixed WGS84 and AMSL recovery destination on stored routes";
  require_explicit_landing_ = declare_parameter<bool>("require_explicit_landing", false, startup_setting);
  startup_setting.description = "Require commissioned PX4 identity on both controller links";
  startup_setting.additional_constraints = "Native flight capability profile only";
  require_verified_px4_identity_ = declare_parameter<bool>(
    "require_verified_px4_identity", false, startup_setting);
  if (require_verified_px4_identity_ && flight_capabilities_.allows(true)) {
    throw std::invalid_argument("Verified fleet identity requires native flight capabilities");
  }
  startup_setting.additional_constraints.clear();
  rcl_interfaces::msg::ParameterDescriptor fixed_setting;
  fixed_setting.read_only = true;
  onboard_limits_.maximum_altitude_m = declare_parameter<double>(
    "maximum_plan_altitude_m", onboard_limits_.maximum_altitude_m, fixed_setting);
  onboard_limits_.maximum_distance_m = declare_parameter<double>(
    "maximum_plan_distance_m", onboard_limits_.maximum_distance_m, fixed_setting);
  validate_onboard_limits(onboard_limits_);
  if (native_takeoff_altitude_m > onboard_limits_.maximum_altitude_m) {
    throw std::invalid_argument("native_takeoff_altitude_m exceeds maximum_plan_altitude_m");
  }
  const std::string topic_prefix =
    declare_parameter<std::string>("px4_topic_prefix", "/fmu", fixed_setting);
  rcl_interfaces::msg::ParameterDescriptor transport_setting = fixed_setting;
  transport_setting.description = "PX4 command backend fixed at startup";
  transport_setting.additional_constraints = "topic or service";
  const std::string command_transport = declare_parameter<std::string>(
    "px4_command_transport", "topic", transport_setting);
  if (command_transport != "topic" && command_transport != "service") {
    throw std::invalid_argument("px4_command_transport must be topic or service");
  }
  rcl_interfaces::msg::ParameterDescriptor system_id_setting = fixed_setting;
  rcl_interfaces::msg::IntegerRange system_id_range;
  system_id_range.from_value = 1;
  system_id_range.to_value = 255;
  system_id_setting.integer_range.push_back(system_id_range);
  const std::int64_t configured_system_id =
    declare_parameter<std::int64_t>("px4_system_id", 1, system_id_setting);
  rcl_interfaces::msg::ParameterDescriptor rate_setting = fixed_setting;
  rcl_interfaces::msg::FloatingPointRange rate_range;
  rate_range.from_value = minimum_setpoint_rate_hz;
  rate_range.to_value = maximum_setpoint_rate_hz;
  rate_setting.floating_point_range.push_back(rate_range);
  rate_setting.additional_constraints = "PX4 requires a heartbeat above 2 Hz";
  setpoint_rate_hz_ = declare_parameter<double>("setpoint_rate_hz", 20.0, rate_setting);
  rcl_interfaces::msg::ParameterDescriptor timeout_setting = fixed_setting;
  rcl_interfaces::msg::FloatingPointRange timeout_range;
  timeout_range.from_value = 0.0;
  timeout_range.to_value = maximum_timeout_sec;
  timeout_setting.floating_point_range.push_back(timeout_range);
  timeout_setting.additional_constraints = "Time bounds are strictly positive";
  telemetry_timeout_sec_ = declare_parameter<double>("telemetry_timeout_sec", 1.0, timeout_setting);
  default_navigation_timeout_sec_ = declare_parameter<double>(
    "default_navigation_timeout_sec", 30.0, timeout_setting);
  default_position_tolerance_m_ =
    declare_parameter<double>("default_position_tolerance_m", 0.5, fixed_setting);
  max_orbit_radius_m_ = declare_parameter<double>("max_orbit_radius_m", 20.0, fixed_setting);
  max_orbit_speed_mps_ = declare_parameter<double>("max_orbit_speed_mps", 3.0, fixed_setting);
  max_orbit_center_distance_m_ =
    declare_parameter<double>("max_orbit_center_distance_m", 100.0, fixed_setting);
  command_ack_timeout_sec_ = declare_parameter<double>("command_ack_timeout_sec", 2.0, timeout_setting);
  transition_timeout_sec_ = declare_parameter<double>("transition_timeout_sec", 5.0, timeout_setting);
  takeoff_timeout_sec_ = declare_parameter<double>("takeoff_timeout_sec", 30.0, timeout_setting);

  if (configured_system_id < 1 || configured_system_id > 255) {
    throw std::invalid_argument("px4_system_id must be between 1 and 255");
  }
  px4_system_id_ = static_cast<std::uint8_t>(configured_system_id);
  if (!std::isfinite(setpoint_rate_hz_) || setpoint_rate_hz_ <= minimum_setpoint_rate_hz ||
    setpoint_rate_hz_ > maximum_setpoint_rate_hz)
  {
    throw std::invalid_argument("setpoint_rate_hz must be greater than 2 and at most 100");
  }
  if (!std::isfinite(telemetry_timeout_sec_) || telemetry_timeout_sec_ <= 0.0 ||
    telemetry_timeout_sec_ > maximum_timeout_sec ||
    !std::isfinite(default_navigation_timeout_sec_) || default_navigation_timeout_sec_ <= 0.0 ||
    default_navigation_timeout_sec_ > maximum_timeout_sec ||
    !std::isfinite(default_position_tolerance_m_) || default_position_tolerance_m_ <= 0.0 ||
    !std::isfinite(max_orbit_radius_m_) || max_orbit_radius_m_ < 1.0 ||
    max_orbit_radius_m_ > maximum_configured_orbit_distance_m ||
    !std::isfinite(max_orbit_speed_mps_) || max_orbit_speed_mps_ <= 0.0 ||
    max_orbit_speed_mps_ > maximum_configured_orbit_speed_mps ||
    !std::isfinite(max_orbit_center_distance_m_) || max_orbit_center_distance_m_ <= 0.0 ||
    max_orbit_center_distance_m_ > maximum_configured_orbit_distance_m ||
    !std::isfinite(command_ack_timeout_sec_) || command_ack_timeout_sec_ <= 0.0 ||
    command_ack_timeout_sec_ > maximum_timeout_sec ||
    !std::isfinite(transition_timeout_sec_) || transition_timeout_sec_ <= 0.0 ||
    transition_timeout_sec_ > maximum_timeout_sec ||
    !std::isfinite(takeoff_timeout_sec_) || takeoff_timeout_sec_ <= 0.0 ||
    takeoff_timeout_sec_ > maximum_timeout_sec)
  {
    throw std::invalid_argument(
            "vehicle-control timeouts and default tolerance must be positive and finite");
  }

  startup_setting.description = "Commissioned MAVLink mission endpoint";
  const std::string mission_connection_url = declare_parameter<std::string>(
    "mission_connection_url", "udpin://0.0.0.0:14540", startup_setting);
  if (flight_capabilities_.enabled) {
    onboard_mission_ = std::make_unique<OnboardMission>(
      mission_connection_url, px4_system_id_, require_verified_px4_identity_);
  }

  px4_adapter_ = std::make_shared<Px4Adapter>(
    *this, topic_prefix, px4_system_id_, std::chrono::duration<double>(telemetry_timeout_sec_),
    require_verified_px4_identity_,
    command_transport == "service" ? Px4CommandTransport::Service : Px4CommandTransport::Topic);
  state_publisher_ = create_publisher<swarm_interfaces::msg::VehicleState>("vehicle_state", 10);
  control_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(1.0 / setpoint_rate_hz_)),
    std::bind(&VehicleControlNode::publish_control_setpoint, this));
  state_timer_ = create_wall_timer(
    std::chrono::milliseconds(100), std::bind(&VehicleControlNode::publish_state, this));
  if (local_supervisor_) {
    supervision_timer_ = create_wall_timer(supervisor_poll_period, [this]() {
        std::lock_guard<std::mutex> lock(control_mutex_);
        service_local_supervision(px4_adapter_->telemetry(), std::chrono::steady_clock::now());
      });
  }

  takeoff_server_ = rclcpp_action::create_server<Takeoff>(
    this, "vehicle_control/takeoff",
    [this](const rclcpp_action::GoalUUID & goal_id, std::shared_ptr<const Takeoff::Goal> goal) {
      if (!flight_capabilities_.allows_takeoff(static_cast<double>(goal->altitude_m))) {
        RCLCPP_WARN(
          get_logger(), "Rejecting takeoff: %.2f m is unavailable under the effective flight settings",
          static_cast<double>(goal->altitude_m));
        return rclcpp_action::GoalResponse::REJECT;
      }
      return reserve_goal(GoalKind::Takeoff, goal_id) ?
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
    },
    [](const std::shared_ptr<TakeoffHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this](const std::shared_ptr<TakeoffHandle> handle) {
      enqueue_goal<Takeoff>(handle, [this, handle]() {
          if (flight_capabilities_.uses_native_takeoff()) {
            execute_native_takeoff(handle);
          } else {
            execute_takeoff(handle);
          }
        });
    });

  navigation_server_ = rclcpp_action::create_server<NavigateTo>(
    this, "vehicle_control/navigate_to",
    [this](const rclcpp_action::GoalUUID & goal_id, std::shared_ptr<const NavigateTo::Goal> goal) {
      const std::optional<NavigateTo::Goal> resolved = local_navigation_goal(*goal, px4_adapter_->telemetry());
      if (!resolved) {
        return rclcpp_action::GoalResponse::REJECT;
      }
      const Position target_position{
        resolved->target_position.x, resolved->target_position.y, resolved->target_position.z};
      const Position look_at_position{
        resolved->look_at_position.x, resolved->look_at_position.y, resolved->look_at_position.z};
      const bool has_valid_look_at_position = !goal->look_at_target ||
        (is_finite_position(look_at_position) &&
        std::hypot(look_at_position[0] - target_position[0],
        look_at_position[1] - target_position[1]) > minimum_look_at_distance_m);
      const bool is_valid = resolved->frame_id == "local_enu" &&
        std::isfinite(resolved->target_position.x) && std::isfinite(resolved->target_position.y) &&
        std::isfinite(resolved->target_position.z) && std::isfinite(goal->position_tolerance_m) &&
        goal->position_tolerance_m >= 0.0F && std::isfinite(goal->timeout_sec) &&
        static_cast<double>(goal->position_tolerance_m) <= maximum_navigation_position_tolerance_m &&
        goal->timeout_sec >= 0.0F &&
        static_cast<double>(goal->timeout_sec) <= maximum_timeout_sec && has_valid_look_at_position;
      if (!is_valid) {
        RCLCPP_WARN(
          get_logger(), "Rejecting navigation: invalid goal (frame=%s, target=[%.2f, %.2f, "
          "%.2f] m, position_tolerance=%.2f m, look_at=%s, look_at_position=[%.2f, %.2f, "
          "%.2f] m, horizontal_look_at_distance=%.2f m, timeout=%.2f s)",
          goal->frame_id.c_str(), target_position[0], target_position[1], target_position[2],
          static_cast<double>(goal->position_tolerance_m),
          goal->look_at_target ? "true" : "false", look_at_position[0], look_at_position[1],
          look_at_position[2], std::hypot(look_at_position[0] - target_position[0],
          look_at_position[1] - target_position[1]), static_cast<double>(goal->timeout_sec));
        return rclcpp_action::GoalResponse::REJECT;
      }
      return reserve_goal(GoalKind::Navigate, goal_id, goal->look_at_target) ?
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
    },
    [](const std::shared_ptr<NavigateHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this](const std::shared_ptr<NavigateHandle> handle) {
      enqueue_goal<NavigateTo>(handle, [this, handle]() {execute_navigation(handle);});
    });

  follow_trajectory_server_ = rclcpp_action::create_server<FollowTrajectory>(
    this, "vehicle_control/follow_trajectory",
    [this](const rclcpp_action::GoalUUID & goal_id,
    std::shared_ptr<const FollowTrajectory::Goal> goal) {
      std::string validation_error;
      const double timeout_sec = goal->timeout_sec == 0.0F ? default_navigation_timeout_sec_ :
        static_cast<double>(goal->timeout_sec);
      const bool is_trajectory_valid = validate_trajectory(
        goal->points, goal->control_yaw, validation_error);
      const bool has_valid_parameters =
        std::isfinite(goal->position_tolerance_m) && goal->position_tolerance_m >= 0.0F &&
        static_cast<double>(goal->position_tolerance_m) <=
        maximum_trajectory_position_tolerance_m &&
        std::isfinite(goal->yaw_tolerance_rad) && goal->yaw_tolerance_rad >= 0.0F &&
        (goal->control_yaw || goal->yaw_tolerance_rad == 0.0F) &&
        static_cast<double>(goal->yaw_tolerance_rad) <= maximum_trajectory_yaw_tolerance_rad &&
        std::isfinite(goal->timeout_sec) && goal->timeout_sec >= 0.0F &&
        timeout_sec <= maximum_trajectory_goal_timeout_sec &&
        (goal->points.empty() ||
        timeout_sec >= static_cast<double>(goal->points.back().time_from_start_sec) +
        minimum_trajectory_settle_duration_sec);
      const VehicleTelemetry telemetry = px4_adapter_->telemetry();
      const Position first_position{
        goal->points.empty() ? 0.0 : goal->points.front().position.x,
        goal->points.empty() ? 0.0 : goal->points.front().position.y,
        goal->points.empty() ? 0.0 : goal->points.front().position.z};
      const bool starts_at_vehicle = goal->points.empty() ||
        (has_fresh_position(telemetry) &&
        distance(telemetry.position_enu, first_position) <= 1.0);
      const bool has_valid_yaw = telemetry.yaw_valid && std::isfinite(telemetry.yaw_enu_rad);
      if (!is_trajectory_valid || !has_valid_parameters || !starts_at_vehicle ||
        (goal->control_yaw && !has_valid_yaw))
      {
        const std::string reason = !is_trajectory_valid ? validation_error :
          (!has_valid_parameters ? "goal parameters are out of bounds" :
          (!starts_at_vehicle ? "first trajectory point must match current position within 1 m" :
          "requested yaw telemetry is invalid"));
        const double start_distance_m = goal->points.empty() || !has_fresh_position(telemetry) ?
          std::numeric_limits<double>::quiet_NaN() :
          distance(telemetry.position_enu, first_position);
        RCLCPP_WARN(
          get_logger(), "Rejecting FollowTrajectory: %s (points=%zu, start_distance=%.2f m, "
          "position_tolerance=%.2f m, control_yaw=%s, yaw_tolerance=%.3f rad, "
          "yaw_valid=%s, measured_yaw=%.3f rad, duration=%.2f s, timeout=%.2f s)",
          reason.c_str(), goal->points.size(), start_distance_m,
          static_cast<double>(goal->position_tolerance_m), goal->control_yaw ? "true" : "false",
          static_cast<double>(goal->yaw_tolerance_rad), telemetry.yaw_valid ? "true" : "false",
          telemetry.yaw_enu_rad,
          goal->points.empty() ? std::numeric_limits<double>::quiet_NaN() :
          static_cast<double>(goal->points.back().time_from_start_sec), timeout_sec);
        return rclcpp_action::GoalResponse::REJECT;
      }
      return reserve_goal(GoalKind::FollowTrajectory, goal_id, goal->control_yaw) ?
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
    },
    [](const std::shared_ptr<FollowTrajectoryHandle>) {
      return rclcpp_action::CancelResponse::ACCEPT;
    },
    [this](const std::shared_ptr<FollowTrajectoryHandle> handle) {
      enqueue_goal<FollowTrajectory>(handle, [this, handle]() {execute_follow_trajectory(handle);});
    });

  orbit_server_ = rclcpp_action::create_server<OrbitPoint>(
    this, "vehicle_control/orbit_point",
    [this](const rclcpp_action::GoalUUID & goal_id, std::shared_ptr<const OrbitPoint::Goal> goal) {
      const double radius_m = static_cast<double>(goal->radius_m);
      const double speed_mps = static_cast<double>(goal->tangential_speed_mps);
      const double center_distance_m = std::hypot(
        goal->center_position.x, goal->center_position.y);
      const bool is_valid = goal->frame_id == "local_enu" &&
        std::isfinite(goal->center_position.x) && std::isfinite(goal->center_position.y) &&
        std::isfinite(goal->center_position.z) &&
        center_distance_m <= max_orbit_center_distance_m_ &&
        std::isfinite(radius_m) && radius_m >= 1.0 && radius_m <= max_orbit_radius_m_ &&
        std::isfinite(speed_mps) && speed_mps > 0.0 && speed_mps <= max_orbit_speed_mps_ &&
        speed_mps * speed_mps / radius_m < max_orbit_centripetal_acceleration_mps2 &&
        std::isfinite(goal->yaw_tolerance_rad) && goal->yaw_tolerance_rad >= 0.0F &&
        static_cast<double>(goal->yaw_tolerance_rad) <= maximum_trajectory_yaw_tolerance_rad &&
        (goal->face_center || goal->yaw_tolerance_rad == 0.0F) &&
        std::isfinite(goal->revolutions) && goal->revolutions > 0.0F &&
        std::isfinite(goal->timeout_sec) && goal->timeout_sec > 0.0F &&
        static_cast<double>(goal->timeout_sec) <= maximum_timeout_sec;
      if (!is_valid) {
        RCLCPP_WARN(
          get_logger(), "Rejecting OrbitPoint: invalid goal (frame=%s, center=[%.2f, %.2f, "
          "%.2f] m, center_distance=%.2f m, radius=%.2f m, speed=%.2f m/s, "
          "centripetal_acceleration=%.2f m/s^2, face_center=%s, yaw_tolerance=%.3f rad, "
          "revolutions=%.2f, timeout=%.2f s)",
          goal->frame_id.c_str(), goal->center_position.x, goal->center_position.y,
          goal->center_position.z, center_distance_m, radius_m, speed_mps,
          radius_m > 0.0 ? speed_mps * speed_mps / radius_m :
          std::numeric_limits<double>::quiet_NaN(),
          goal->face_center ? "true" : "false",
          static_cast<double>(goal->yaw_tolerance_rad), static_cast<double>(goal->revolutions),
          static_cast<double>(goal->timeout_sec));
        return rclcpp_action::GoalResponse::REJECT;
      }
      return reserve_goal(GoalKind::Orbit, goal_id, goal->face_center) ?
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
    },
    [](const std::shared_ptr<OrbitHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this](const std::shared_ptr<OrbitHandle> handle) {
      enqueue_goal<OrbitPoint>(handle, [this, handle]() {execute_orbit(handle);});
    });

  land_server_ = rclcpp_action::create_server<Land>(
    this, "vehicle_control/land",
    [this](const rclcpp_action::GoalUUID & goal_id, std::shared_ptr<const Land::Goal> goal) {
      if (!std::isfinite(goal->timeout_sec) || goal->timeout_sec < 0.0F ||
        static_cast<double>(goal->timeout_sec) > maximum_timeout_sec) {
        RCLCPP_WARN(
          get_logger(), "Rejecting landing: timeout must be finite and nonnegative "
          "(timeout=%.2f s)", static_cast<double>(goal->timeout_sec));
        return rclcpp_action::GoalResponse::REJECT;
      }
      return reserve_goal(GoalKind::Land, goal_id) ?
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
    },
    [this](const std::shared_ptr<LandHandle>) {
      std::lock_guard<std::mutex> lock(control_mutex_);
      return landing_command_started_ ? rclcpp_action::CancelResponse::REJECT :
        rclcpp_action::CancelResponse::ACCEPT;
    },
    [this](const std::shared_ptr<LandHandle> handle) {
      enqueue_goal<Land>(handle, [this, handle]() {execute_land(handle);});
    });

  onboard_server_ = rclcpp_action::create_server<FlyMission>(
    this, "vehicle_control/fly_mission",
    [this](const rclcpp_action::GoalUUID & goal_id, std::shared_ptr<const FlyMission::Goal> goal) {
      if (require_explicit_landing_ && !goal->has_explicit_landing_position) {
        RCLCPP_WARN(get_logger(), "Rejecting onboard mission without an explicit landing position");
        return rclcpp_action::GoalResponse::REJECT;
      }
      try {
        static_cast<void>(build_onboard_plan(
            *goal, px4_adapter_->telemetry(), default_position_tolerance_m_, onboard_limits_));
      } catch (const std::exception & exception) {
        RCLCPP_WARN(get_logger(), "Rejecting onboard mission: %s", exception.what());
        return rclcpp_action::GoalResponse::REJECT;
      }
      return reserve_goal(GoalKind::OnboardMission, goal_id) ?
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
    },
    [](const std::shared_ptr<FlyMissionHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this](const std::shared_ptr<FlyMissionHandle> handle) {
      enqueue_goal<FlyMission>(handle, [this, handle]() {execute_onboard_mission(handle);});
    });

  worker_thread_ = std::thread(&VehicleControlNode::worker_loop, this);
  RCLCPP_INFO(
    get_logger(), "PX4 adapter uses %s with %s commands; flight actions are %s.",
    normalize_px4_topic_prefix(topic_prefix).c_str(),
    command_transport.c_str(),
    flight_capabilities_.enabled ? "enabled" : "disabled");
  RCLCPP_INFO(
    get_logger(), "Flight capability profile: %s, configured native takeoff height: %.2f m",
    capability_profile.c_str(), native_takeoff_altitude_m);
}

VehicleControlNode::~VehicleControlNode()
{
  stop();
}

void VehicleControlNode::stop()
{
  {
    std::lock_guard<std::mutex> lock(worker_mutex_);
    worker_stopping_ = true;
  }
  {
    std::lock_guard<std::mutex> lock(control_mutex_);
    pending_local_control_.reset();
    revoke_local_lease();
  }
  worker_condition_.notify_all();
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
}

bool VehicleControlNode::reserve_goal(
  const GoalKind kind, const rclcpp_action::GoalUUID & goal_id, const bool require_yaw)
{
  [[maybe_unused]] const char * goal_name = "flight";
  switch (kind) {
    case GoalKind::Takeoff:
      goal_name = "takeoff";
      break;
    case GoalKind::Navigate:
      goal_name = "navigation";
      break;
    case GoalKind::FollowTrajectory:
      goal_name = "trajectory";
      break;
    case GoalKind::Orbit:
      goal_name = "orbit";
      break;
    case GoalKind::Land:
      goal_name = "landing";
      break;
    case GoalKind::OnboardMission:
      goal_name = "onboard mission";
      break;
    case GoalKind::None:
      break;
  }

  const bool is_native_takeoff =
    kind == GoalKind::Takeoff && flight_capabilities_.uses_native_takeoff();
  const bool requires_local_control =
    kind != GoalKind::Land && kind != GoalKind::OnboardMission && !is_native_takeoff;
  if (!flight_capabilities_.allows(requires_local_control)) {
    RCLCPP_WARN(
      get_logger(), "Rejecting %s goal: %s", goal_name,
      flight_capabilities_.enabled ? "operation excluded by the flight capability profile" :
      "flight commands are disabled");
    return false;
  }
  std::lock_guard<std::mutex> lock(control_mutex_);
  if (command_worker_stopping()) {
    return false;
  }
  const VehicleTelemetry telemetry = px4_adapter_->telemetry();
  if (telemetry.failsafe && kind != GoalKind::Land) {
    RCLCPP_WARN(get_logger(), "Rejecting %s: PX4 failsafe is active", goal_name);
    return false;
  }
  if (!has_fresh_control_telemetry(telemetry, true)) {
    const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
    const double position_age_sec = telemetry.local_observation.source_timestamp_us != 0U ?
      std::chrono::duration<double>(now - telemetry.local_observation.received).count() :
      std::numeric_limits<double>::quiet_NaN();
    const double status_age_sec = telemetry.status_observation.source_timestamp_us != 0U ?
      std::chrono::duration<double>(now - telemetry.status_observation.received).count() :
      std::numeric_limits<double>::quiet_NaN();
    const double land_age_sec = telemetry.land_observation.source_timestamp_us != 0U ?
      std::chrono::duration<double>(now - telemetry.land_observation.received).count() :
      std::numeric_limits<double>::quiet_NaN();
    RCLCPP_WARN(
      get_logger(), "Rejecting %s: telemetry unavailable or stale (position_valid=%s, "
      "position_age=%.2f s, status_age=%.2f s, land_age=%.2f s, position/status_limit=%.2f s, land_limit=%.2f s)",
      goal_name, telemetry.position_valid ? "true" : "false", position_age_sec,
      status_age_sec, land_age_sec, telemetry_timeout_sec_,
      std::max(telemetry_timeout_sec_, minimum_land_state_timeout_sec));
    return false;
  }
  if (require_yaw && (!telemetry.yaw_valid || !std::isfinite(telemetry.yaw_enu_rad))) {
    RCLCPP_WARN(
      get_logger(), "Rejecting %s: requested yaw requires valid telemetry "
      "(yaw_valid=%s, measured_yaw=%.3f rad, position=[%.2f, %.2f, %.2f] m, landed=%s)",
      goal_name, telemetry.yaw_valid ? "true" : "false", telemetry.yaw_enu_rad,
      telemetry.position_enu[0], telemetry.position_enu[1], telemetry.position_enu[2],
      telemetry.landed ? "true" : "false");
    return false;
  }
  if (kind == GoalKind::Orbit &&
    (!telemetry.velocity_valid || !std::isfinite(telemetry.velocity_enu[0]) ||
    !std::isfinite(telemetry.velocity_enu[1]) || !std::isfinite(telemetry.velocity_enu[2]) ||
    !telemetry.xy_global || !telemetry.z_global ||
    !std::isfinite(telemetry.reference_latitude_deg) ||
    !std::isfinite(telemetry.reference_longitude_deg) ||
    !std::isfinite(telemetry.reference_altitude_amsl_m) ||
    telemetry.reference_latitude_deg < -90.0 || telemetry.reference_latitude_deg > 90.0 ||
    telemetry.reference_longitude_deg < -180.0 || telemetry.reference_longitude_deg > 180.0))
  {
    RCLCPP_WARN(get_logger(), "Rejecting orbit goal: PX4 global reference or velocity is invalid");
    return false;
  }

  if (active_goal_ != GoalKind::None) {
    RCLCPP_WARN(get_logger(), "Rejecting %s goal: another flight goal is active", goal_name);
    return false;
  }
  const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
  const bool owns_offboard = validate_local_control(telemetry, now) &&
    local_control_->authority.phase == LocalPhase::Hold;
  if (requires_local_control &&
    (!local_supervisor_ || local_supervisor_->connection_id() == 0U ||
    telemetry.connection_epoch == 0U || goal_id == supervision::GoalId{}))
  {
    RCLCPP_WARN(get_logger(), "Rejecting %s goal: no authenticated local supervisor", goal_name);
    return false;
  }
  const bool can_enter_offboard = owns_offboard || telemetry.navigation_state ==
    px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
  if (((kind == GoalKind::Takeoff || kind == GoalKind::OnboardMission) &&
    (telemetry.armed || !telemetry.landed)) || (kind == GoalKind::Takeoff && telemetry.offboard) ||
    (is_native_takeoff && (!can_start_native_takeoff(telemetry) ||
    telemetry.navigation_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_TAKEOFF)) ||
    (kind == GoalKind::OnboardMission && (telemetry.in_transition_mode ||
    telemetry.vehicle_type != px4_msgs::msg::VehicleStatus::VEHICLE_TYPE_ROTARY_WING)) ||
    (kind == GoalKind::Navigate && (!telemetry.armed || !can_enter_offboard || telemetry.landed)) ||
    (kind == GoalKind::FollowTrajectory &&
    (!telemetry.armed || !can_enter_offboard || telemetry.landed)) ||
    (kind == GoalKind::Orbit && (!telemetry.armed || !can_enter_offboard || telemetry.landed ||
    telemetry.in_transition_mode || telemetry.vehicle_type !=
    px4_msgs::msg::VehicleStatus::VEHICLE_TYPE_ROTARY_WING)) ||
    (kind == GoalKind::Land && !telemetry.armed && !telemetry.landed))
  {
    RCLCPP_WARN(
      get_logger(),
      "Rejecting %s goal: incompatible PX4 state (armed=%s, offboard=%s, landed=%s, nav_state=%u)",
      goal_name, telemetry.armed ? "true" : "false", telemetry.offboard ? "true" : "false",
      telemetry.landed ? "true" : "false",
      static_cast<unsigned int>(telemetry.navigation_state));
    return false;
  }

  active_goal_ = kind;
  active_goal_id_ = goal_id;
  ++active_operation_;
  active_connection_epoch_ = telemetry.connection_epoch;
  reserved_native_takeoff_start_ = is_native_takeoff ?
    telemetry.geographic_position : std::nullopt;
  if (requires_local_control) {
    LocalAuthority authority;
    authority.entry_mode = telemetry.navigation_state;
    authority.connection_epoch = telemetry.connection_epoch;
    authority.frame_revision = telemetry.local_frame_revision;
    authority.operation_deadline = std::chrono::steady_clock::time_point::max();
    authority.requires_armed = kind != GoalKind::Takeoff;
    authority.requires_airborne = kind != GoalKind::Takeoff;
    authority.requires_velocity = kind == GoalKind::Orbit;
    authority.starts_disarmed = kind == GoalKind::Takeoff;
    if (require_yaw) {
      authority.heading_revision = telemetry.heading_revision;
    }
    LocalControl control{};
    control.authority = authority;
    control.goal_id = goal_id;
    pending_local_control_ = PendingLocalControl{
      control, local_supervisor_->connection_id(), now + supervisor_claim_timeout};
    reserved_start_position_ = telemetry.position_enu;
  } else {
    revoke_local_lease();
    local_control_.reset();
  }
  RCLCPP_INFO(
    get_logger(), "Accepted ROS %s goal; PX4 state: armed=%s, offboard=%s, landed=%s, "
    "yaw_valid=%s, yaw=%.3f rad, position=[%.2f, %.2f, %.2f] m",
    goal_name, telemetry.armed ? "true" : "false", telemetry.offboard ? "true" : "false",
    telemetry.landed ? "true" : "false", telemetry.yaw_valid ? "true" : "false",
    telemetry.yaw_enu_rad, telemetry.position_enu[0], telemetry.position_enu[1],
    telemetry.position_enu[2]);
  return true;
}

bool VehicleControlNode::has_fresh_control_telemetry(
  const VehicleTelemetry & telemetry, const bool require_land_state) const
{
  return telemetry.position_valid && telemetry.status_valid &&
         (!require_land_state || telemetry.land_state_valid) &&
         (!require_verified_px4_identity_ || has_verified_px4_identity(telemetry));
}

bool VehicleControlNode::has_verified_px4_identity(const VehicleTelemetry & telemetry) const
{
  return require_verified_px4_identity_ && telemetry.status_valid && onboard_mission_ &&
         onboard_mission_->has_verified_mavlink_identity();
}

bool VehicleControlNode::has_fresh_position(const VehicleTelemetry & telemetry) const
{
  return telemetry.position_valid;
}

bool VehicleControlNode::has_same_local_reference(
  const VehicleTelemetry & current, const VehicleTelemetry & reference) const
{
  return current.xy_global && current.z_global && reference.xy_global && reference.z_global &&
         current.connection_epoch == reference.connection_epoch &&
         current.local_frame_revision == reference.local_frame_revision;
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

bool VehicleControlNode::command_worker_stopping()
{
  std::lock_guard<std::mutex> lock(worker_mutex_);
  return worker_stopping_;
}

CommandOutcome VehicleControlNode::wait_for_command_result(
  const CommandExchange & exchange, const std::optional<LocalPhase> local_phase,
  const std::function<bool(const VehicleTelemetry &)> & predicate,
  const std::function<bool()> & is_cancelled)
{
  const CommandCleanup cleanup{*px4_adapter_, exchange};
  for (;;) {
    const bool is_canceled = is_cancelled() || command_worker_stopping();
    VehicleTelemetry telemetry;
    bool has_authority = false;
    bool has_postcondition = false;
    {
      std::lock_guard<std::mutex> lock(control_mutex_);
      telemetry = px4_adapter_->telemetry();
      has_postcondition = predicate(telemetry);
      has_authority = active_goal_ != GoalKind::None && active_operation_ == exchange.operation;
      if (has_authority && local_phase) {
        has_authority = validate_local_control(telemetry, std::chrono::steady_clock::now()) &&
          local_control_->goal_id == active_goal_id_ &&
          (local_control_->authority.phase == *local_phase || (has_postcondition &&
          ((*local_phase == LocalPhase::OffboardHandoff &&
          local_control_->authority.phase == LocalPhase::Motion) ||
          (*local_phase == LocalPhase::OrbitHandoff &&
          local_control_->authority.phase == LocalPhase::NativeOrbit))));
      }
    }
    const std::optional<CommandAcknowledgement> acknowledgement =
      px4_adapter_->command_acknowledgement(exchange);
    const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
    const std::optional<CommandOutcome> outcome = evaluate_command_transition(
      exchange, {now, telemetry, has_postcondition, has_authority, is_canceled}, acknowledgement);
    if (outcome) {
      return *outcome;
    }
    std::this_thread::sleep_until(std::min(exchange.transition_deadline, now + worker_poll_interval));
  }
}

CommandOutcome VehicleControlNode::request_transition(
  const std::string & transition_name, const CommandRequest & command,
  const std::function<bool(const VehicleTelemetry &)> & predicate,
  const std::function<bool()> & is_cancelled, std::string & failure_message,
  const std::optional<LocalPhase> required_local_phase,
  std::chrono::steady_clock::time_point operation_deadline,
  const std::optional<LocalPhase> handoff_phase, const VehicleTelemetry * expected_native_state)
{
  std::optional<CommandExchange> exchange;
  {
    std::lock_guard<std::mutex> lock(control_mutex_);
    const VehicleTelemetry telemetry = px4_adapter_->telemetry();
    const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
    if (command_worker_stopping() || is_cancelled()) {
      failure_message = "Goal canceled before " + transition_name;
      return {CommandOutcomeKind::Unavailable, CommandInterruption::Canceled};
    }
    if (telemetry.connection_epoch != active_connection_epoch_) {
      failure_message = "PX4 connection changed before " + transition_name;
      return {CommandOutcomeKind::Unavailable, CommandInterruption::ConnectionChanged};
    }
    if (telemetry.failsafe) {
      failure_message = "PX4 failsafe is active before " + transition_name;
      return {CommandOutcomeKind::Unavailable, CommandInterruption::Failsafe};
    }
    if (!has_fresh_control_telemetry(telemetry, true) || telemetry.in_transition_mode) {
      failure_message = "PX4 state no longer permits " + transition_name;
      return {CommandOutcomeKind::Unavailable, CommandInterruption::TelemetryUnavailable};
    }
    if (active_goal_ == GoalKind::None || !flight_capabilities_.enabled ||
      (handoff_phase && !required_local_phase) ||
      (required_local_phase &&
      (!validate_local_control(telemetry, now) || local_control_->goal_id != active_goal_id_ ||
      local_control_->authority.phase != *required_local_phase)))
    {
      failure_message = "Flight authority was lost before " + transition_name;
      return {CommandOutcomeKind::Unavailable, CommandInterruption::AuthorityLost};
    }
    if ((expected_native_state &&
      (telemetry.connection_epoch != expected_native_state->connection_epoch ||
      telemetry.navigation_state != expected_native_state->navigation_state ||
      telemetry.armed != expected_native_state->armed ||
      telemetry.landed != expected_native_state->landed)) ||
      (command.command == px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM &&
      !telemetry.landed))
    {
      failure_message = "PX4 command preconditions changed before " + transition_name;
      return {CommandOutcomeKind::Unavailable, CommandInterruption::AuthorityLost};
    }
    if (required_local_phase) {
      operation_deadline = std::min(operation_deadline, local_control_->authority.operation_deadline);
      if (*required_local_phase == LocalPhase::Entering) {
        operation_deadline = std::min(operation_deadline, local_control_->authority.prestream_deadline);
      }
    }
    if (now >= operation_deadline) {
      failure_message = "Operation deadline expired before " + transition_name;
      return {CommandOutcomeKind::Unavailable};
    }
    if (predicate(telemetry)) {
      return {CommandOutcomeKind::AlreadySatisfied};
    }
    const std::chrono::steady_clock::time_point acknowledgement_deadline =
      std::min(operation_deadline, deadline_after(command_ack_timeout_sec_));
    const std::chrono::steady_clock::time_point transition_deadline =
      std::min(operation_deadline, deadline_after(command_ack_timeout_sec_ + transition_timeout_sec_));
    if (command_worker_stopping() || is_cancelled()) {
      failure_message = "Goal canceled before " + transition_name;
      return {CommandOutcomeKind::Unavailable, CommandInterruption::Canceled};
    }
    if (handoff_phase == LocalPhase::OrbitHandoff) {
      local_control_->target_position.reset();
      local_control_->authority.phase = *handoff_phase;
    }
    exchange = px4_adapter_->begin_command(
      command, get_clock()->now().nanoseconds() / 1000, active_operation_, telemetry,
      acknowledgement_deadline, transition_deadline);
    if (handoff_phase == LocalPhase::OffboardHandoff && exchange && !exchange->publication_error) {
      local_control_->authority.phase = *handoff_phase;
    }
  }
  if (!exchange) {
    failure_message = "PX4 command transport or send preconditions unavailable for " + transition_name;
    return {CommandOutcomeKind::Unavailable};
  }
  const CommandOutcome outcome = wait_for_command_result(
    *exchange, handoff_phase ? handoff_phase : required_local_phase, predicate, is_cancelled);
  if (outcome.succeeded()) {
    RCLCPP_INFO(
      get_logger(), "Fresh PX4 telemetry confirmed %s (command=%u, exchange=%s)",
      transition_name.c_str(), static_cast<unsigned int>(command.command),
      std::to_string(exchange->generation).c_str());
  } else {
    failure_message = describe_command_outcome(transition_name, command.command, outcome);
    if (exchange->publication_error) {
      failure_message += ". Local PX4 command send reported an error";
    }
    RCLCPP_WARN(get_logger(), "%s", failure_message.c_str());
  }
  return outcome;
}

bool VehicleControlNode::wait_for_prestream(
  const std::function<bool()> & is_cancelled, std::string & failure_message)
{
  while (!is_cancelled()) {
    {
      std::lock_guard<std::mutex> lock(control_mutex_);
      const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
      if (!validate_local_control(px4_adapter_->telemetry(), now) ||
        local_control_->authority.phase != LocalPhase::Prestream)
      {
        failure_message = "Offboard prestream lost authority or reached its deadline";
        return false;
      }
      if (local_control_->first_heartbeat_at != std::chrono::steady_clock::time_point{} &&
        now - local_control_->first_heartbeat_at >= prestream_duration)
      {
        local_control_->authority.phase = LocalPhase::Entering;
        return true;
      }
    }
    std::this_thread::sleep_for(worker_poll_interval);
  }
  failure_message = "goal canceled during Offboard prestream";
  return false;
}

bool VehicleControlNode::validate_local_control(
  const VehicleTelemetry & telemetry, const std::chrono::steady_clock::time_point now)
{
  if (command_worker_stopping()) {
    return false;
  }
  service_local_supervision(telemetry, now);
  return local_control_ && local_control_->authority.phase != LocalPhase::Revoked;
}

void VehicleControlNode::revoke_local_lease()
{
  local_lease_.reset();
  if (local_control_) {
    local_control_->authority.phase = LocalPhase::Revoked;
    local_control_->target_position.reset();
  }
}

void VehicleControlNode::service_local_supervision(
  const VehicleTelemetry & telemetry, const std::chrono::steady_clock::time_point now)
{
  if (!local_supervisor_) {
    return;
  }
  const std::uint64_t prior_connection_id = local_supervisor_->connection_id();
  const std::optional<supervision::Request> request = local_supervisor_->receive();
  const std::uint64_t connection_id = local_supervisor_->connection_id();
  if (connection_id != prior_connection_id) {
    last_supervisor_sequence_ = 0;
    if (prior_connection_id != 0U) {
      pending_local_control_.reset();
      revoke_local_lease();
    }
  }
  if (local_control_ && local_control_->authority.phase != LocalPhase::Revoked) {
    LocalControl & control = *local_control_;
    const bool owns_current_goal = local_lease_ && local_lease_->goal == control.goal_id &&
      supervision::is_lease_current(*local_lease_, connection_id, telemetry.connection_epoch, now);
    const LocalPhase next_phase =
      evaluate_local_authority(control.authority, telemetry, owns_current_goal, now);
    if (next_phase == LocalPhase::Revoked) {
      revoke_local_lease();
      pending_local_control_.reset();
      local_supervisor_->disconnect();
      return;
    }
    control.authority.phase = next_phase;
  }
  if (!request) {
    return;
  }
  const bool can_consider_claim = pending_local_control_ &&
    pending_local_control_->supervisor_connection_id == connection_id &&
    now < pending_local_control_->claim_deadline;
  const std::optional<supervision::GoalId> pending_goal = can_consider_claim ?
    std::optional<supervision::GoalId>(pending_local_control_->control.goal_id) : std::nullopt;
  const bool can_claim = can_consider_claim &&
    evaluate_local_authority(
      pending_local_control_->control.authority, telemetry, true, now) == LocalPhase::Pending;
  const bool is_retained_hold = local_control_ && local_control_->authority.phase == LocalPhase::Hold;
  const supervision::LeaseDecision decision = supervision::decide(
    {connection_id, last_supervisor_sequence_, telemetry.connection_epoch, pending_goal,
      local_lease_, can_claim, is_retained_hold}, *request, now);
  if (!local_supervisor_->respond(decision.response) || decision.should_close) {
    local_supervisor_->disconnect();
    pending_local_control_.reset();
    revoke_local_lease();
    return;
  }
  last_supervisor_sequence_ = request->sequence;
  if (!decision.lease) {
    revoke_local_lease();
    return;
  }
  local_lease_ = decision.lease;
  if (request->operation == supervision::Operation::Claim &&
    decision.response.phase == supervision::Phase::Owned && pending_local_control_)
  {
    local_control_ = std::move(pending_local_control_->control);
    pending_local_control_.reset();
  }
}

bool VehicleControlNode::start_local_control(
  const std::chrono::steady_clock::time_point & deadline, const std::function<bool()> & is_interrupted,
  std::string & failure_message)
{
  while (!is_interrupted()) {
    {
      std::lock_guard<std::mutex> lock(control_mutex_);
      const VehicleTelemetry telemetry = px4_adapter_->telemetry();
      const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
      if (validate_local_control(telemetry, now) && local_control_->goal_id == active_goal_id_) {
        LocalControl & control = *local_control_;
        if (control.authority.phase != LocalPhase::Pending &&
          control.authority.phase != LocalPhase::NativeOrbit)
        {
          break;
        }
        control.target_position = telemetry.position_enu;
        control.target_yaw_rad.reset();
        control.look_at_position.reset();
        control.authority.entry_mode = telemetry.navigation_state;
        control.authority.operation_deadline = std::min(control.authority.operation_deadline, deadline);
        control.authority.prestream_deadline = now + maximum_prestream_duration;
        control.first_heartbeat_at = {};
        control.authority.phase = telemetry.offboard && active_goal_ != GoalKind::Takeoff ?
          LocalPhase::Motion : LocalPhase::Prestream;
        return true;
      }
      if (!pending_local_control_ || now >= deadline || now >= pending_local_control_->claim_deadline) {
        break;
      }
    }
    std::this_thread::sleep_for(worker_poll_interval);
  }
  failure_message = "No current supervisor claim or PX4 authority for this local goal";
  return false;
}

bool VehicleControlNode::read_local_control(VehicleTelemetry & telemetry)
{
  std::lock_guard<std::mutex> lock(control_mutex_);
  telemetry = px4_adapter_->telemetry();
  return validate_local_control(telemetry, std::chrono::steady_clock::now());
}

void VehicleControlNode::release_local_control()
{
  std::lock_guard<std::mutex> lock(control_mutex_);
  pending_local_control_.reset();
  if (local_control_ && local_control_->goal_id == active_goal_id_) {
    revoke_local_lease();
  }
}

bool VehicleControlNode::retain_local_hold()
{
  std::lock_guard<std::mutex> lock(control_mutex_);
  const VehicleTelemetry telemetry = px4_adapter_->telemetry();
  const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
  if (!validate_local_control(telemetry, now) || local_control_->goal_id != active_goal_id_ ||
    local_control_->authority.phase != LocalPhase::Motion || !local_control_->target_position || !telemetry.armed || telemetry.landed ||
    !telemetry.velocity_valid)
  {
    return false;
  }
  LocalControl & control = *local_control_;
  control.authority.phase = LocalPhase::Hold;
  control.authority.requires_armed = true;
  control.authority.requires_airborne = true;
  control.authority.requires_velocity = true;
  control.authority.operation_deadline = std::chrono::steady_clock::time_point::max();
  control.authority.heading_revision.reset();
  control.target_yaw_rad.reset();
  control.look_at_position.reset();
  return true;
}

void VehicleControlNode::publish_state()
{
  const VehicleTelemetry telemetry = px4_adapter_->telemetry();
  swarm_interfaces::msg::VehicleState state{};
  state.header.stamp = now();
  const std::string vehicle_namespace(get_namespace());
  state.header.frame_id = vehicle_namespace == "/" ?
    "local_enu" : vehicle_namespace.substr(1) + "/local_enu";
  state.position.x = telemetry.position_enu[0];
  state.position.y = telemetry.position_enu[1];
  state.position.z = telemetry.position_enu[2];
  state.velocity.x = telemetry.velocity_enu[0];
  state.velocity.y = telemetry.velocity_enu[1];
  state.velocity.z = telemetry.velocity_enu[2];
  state.position_valid = has_fresh_position(telemetry);
  state.velocity_valid = telemetry.velocity_valid;
  state.yaw_rad = static_cast<float>(telemetry.yaw_enu_rad);
  state.yaw_valid = telemetry.yaw_valid;
  state.setpoint_publication_count = telemetry.setpoint_publication_count;
  state.connection_epoch = telemetry.connection_epoch;
  state.local_frame_revision = telemetry.local_frame_revision;
  state.heading_revision = telemetry.heading_revision;
  state.local_sample_timestamp_us = telemetry.local_observation.sample_timestamp_us.value_or(0U);
  state.global_reference_valid = telemetry.xy_global && telemetry.z_global &&
    swarm_geometry::is_valid({
      telemetry.reference_latitude_deg, telemetry.reference_longitude_deg,
      telemetry.reference_altitude_amsl_m});
  if (state.global_reference_valid) {
    state.reference_latitude_deg = telemetry.reference_latitude_deg;
    state.reference_longitude_deg = telemetry.reference_longitude_deg;
    state.reference_altitude_amsl_m = telemetry.reference_altitude_amsl_m;
  }
  state.global_position_valid = telemetry.geographic_position.has_value();
  if (telemetry.geographic_position) {
    state.geographic_position = swarm_geometry::to_message(*telemetry.geographic_position);
    state.horizontal_position_uncertainty_m = telemetry.horizontal_position_uncertainty_m;
    state.vertical_position_uncertainty_m = telemetry.vertical_position_uncertainty_m;
  }
  state.status_valid = telemetry.status_valid;
  state.px4_identity_verified = has_verified_px4_identity(telemetry);
  state.armed = telemetry.armed;
  state.offboard = telemetry.offboard;
  state.holding = state.status_valid && telemetry.navigation_state ==
    px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
  state.mission = state.status_valid && telemetry.navigation_state ==
    px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_MISSION;
  state.failsafe = telemetry.failsafe;
  state.land_state_valid = telemetry.land_state_valid;
  state.landed = telemetry.landed;
  state.battery_available = telemetry.battery_available;
  state.battery_percentage = telemetry.battery_percentage;
  state_publisher_->publish(state);
}

void VehicleControlNode::publish_control_setpoint()
{
  if (!flight_capabilities_.allows(true)) {
    return;
  }
  // PX4 subscriptions and this timer share the default mutually exclusive callback group.
  std::lock_guard<std::mutex> lock(control_mutex_);
  const VehicleTelemetry telemetry = px4_adapter_->telemetry();
  const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
  if (!validate_local_control(telemetry, now)) {
    return;
  }
  LocalControl & control = *local_control_;
  const bool is_prestream = control.authority.phase == LocalPhase::Prestream ||
    control.authority.phase == LocalPhase::Entering ||
    control.authority.phase == LocalPhase::OffboardHandoff;
  if (!control.target_position ||
    (!is_prestream && control.authority.phase != LocalPhase::Motion &&
    control.authority.phase != LocalPhase::Hold))
  {
    return;
  }
  if (control.look_at_position && control.target_yaw_rad) {
    const std::optional<double> look_at_yaw_rad = yaw_toward_position(
      telemetry.position_enu, *control.look_at_position);
    if (look_at_yaw_rad) {
      const double elapsed_sec =
        std::chrono::duration<double>(now - control.look_at_updated_at).count();
      const double maximum_yaw_change_rad = maximum_look_at_yaw_rate_radps * elapsed_sec;
      const double requested_yaw_change_rad = angular_error(
        *look_at_yaw_rad, *control.target_yaw_rad);
      const double applied_yaw_change_rad = std::clamp(
        requested_yaw_change_rad, -maximum_yaw_change_rad, maximum_yaw_change_rad);
      const double next_yaw_rad = *control.target_yaw_rad + applied_yaw_change_rad;
      control.target_yaw_rad = std::atan2(std::sin(next_yaw_rad), std::cos(next_yaw_rad));
      control.look_at_updated_at = now;
    }
  }
  const std::int64_t timestamp_us = get_clock()->now().nanoseconds() / 1000;
  if (timestamp_us <= 0 || !can_encode_position_setpoint(
      *control.target_position, control.target_yaw_rad) || !local_lease_ ||
    !supervision::is_lease_current(
      *local_lease_, local_supervisor_->connection_id(), telemetry.connection_epoch,
      std::chrono::steady_clock::now()))
  {
    revoke_local_lease();
    return;
  }
  if (is_prestream) {
    px4_adapter_->publish_offboard_heartbeat(timestamp_us);
    if (control.first_heartbeat_at == std::chrono::steady_clock::time_point{}) {
      control.first_heartbeat_at = now;
    }
    return;
  }
  if (!px4_adapter_->publish_position_setpoint(
      *control.target_position, timestamp_us, control.target_yaw_rad))
  {
    revoke_local_lease();
  }
}

void VehicleControlNode::finish_goal()
{
  std::lock_guard<std::mutex> lock(control_mutex_);
  active_goal_ = GoalKind::None;
  active_goal_id_ = {};
  reserved_native_takeoff_start_.reset();
  landing_command_started_ = false;
  pending_local_control_.reset();
  if (local_control_ && local_control_->authority.phase != LocalPhase::Hold) {
    revoke_local_lease();
    local_control_.reset();
  }
}

template<typename ActionT>
void VehicleControlNode::enqueue_goal(
  const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & handle,
  std::function<void()> job)
{
  std::function<void()> accepted_work = [this, handle, job = std::move(job)]() {
      const char * fallback_failure = "Vehicle worker returned without completing the goal";
      std::string failure;
      bool worker_failed = false;
      try {
        if (command_worker_stopping()) {
          throw std::runtime_error("Vehicle controller is stopping");
        }
        job();
      } catch (const std::exception & exception) {
        worker_failed = true;
        failure = exception.what();
      } catch (...) {
        worker_failed = true;
        fallback_failure = "Vehicle worker threw a nonstandard exception";
      }
      try {
        const bool unfinished = handle->is_active();
        if (unfinished || worker_failed) {
          release_local_control();
          if constexpr (std::is_same_v<ActionT, FlyMission>) {
            if (onboard_mission_) {
              onboard_mission_->end_execution();
            }
          }
        }
        if (unfinished && rclcpp::ok()) {
          auto result = std::make_shared<typename ActionT::Result>();
          result->success = false;
          result->message = failure.empty() ? fallback_failure : std::move(failure);
          handle->abort(result);
        }
      } catch (const std::exception & exception) {
        RCLCPP_ERROR(get_logger(), "Could not complete accepted vehicle goal: %s", exception.what());
      } catch (...) {
        RCLCPP_ERROR(get_logger(), "Could not complete accepted vehicle goal due to an unknown error");
      }
      finish_goal();
    };
  {
    std::lock_guard<std::mutex> lock(worker_mutex_);
    if (!worker_stopping_) {
      worker_jobs_.push_back(std::move(accepted_work));
      worker_condition_.notify_one();
      return;
    }
  }
  accepted_work();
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
    job();
  }
}

void VehicleControlNode::execute_takeoff(const std::shared_ptr<TakeoffHandle> & goal_handle)
{
  std::shared_ptr<Takeoff::Result> result = std::make_shared<Takeoff::Result>();
  const std::shared_ptr<const Takeoff::Goal> goal = goal_handle->get_goal();
  const std::function<bool()> is_cancelled =
    [this, goal_handle]() {
      return goal_handle->is_canceling() || command_worker_stopping() || !rclcpp::ok();
    };
  const std::chrono::steady_clock::time_point goal_deadline = deadline_after(takeoff_timeout_sec_);
  std::string failure_message;
  bool command_effect_uncertain = false;
  Position start_position{};
  RCLCPP_INFO(
    get_logger(), "Starting takeoff execution (target_altitude=%.2f m)",
    static_cast<double>(goal->altitude_m));
  try {
    {
      std::lock_guard<std::mutex> lock(control_mutex_);
      start_position = reserved_start_position_;
    }
    if (!start_local_control(goal_deadline, is_cancelled, failure_message) ||
      !wait_for_prestream(is_cancelled, failure_message))
    {
      throw std::runtime_error(failure_message);
    }

    const CommandOutcome offboard = request_transition(
      "Offboard mode",
      {px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE,
        custom_mode_enabled, offboard_custom_mode},
      [](const VehicleTelemetry & current) {return current.offboard;},
      is_cancelled, failure_message, LocalPhase::Entering, goal_deadline, LocalPhase::OffboardHandoff);
    command_effect_uncertain = offboard.has_uncertain_effect();
    if (!offboard.succeeded()) {
      throw std::runtime_error(failure_message);
    }

    const CommandOutcome arming = request_transition(
      "arming",
      {px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, arm_command_value},
      [](const VehicleTelemetry & telemetry) {return telemetry.armed;},
      is_cancelled, failure_message, LocalPhase::Motion);
    if (!arming.succeeded()) {
      command_effect_uncertain = arming.has_uncertain_effect() ||
        arming.kind == CommandOutcomeKind::Confirmed;
      throw std::runtime_error(failure_message);
    }

    Position target_position = start_position;
    target_position[2] += static_cast<double>(goal->altitude_m);
    {
      std::lock_guard<std::mutex> lock(control_mutex_);
      local_control_->authority.requires_armed = true;
      local_control_->target_position = target_position;
    }

    std::chrono::steady_clock::time_point last_feedback = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() < goal_deadline) {
      if (is_cancelled()) {
        failure_message = "goal canceled";
        throw std::runtime_error(failure_message);
      }
      VehicleTelemetry telemetry;
      if (!read_local_control(telemetry)) {
        failure_message = "PX4 stopped authorizing local control during takeoff";
        throw std::runtime_error(failure_message);
      }
      if (!telemetry.landed &&
        distance(telemetry.position_enu, target_position) <= default_position_tolerance_m_)
      {
        if (!retain_local_hold()) {
          throw std::runtime_error("Takeoff lost local authority before hold handoff");
        }
        result->success = true;
        result->message = "Takeoff altitude reached";
        RCLCPP_INFO(
          get_logger(), "Takeoff succeeded at target altitude %.2f m",
          static_cast<double>(goal->altitude_m));
        goal_handle->succeed(result);
        return;
      }
      if (std::chrono::steady_clock::now() - last_feedback >= feedback_interval) {
        std::shared_ptr<Takeoff::Feedback> feedback = std::make_shared<Takeoff::Feedback>();
        feedback->current_altitude_m = static_cast<float>(
          telemetry.position_enu[2] - start_position[2]);
        feedback->target_altitude_m = goal->altitude_m;
        goal_handle->publish_feedback(feedback);
        last_feedback = std::chrono::steady_clock::now();
      }
      std::this_thread::sleep_for(worker_poll_interval);
    }
    failure_message = "takeoff timed out before reaching the requested altitude";
    throw std::runtime_error(failure_message);
  } catch (const std::exception & exception) {
    release_local_control();
    result->success = false;
    const VehicleTelemetry telemetry = px4_adapter_->telemetry();
    const double climbed_m = telemetry.position_valid &&
      is_finite_position(telemetry.position_enu) ?
      telemetry.position_enu[2] - start_position[2] :
      std::numeric_limits<double>::quiet_NaN();
    std::ostringstream diagnostic;
    diagnostic << exception.what() << " (climbed=" << climbed_m
               << " m, requested_altitude=" << goal->altitude_m
               << " m, position_tolerance=" << default_position_tolerance_m_
               << " m, armed=" << (telemetry.armed ? "true" : "false")
               << ", offboard=" << (telemetry.offboard ? "true" : "false")
               << ", landed=" << (telemetry.landed ? "true" : "false")
               << ", nav_state=" << static_cast<unsigned int>(telemetry.navigation_state)
               << ')';
    result->message = diagnostic.str();
    const bool was_cancelled = goal_handle->is_canceling();
    if (was_cancelled && !command_effect_uncertain) {
      RCLCPP_WARN(get_logger(), "Takeoff canceled: %s", result->message.c_str());
      goal_handle->canceled(result);
    } else {
      RCLCPP_ERROR(get_logger(), "Takeoff failed: %s", result->message.c_str());
      goal_handle->abort(result);
    }
  }
}

void VehicleControlNode::execute_native_takeoff(const std::shared_ptr<TakeoffHandle> & goal_handle)
{
  using VehicleCommand = px4_msgs::msg::VehicleCommand;
  using VehicleStatus = px4_msgs::msg::VehicleStatus;
  const double requested_height_m = static_cast<double>(goal_handle->get_goal()->altitude_m);
  const std::chrono::steady_clock::time_point deadline = deadline_after(takeoff_timeout_sec_);
  const std::function<bool()> is_stopping =
    [this]() {return command_worker_stopping() || !rclcpp::ok();};
  const std::function<bool()> is_interrupted = [&]() {
      return goal_handle->is_canceling() || is_stopping() ||
             std::chrono::steady_clock::now() >= deadline;
    };
  std::shared_ptr<Takeoff::Result> result = std::make_shared<Takeoff::Result>();
  std::string failure_message;
  bool arm_may_have_applied = false;
  bool confirmed_native_hold = false;
  try {
    std::optional<GlobalPosition> admitted_start;
    {
      std::lock_guard<std::mutex> lock(control_mutex_);
      admitted_start = reserved_native_takeoff_start_;
    }
    const VehicleTelemetry initial = px4_adapter_->telemetry();
    if (is_interrupted() || !onboard_mission_ || !admitted_start ||
      !can_start_native_takeoff(initial) ||
      initial.navigation_state == VehicleStatus::NAVIGATION_STATE_AUTO_TAKEOFF)
    {
      throw std::runtime_error("Native takeoff requires confirmed landed, disarmed PX4 preflight state");
    }
    const double px4_height_m = static_cast<double>(onboard_mission_->read_takeoff_height(is_interrupted));
    RCLCPP_INFO(
      get_logger(), "Live PX4 MIS_TAKEOFF_ALT %.3f m, requested native takeoff %.3f m",
      px4_height_m, requested_height_m);
    if (!swarm_interfaces::takeoff_heights_match(px4_height_m, requested_height_m)) {
      throw std::runtime_error("Requested takeoff height differs from the live PX4 MIS_TAKEOFF_ALT");
    }
    const VehicleTelemetry reference = px4_adapter_->telemetry();
    if (!can_start_native_takeoff(reference) || initial.connection_epoch != reference.connection_epoch ||
      initial.navigation_state != reference.navigation_state)
    {
      throw std::runtime_error("PX4 state changed during native takeoff preflight");
    }
    const std::optional<Position> start_drift =
      global_to_enu(*reference.geographic_position, *admitted_start);
    if (!start_drift || distance(*start_drift, Position{}) > maximum_native_takeoff_start_drift_m ||
      std::abs((*start_drift)[2]) > default_position_tolerance_m_)
    {
      throw std::runtime_error("Vehicle moved from the accepted native takeoff start");
    }
    const double starting_altitude_amsl_m = admitted_start->altitude_amsl_m;
    const float unset = std::numeric_limits<float>::quiet_NaN();
    const CommandOutcome mode = request_transition(
      "native Takeoff mode",
      {VehicleCommand::VEHICLE_CMD_NAV_TAKEOFF, 0.0F, 0.0F, 0.0F, unset,
        std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN(), unset},
      [](const VehicleTelemetry & telemetry) {
        return telemetry.navigation_state == VehicleStatus::NAVIGATION_STATE_AUTO_TAKEOFF;
      }, is_interrupted, failure_message, std::nullopt, deadline, std::nullopt, &reference);
    if (!mode.succeeded()) {
      throw std::runtime_error(failure_message);
    }
    const VehicleTelemetry before_arm = px4_adapter_->telemetry();
    if (!can_start_native_takeoff(before_arm) ||
      before_arm.navigation_state != VehicleStatus::NAVIGATION_STATE_AUTO_TAKEOFF ||
      before_arm.connection_epoch != reference.connection_epoch)
    {
      throw std::runtime_error("PX4 left native Takeoff or lost preflight eligibility before arming");
    }
    const CommandOutcome arming = request_transition(
      "native takeoff arming",
      {VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, arm_command_value},
      [](const VehicleTelemetry & telemetry) {
        return telemetry.armed && telemetry.navigation_state == VehicleStatus::NAVIGATION_STATE_AUTO_TAKEOFF;
      }, is_interrupted, failure_message, std::nullopt, deadline, std::nullopt, &before_arm);
    arm_may_have_applied = arming.succeeded() || arming.has_uncertain_effect();
    if (!arm_may_have_applied) {
      throw std::runtime_error(failure_message);
    }

    bool has_observed_arm = arming.succeeded();
    bool has_observed_hold = false;
    std::optional<std::chrono::steady_clock::time_point> settled_since;
    std::chrono::steady_clock::time_point last_feedback{};
    while (!is_stopping() && std::chrono::steady_clock::now() < deadline) {
      const VehicleTelemetry telemetry = px4_adapter_->telemetry();
      const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
      const NativeTakeoffState state = observe_native_takeoff(
        telemetry, reference.connection_epoch, starting_altitude_amsl_m,
        requested_height_m, default_position_tolerance_m_, has_observed_arm, has_observed_hold);
      if (state == NativeTakeoffState::AuthorityLost) {
        throw std::runtime_error("PX4 takeover or invalid telemetry interrupted native takeoff");
      }
      has_observed_hold = has_observed_hold ||
        telemetry.navigation_state == VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
      has_observed_arm = has_observed_arm || telemetry.armed;
      if (state == NativeTakeoffState::SettledHold) {
        if (!settled_since) {
          settled_since = now;
        } else if (now - *settled_since >= hold_settle_duration) {
          confirmed_native_hold = true;
          if (goal_handle->is_canceling()) {
            result->message = "Native takeoff canceled after arming. PX4 reached settled native Hold.";
            goal_handle->canceled(result);
          } else {
            result->success = true;
            result->message = "PX4 reached the requested height and settled in native Hold";
            goal_handle->succeed(result);
          }
          return;
        }
      } else {
        settled_since.reset();
      }
      if (now - last_feedback >= feedback_interval) {
        std::shared_ptr<Takeoff::Feedback> feedback = std::make_shared<Takeoff::Feedback>();
        feedback->current_altitude_m = static_cast<float>(
          telemetry.geographic_position->altitude_amsl_m - starting_altitude_amsl_m);
        feedback->target_altitude_m = goal_handle->get_goal()->altitude_m;
        goal_handle->publish_feedback(feedback);
        last_feedback = now;
      }
      std::this_thread::sleep_for(worker_poll_interval);
    }
    throw std::runtime_error("Native takeoff did not confirm settled PX4 Hold before its deadline");
  } catch (const std::exception & exception) {
    result->message = exception.what();
    result->success = false;
    if ((!arm_may_have_applied || confirmed_native_hold) && goal_handle->is_canceling()) {
      goal_handle->canceled(result);
    } else {
      goal_handle->abort(result);
    }
  }
}

void VehicleControlNode::execute_navigation(const std::shared_ptr<NavigateHandle> & goal_handle)
{
  std::shared_ptr<NavigateTo::Result> result = std::make_shared<NavigateTo::Result>();
  result->final_distance_m = std::numeric_limits<float>::quiet_NaN();
  result->final_yaw_error_rad = std::numeric_limits<float>::quiet_NaN();
  const VehicleTelemetry reference_telemetry = px4_adapter_->telemetry();
  const std::optional<NavigateTo::Goal> resolved = local_navigation_goal(*goal_handle->get_goal(), reference_telemetry);
  const std::shared_ptr<const NavigateTo::Goal> goal = std::make_shared<NavigateTo::Goal>(
    resolved ? *resolved : *goal_handle->get_goal());
  const double tolerance = goal->position_tolerance_m == 0.0F ?
    default_position_tolerance_m_ : static_cast<double>(goal->position_tolerance_m);
  const double timeout = goal->timeout_sec == 0.0F ?
    default_navigation_timeout_sec_ : static_cast<double>(goal->timeout_sec);
  const Position target_position{
    goal->target_position.x, goal->target_position.y, goal->target_position.z};
  const Position look_at_position{
    goal->look_at_position.x, goal->look_at_position.y, goal->look_at_position.z};
  const std::chrono::steady_clock::time_point deadline = deadline_after(timeout);
  const std::function<bool()> is_cancelled =
    [this, goal_handle]() {
      return goal_handle->is_canceling() || command_worker_stopping() || !rclcpp::ok();
    };
  const std::function<bool()> is_shutdown =
    [this]() {return command_worker_stopping() || !rclcpp::ok();};
  std::chrono::steady_clock::time_point last_feedback = std::chrono::steady_clock::now();
  std::chrono::steady_clock::time_point yaw_settled_since{};
  std::string failure_message;
  RCLCPP_INFO(
    get_logger(), "Starting navigation (target_enu=[%.2f, %.2f, %.2f] m, tolerance=%.2f m, "
    "timeout=%.1f s)", target_position[0], target_position[1], target_position[2], tolerance,
    timeout);

  try {
    if (!resolved) {
      throw std::runtime_error("Navigation geographic position or reference is unavailable");
    }
    if (is_cancelled() || !start_local_control(deadline, is_cancelled, failure_message)) {
      throw std::runtime_error(is_cancelled() ? "goal canceled before navigation" : failure_message);
    }
    if (!reference_telemetry.offboard && !establish_offboard_hold(failure_message, is_cancelled)) {
      throw std::runtime_error(failure_message);
    }
    {
      std::lock_guard<std::mutex> lock(control_mutex_);
      const VehicleTelemetry current = px4_adapter_->telemetry();
      if (!validate_local_control(current, std::chrono::steady_clock::now()) ||
        local_control_->authority.phase != LocalPhase::Motion ||
        current.connection_epoch != reference_telemetry.connection_epoch ||
        current.local_frame_revision != reference_telemetry.local_frame_revision)
      {
        throw std::runtime_error("Local frame or authority changed before navigation");
      }
      local_control_->target_position = target_position;
      if (goal->look_at_target) {
        local_control_->look_at_position = look_at_position;
        local_control_->target_yaw_rad = current.yaw_enu_rad;
        local_control_->look_at_updated_at = std::chrono::steady_clock::now();
      }
    }
    while (std::chrono::steady_clock::now() < deadline) {
      if (is_cancelled()) {
        result->success = false;
        result->message = "Navigation cancellation is braking into Offboard hold";
        const VehicleTelemetry telemetry = px4_adapter_->telemetry();
        if (telemetry.position_valid) {
          result->final_distance_m = static_cast<float>(
            distance(telemetry.position_enu, target_position));
        }
        if (goal->look_at_target && telemetry.position_valid && telemetry.yaw_valid &&
          is_finite_position(telemetry.position_enu) && std::isfinite(telemetry.yaw_enu_rad))
        {
          const std::optional<double> expected_yaw_rad = yaw_toward_position(
            telemetry.position_enu, look_at_position);
          if (expected_yaw_rad.has_value()) {
            result->final_yaw_error_rad = static_cast<float>(std::abs(angular_error(
                *expected_yaw_rad, telemetry.yaw_enu_rad)));
          }
        }
        if (!establish_offboard_hold(
            failure_message, is_shutdown, false, navigation_cancel_hold_timeout_sec) ||
          !retain_local_hold())
        {
          release_local_control();
          result->message = "Navigation cancellation hold unconfirmed: " + failure_message;
          goal_handle->abort(result);
          return;
        }
        const VehicleTelemetry stopped = px4_adapter_->telemetry();
        result->final_distance_m = static_cast<float>(distance(stopped.position_enu, target_position));
        result->message = "Navigation canceled; position and velocity settled in Offboard hold";
        goal_handle->canceled(result);
        return;
      }
      VehicleTelemetry telemetry;
      if (!read_local_control(telemetry)) {
        failure_message = "PX4 stopped authorizing local control during navigation";
        throw std::runtime_error(failure_message);
      }
      const double target_distance = distance(telemetry.position_enu, target_position);
      result->final_distance_m = static_cast<float>(target_distance);
      bool is_yaw_settled = !goal->look_at_target;
      if (goal->look_at_target) {
        const std::optional<double> expected_yaw_rad = yaw_toward_position(
          telemetry.position_enu, look_at_position);
        double target_yaw_rad = telemetry.yaw_enu_rad;
        if (expected_yaw_rad.has_value()) {
          target_yaw_rad = *expected_yaw_rad;
        } else {
          std::lock_guard<std::mutex> lock(control_mutex_);
          if (local_control_->target_yaw_rad) {
            target_yaw_rad = *local_control_->target_yaw_rad;
          }
        }
        const double yaw_error_rad = std::abs(angular_error(
            target_yaw_rad, telemetry.yaw_enu_rad));
        result->final_yaw_error_rad = static_cast<float>(yaw_error_rad);
        is_yaw_settled = target_distance <= tolerance &&
          yaw_error_rad <= default_yaw_tolerance_rad_;
        if (is_yaw_settled) {
          if (yaw_settled_since == std::chrono::steady_clock::time_point{}) {
            yaw_settled_since = std::chrono::steady_clock::now();
          } else if (std::chrono::steady_clock::now() - yaw_settled_since >=
            std::chrono::duration<double>(minimum_navigation_yaw_settle_duration_sec))
          {
            if (!retain_local_hold()) {
              throw std::runtime_error("Navigation lost local authority before hold handoff");
            }
            result->success = true;
            result->message = "Navigation target reached and look-at yaw settled";
            RCLCPP_INFO(
              get_logger(), "Navigation succeeded (distance=%.2f m, yaw_error=%.2f rad)",
              target_distance, yaw_error_rad);
            goal_handle->succeed(result);
            return;
          }
        } else {
          yaw_settled_since = std::chrono::steady_clock::time_point{};
        }
      }
      if (!goal->look_at_target && target_distance <= tolerance) {
        if (!retain_local_hold()) {
          throw std::runtime_error("Navigation lost local authority before hold handoff");
        }
        result->success = true;
        result->message = "Navigation target reached";
        RCLCPP_INFO(
          get_logger(), "Navigation succeeded (remaining_distance=%.2f m)", target_distance);
        goal_handle->succeed(result);
        return;
      }
      if (std::chrono::steady_clock::now() - last_feedback >= feedback_interval) {
        std::shared_ptr<NavigateTo::Feedback> feedback =
          std::make_shared<NavigateTo::Feedback>();
        feedback->distance_to_target_m = static_cast<float>(target_distance);
        goal_handle->publish_feedback(feedback);
        last_feedback = std::chrono::steady_clock::now();
      }
      std::this_thread::sleep_for(worker_poll_interval);
    }
    failure_message = "navigation timed out before reaching the target";
    throw std::runtime_error(failure_message);
  } catch (const std::exception & exception) {
    release_local_control();
    result->success = false;
    const VehicleTelemetry telemetry = px4_adapter_->telemetry();
    double expected_yaw_rad = std::numeric_limits<double>::quiet_NaN();
    if (telemetry.position_valid && is_finite_position(telemetry.position_enu)) {
      result->final_distance_m = static_cast<float>(
        distance(telemetry.position_enu, target_position));
    }
    if (goal->look_at_target && telemetry.yaw_valid && std::isfinite(telemetry.yaw_enu_rad) &&
      telemetry.position_valid && is_finite_position(telemetry.position_enu))
    {
      const std::optional<double> target_yaw_rad = yaw_toward_position(
        telemetry.position_enu, look_at_position);
      if (target_yaw_rad.has_value()) {
        expected_yaw_rad = *target_yaw_rad;
        result->final_yaw_error_rad = static_cast<float>(std::abs(angular_error(
            *target_yaw_rad, telemetry.yaw_enu_rad)));
      }
    }
    std::ostringstream diagnostic;
    diagnostic << exception.what() << " (distance=" << result->final_distance_m
               << " m, position_tolerance=" << tolerance << " m, look_at="
               << (goal->look_at_target ? "true" : "false");
    if (goal->look_at_target) {
      diagnostic << ", yaw_valid=" << (telemetry.yaw_valid ? "true" : "false")
                 << ", target_yaw=" << expected_yaw_rad << " rad"
                 << ", measured_yaw=" << telemetry.yaw_enu_rad
                 << " rad, yaw_error=" << result->final_yaw_error_rad
                 << " rad, yaw_tolerance=" << default_yaw_tolerance_rad_ << " rad";
    }
    diagnostic << ')';
    result->message = diagnostic.str();
    const bool was_cancelled = goal_handle->is_canceling();
    if (was_cancelled) {
      RCLCPP_WARN(get_logger(), "Navigation canceled: %s", result->message.c_str());
      goal_handle->canceled(result);
    } else {
      RCLCPP_ERROR(get_logger(), "Navigation failed: %s", result->message.c_str());
      goal_handle->abort(result);
    }
  }
}

void VehicleControlNode::execute_follow_trajectory(
  const std::shared_ptr<FollowTrajectoryHandle> & goal_handle)
{
  std::shared_ptr<FollowTrajectory::Result> result =
    std::make_shared<FollowTrajectory::Result>();
  result->final_distance_m = std::numeric_limits<float>::quiet_NaN();
  result->final_yaw_error_rad = std::numeric_limits<float>::quiet_NaN();
  const std::shared_ptr<const FollowTrajectory::Goal> goal = goal_handle->get_goal();
  const double position_tolerance_m = goal->position_tolerance_m == 0.0F ?
    default_position_tolerance_m_ : static_cast<double>(goal->position_tolerance_m);
  const double yaw_tolerance_rad = goal->yaw_tolerance_rad == 0.0F ?
    default_yaw_tolerance_rad_ : static_cast<double>(goal->yaw_tolerance_rad);
  const double timeout_sec = goal->timeout_sec == 0.0F ?
    default_navigation_timeout_sec_ : static_cast<double>(goal->timeout_sec);
  const double trajectory_duration_sec =
    static_cast<double>(goal->points.back().time_from_start_sec);
  const std::chrono::steady_clock::time_point started_at = std::chrono::steady_clock::now();
  const std::chrono::steady_clock::time_point deadline = deadline_after(timeout_sec);
  const std::function<bool()> is_cancelled =
    [this, goal_handle]() {
      return goal_handle->is_canceling() || command_worker_stopping() || !rclcpp::ok();
    };
  const std::function<bool()> is_shutdown =
    [this]() {return command_worker_stopping() || !rclcpp::ok();};
  std::chrono::steady_clock::time_point last_feedback = started_at;
  TrajectoryProgress progress;
  bool request_recovery_hold = false;
  std::string failure_message;

  RCLCPP_INFO(
    get_logger(), "Starting FollowTrajectory (points=%zu, duration=%.1f s, "
    "position_tolerance=%.2f m, control_yaw=%s, yaw_tolerance=%.2f rad, timeout=%.1f s)",
    goal->points.size(), trajectory_duration_sec, position_tolerance_m,
    goal->control_yaw ? "true" : "false", yaw_tolerance_rad, timeout_sec);

  try {
    const VehicleTelemetry reference = px4_adapter_->telemetry();
    if (is_cancelled() || !start_local_control(deadline, is_cancelled, failure_message)) {
      throw std::runtime_error(is_cancelled() ? "goal canceled before trajectory" : failure_message);
    }
    if (!reference.offboard && !establish_offboard_hold(failure_message, is_cancelled)) {
      throw std::runtime_error(failure_message);
    }
    VehicleTelemetry telemetry = px4_adapter_->telemetry();
    if (!has_fresh_control_telemetry(telemetry, true) || !telemetry.armed ||
      !telemetry.offboard || telemetry.landed || telemetry.failsafe ||
      telemetry.connection_epoch != reference.connection_epoch ||
      telemetry.local_frame_revision != reference.local_frame_revision ||
      (goal->control_yaw && (!telemetry.yaw_valid ||
      telemetry.heading_revision != reference.heading_revision)))
    {
      throw std::runtime_error(
              "PX4 state changed before FollowTrajectory execution");
    }
    const Position first_position{
      goal->points.front().position.x,
      goal->points.front().position.y,
      goal->points.front().position.z};
    if (distance(telemetry.position_enu, first_position) > 1.0) {
      throw std::runtime_error(
              "vehicle moved more than 1 m from the first trajectory point before execution");
    }

    const auto schedule_started_at = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() < deadline) {
      if (is_cancelled()) {
        result->success = false;
        if (!establish_offboard_hold(
            failure_message, is_shutdown, false, navigation_cancel_hold_timeout_sec) ||
          !retain_local_hold())
        {
          release_local_control();
          result->message = "Trajectory cancellation hold unconfirmed: " + failure_message;
          goal_handle->abort(result);
          return;
        }
        result->message = "Trajectory canceled; position and velocity settled in Offboard hold";
        telemetry = px4_adapter_->telemetry();
        if (telemetry.position_valid && is_finite_position(telemetry.position_enu)) {
          const Position final_position{
            goal->points.back().position.x,
            goal->points.back().position.y,
            goal->points.back().position.z};
          result->final_distance_m = static_cast<float>(
            distance(telemetry.position_enu, final_position));
        }
        if (goal->control_yaw && telemetry.yaw_valid && std::isfinite(telemetry.yaw_enu_rad)) {
          const TrajectorySample last_target =
            interpolate_trajectory(goal->points, trajectory_duration_sec);
          result->final_yaw_error_rad = static_cast<float>(
            std::abs(angular_error(last_target.yaw_enu_rad, telemetry.yaw_enu_rad)));
        }
        goal_handle->canceled(result);
        return;
      }

      if (!read_local_control(telemetry)) {
        throw std::runtime_error("PX4 stopped authorizing local control during FollowTrajectory");
      }

      const std::chrono::steady_clock::time_point current_time =
        std::chrono::steady_clock::now();
      const double elapsed_sec =
        std::chrono::duration<double>(current_time - schedule_started_at).count();
      const TrajectorySample target = interpolate_trajectory(goal->points, elapsed_sec);
      {
        std::lock_guard<std::mutex> lock(control_mutex_);
        local_control_->target_position = target.position_enu;
        if (goal->control_yaw) {
          local_control_->target_yaw_rad = target.yaw_enu_rad;
        }
      }

      const double position_error_m = distance(telemetry.position_enu, target.position_enu);
      const double yaw_error_rad = goal->control_yaw ?
        std::abs(angular_error(target.yaw_enu_rad, telemetry.yaw_enu_rad)) :
        std::numeric_limits<double>::quiet_NaN();
      const double measured_elapsed_sec = std::max(
        0.0, std::chrono::duration<double>(
          telemetry.local_observation.received - schedule_started_at).count());
      const bool yaw_and_velocity_settled =
        (!goal->control_yaw || yaw_error_rad <= yaw_tolerance_rad) && telemetry.velocity_valid &&
        horizontal_speed(telemetry.velocity_enu) <= orbit_hold_velocity_tolerance_mps &&
        std::abs(telemetry.velocity_enu[2]) <= orbit_hold_velocity_tolerance_mps;
      progress = advance_trajectory(
        goal->points, position_tolerance_m,
        {telemetry.position_enu, measured_elapsed_sec,
          telemetry.local_observation.sample_timestamp_us.value_or(0U),
          yaw_and_velocity_settled}, progress);
      const bool at_final_point = elapsed_sec >= trajectory_duration_sec;
      if (progress.state == TrajectoryState::Complete) {
        if (!retain_local_hold()) {
          throw std::runtime_error("Trajectory lost local authority before hold handoff");
        }
        result->success = true;
        result->final_distance_m = static_cast<float>(position_error_m);
        if (goal->control_yaw) {
          result->final_yaw_error_rad = static_cast<float>(yaw_error_rad);
        }
        result->message = "Timed trajectory visited every checkpoint and settled in Offboard hold";
        RCLCPP_INFO(get_logger(), "%s", result->message.c_str());
        goal_handle->succeed(result);
        return;
      }
      if (progress.state == TrajectoryState::MissedCheckpoint) {
        request_recovery_hold = true;
        throw std::runtime_error(
                "Missed trajectory checkpoint " + std::to_string(progress.checkpoints_visited + 1U));
      }
      if (progress.state == TrajectoryState::ExcessiveError) {
        request_recovery_hold = true;
        throw std::runtime_error("Trajectory tracking error exceeded 2 m for 0.5 s");
      }
      if (progress.state == TrajectoryState::ObservationGap) {
        throw std::runtime_error("Trajectory estimator sample gap exceeded 250 ms");
      }

      if (current_time - last_feedback >= feedback_interval) {
        std::shared_ptr<FollowTrajectory::Feedback> feedback =
          std::make_shared<FollowTrajectory::Feedback>();
        feedback->elapsed_sec = static_cast<float>(elapsed_sec);
        feedback->distance_to_target_m = static_cast<float>(position_error_m);
        feedback->yaw_error_rad = static_cast<float>(yaw_error_rad);
        feedback->status = (at_final_point ? "settling" : "tracking") +
          std::string(" (measured checkpoints ") + std::to_string(progress.checkpoints_visited) +
          "/" + std::to_string(goal->points.size()) + ")";
        goal_handle->publish_feedback(feedback);
        last_feedback = current_time;
      }
      std::this_thread::sleep_for(worker_poll_interval);
    }
    failure_message = goal->control_yaw ?
      "trajectory timed out before final position and yaw settled" :
      "trajectory timed out before final position settled";
    throw std::runtime_error(failure_message);
  } catch (const std::exception & exception) {
    std::string recovery_detail;
    if (request_recovery_hold) {
      if (establish_offboard_hold(
          recovery_detail, is_shutdown, false, navigation_cancel_hold_timeout_sec) &&
        retain_local_hold())
      {
        recovery_detail = "Offboard recovery hold confirmed";
      } else {
        release_local_control();
        recovery_detail = "Offboard recovery hold unconfirmed: " + recovery_detail;
      }
    } else {
      release_local_control();
    }
    result->success = false;
    const VehicleTelemetry telemetry = px4_adapter_->telemetry();
    if (telemetry.position_valid && is_finite_position(telemetry.position_enu)) {
      const Position final_position{
        goal->points.back().position.x,
        goal->points.back().position.y,
        goal->points.back().position.z};
      result->final_distance_m = static_cast<float>(
        distance(telemetry.position_enu, final_position));
    }
    if (goal->control_yaw && telemetry.yaw_valid && std::isfinite(telemetry.yaw_enu_rad)) {
      const double final_yaw_rad = static_cast<double>(goal->points.back().yaw_rad);
      result->final_yaw_error_rad = static_cast<float>(
        std::abs(angular_error(final_yaw_rad, telemetry.yaw_enu_rad)));
    }
    std::ostringstream diagnostic;
    diagnostic << exception.what() << " (final_distance=" << result->final_distance_m
               << " m, position_tolerance=" << position_tolerance_m
               << " m, control_yaw=" << (goal->control_yaw ? "true" : "false");
    if (goal->control_yaw) {
      diagnostic << ", yaw_valid=" << (telemetry.yaw_valid ? "true" : "false")
                 << ", target_yaw=" << goal->points.back().yaw_rad
                 << " rad, measured_yaw=" << telemetry.yaw_enu_rad
                 << " rad, yaw_error=" << result->final_yaw_error_rad
                 << " rad, yaw_tolerance=" << yaw_tolerance_rad << " rad";
    }
    diagnostic << ')';
    if (!recovery_detail.empty()) {
      diagnostic << ". " << recovery_detail;
    }
    result->message = diagnostic.str();
    RCLCPP_ERROR(get_logger(), "FollowTrajectory failed: %s", result->message.c_str());
    goal_handle->abort(result);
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
    [this, goal_handle]() {
      return goal_handle->is_canceling() || command_worker_stopping() || !rclcpp::ok();
    };
  const std::function<bool()> is_shutdown =
    [this]() {return command_worker_stopping() || !rclcpp::ok();};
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
          {px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND},
          [](const VehicleTelemetry & current) {
            return current.navigation_state ==
                   px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LAND;
          }, is_cancelled, failure_message, std::nullopt, deadline).succeeded())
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
        {px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, disarm_command_value},
        [](const VehicleTelemetry & current) {return !current.armed;},
        is_shutdown, failure_message, std::nullopt, deadline).succeeded())
    {
      throw std::runtime_error(failure_message);
    }

    telemetry = px4_adapter_->telemetry();
    const bool already_in_auto_loiter = telemetry.navigation_state ==
      px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
    if (!already_in_auto_loiter && !request_transition(
        "Auto Loiter hold",
        {px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE,
          custom_mode_enabled, auto_custom_mode, auto_loiter_sub_mode},
        [](const VehicleTelemetry & current) {
          return current.navigation_state ==
                 px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
        }, is_shutdown, failure_message, std::nullopt, deadline).succeeded())
    {
      throw std::runtime_error(failure_message);
    }

    if (!wait_until(
        [](const VehicleTelemetry & current) {
          return current.landed && !current.armed && !current.offboard &&
                 current.navigation_state ==
                 px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
        }, std::min(deadline, deadline_after(transition_timeout_sec_)), is_shutdown, true,
        failure_message))
    {
      throw std::runtime_error("PX4 did not confirm landed, disarmed Auto Loiter: " +
        failure_message);
    }
    result->success = true;
    result->landed = true;
    result->message = "PX4 reported landed, disarmed, and in Auto Loiter";
    RCLCPP_INFO(get_logger(), "Landing succeeded: landed, disarmed, and in Auto Loiter");
    goal_handle->succeed(result);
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
    const bool was_cancelled = goal_handle->is_canceling();
    if (was_cancelled) {
      RCLCPP_WARN(get_logger(), "Landing canceled: %s", result->message.c_str());
      goal_handle->canceled(result);
    } else {
      RCLCPP_ERROR(get_logger(), "Landing failed: %s", result->message.c_str());
      goal_handle->abort(result);
    }
  }
}

bool VehicleControlNode::establish_offboard_hold(
  std::string & failure_message, const std::function<bool()> & is_interrupted,
  const bool allow_mode_transition, const double settle_timeout_sec)
{
  Position hold_position{};
  bool needs_mode_transition = false;
  {
    std::lock_guard<std::mutex> lock(control_mutex_);
    const VehicleTelemetry telemetry = px4_adapter_->telemetry();
    if (!validate_local_control(telemetry, std::chrono::steady_clock::now()) ||
      (local_control_->authority.phase != LocalPhase::Motion &&
      (!allow_mode_transition || local_control_->authority.phase != LocalPhase::Prestream)) ||
      !telemetry.armed || telemetry.landed || !telemetry.velocity_valid)
    {
      failure_message = "Current authority and telemetry do not support Offboard hold";
      return false;
    }
    LocalControl & control = *local_control_;
    hold_position = telemetry.position_enu;
    control.target_position = hold_position;
    control.target_yaw_rad.reset();
    control.look_at_position.reset();
    control.authority.requires_velocity = true;
    needs_mode_transition = control.authority.phase == LocalPhase::Prestream;
  }
  if (needs_mode_transition) {
    RCLCPP_INFO(get_logger(), "Establishing Offboard hold at current position");
    if (!wait_for_prestream(is_interrupted, failure_message) ||
      !request_transition(
        "Offboard hold", {px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE,
          custom_mode_enabled, offboard_custom_mode},
        [](const VehicleTelemetry & current) {return current.offboard;},
        is_interrupted, failure_message, LocalPhase::Entering,
        std::chrono::steady_clock::time_point::max(), LocalPhase::OffboardHandoff).succeeded())
    {
      return false;
    }
  }

  const std::chrono::steady_clock::time_point settle_deadline = deadline_after(settle_timeout_sec);
  std::uint64_t last_sample_us = 0U;
  std::optional<std::uint64_t> stable_since_us;
  constexpr std::uint64_t maximum_sample_gap_us = 250000U;
  constexpr auto settle_us =
    std::chrono::duration_cast<std::chrono::microseconds>(hold_settle_duration).count();
  while (std::chrono::steady_clock::now() < settle_deadline) {
    if (is_interrupted()) {
      failure_message = "Offboard hold confirmation interrupted";
      return false;
    }
    VehicleTelemetry telemetry;
    if (!read_local_control(telemetry) || !telemetry.offboard) {
      failure_message = "PX4 left Offboard or telemetry became invalid before hold was confirmed";
      return false;
    }
    const double position_error = distance(telemetry.position_enu, hold_position);
    const bool is_stable = position_error <= default_position_tolerance_m_ &&
      telemetry.velocity_valid && horizontal_speed(telemetry.velocity_enu) <=
      orbit_hold_velocity_tolerance_mps &&
      std::abs(telemetry.velocity_enu[2]) <= orbit_hold_velocity_tolerance_mps;
    const std::uint64_t sample_us = telemetry.local_observation.sample_timestamp_us.value_or(0U);
    if (sample_us > last_sample_us) {
      if (!is_stable || sample_us - last_sample_us > maximum_sample_gap_us) {
        stable_since_us.reset();
      }
      last_sample_us = sample_us;
      if (is_stable) {
        stable_since_us = stable_since_us.value_or(sample_us);
        if (sample_us - *stable_since_us >= static_cast<std::uint64_t>(settle_us)) {
          RCLCPP_INFO(
            get_logger(), "Offboard position hold confirmed (position_error=%.2f m)",
            position_error);
          return true;
        }
      }
    }
    std::this_thread::sleep_for(worker_poll_interval);
  }
  failure_message = "Offboard mode was entered but position and velocity did not settle at hold";
  return false;
}

void VehicleControlNode::execute_orbit(const std::shared_ptr<OrbitHandle> & goal_handle)
{
  std::shared_ptr<OrbitPoint::Result> result = std::make_shared<OrbitPoint::Result>();
  result->success = false;
  result->completed_revolutions = 0.0F;
  const std::shared_ptr<const OrbitPoint::Goal> goal = goal_handle->get_goal();
  const Position center_position{
    goal->center_position.x, goal->center_position.y, goal->center_position.z};
  const double radius_m = static_cast<double>(goal->radius_m);
  const double timeout_sec = static_cast<double>(goal->timeout_sec);
  const double yaw_tolerance_rad = goal->yaw_tolerance_rad == 0.0F ?
    default_orbit_yaw_tolerance_rad : static_cast<double>(goal->yaw_tolerance_rad);
  const double radial_tolerance_m = std::max(
    orbit_radial_tolerance_floor_m, radius_m * orbit_relative_radial_tolerance);
  OrbitProgress orbit_progress(
    center_position, radius_m, goal->clockwise, radial_tolerance_m,
    orbit_altitude_tolerance_m, max_orbit_speed_mps_);
  const std::chrono::steady_clock::time_point goal_deadline = deadline_after(timeout_sec);
  const std::function<bool()> is_cancelled =
    [this, goal_handle]() {
      return goal_handle->is_canceling() || command_worker_stopping() || !rclcpp::ok();
    };
  std::string failure_message;
  const std::function<bool()> is_shutdown =
    [this]() {return command_worker_stopping() || !rclcpp::ok();};
  bool recovery_attempted = false;
  bool recovery_confirmed = false;
  double completed_revolutions = 0.0;
  double radial_error_m = std::numeric_limits<double>::quiet_NaN();
  double yaw_error_rad = std::numeric_limits<double>::quiet_NaN();
  std::chrono::steady_clock::time_point yaw_outside_tolerance_since{};
  std::string feedback_status = "entering_orbit";

  RCLCPP_INFO(
    get_logger(), "Starting OrbitPoint (center_enu=[%.2f, %.2f, %.2f] m, radius=%.2f m, "
    "direction=%s, speed=%.2f m/s, revolutions=%.2f, timeout=%.1f s)",
    center_position[0], center_position[1], center_position[2], radius_m,
    goal->clockwise ? "clockwise" : "counterclockwise",
    static_cast<double>(goal->tangential_speed_mps), static_cast<double>(goal->revolutions),
    timeout_sec);
  std::shared_ptr<OrbitPoint::Feedback> initial_feedback =
    std::make_shared<OrbitPoint::Feedback>();
  initial_feedback->completed_revolutions = 0.0F;
  initial_feedback->radial_error_m = std::numeric_limits<float>::quiet_NaN();
  initial_feedback->yaw_error_rad = std::numeric_limits<float>::quiet_NaN();
  initial_feedback->status = feedback_status;
  goal_handle->publish_feedback(initial_feedback);

  try {
    if (is_cancelled() || !start_local_control(goal_deadline, is_cancelled, failure_message)) {
      throw std::runtime_error(is_cancelled() ? "goal canceled before OrbitPoint" : failure_message);
    }
    if (!px4_adapter_->telemetry().offboard &&
      !establish_offboard_hold(failure_message, is_cancelled))
    {
      throw std::runtime_error(failure_message);
    }
    VehicleTelemetry reference_telemetry = px4_adapter_->telemetry();
    if (!has_fresh_control_telemetry(reference_telemetry, true) ||
      !reference_telemetry.armed || !reference_telemetry.offboard ||
      reference_telemetry.landed || reference_telemetry.in_transition_mode ||
      (goal->face_center && (!reference_telemetry.yaw_valid ||
      !std::isfinite(reference_telemetry.yaw_enu_rad))) ||
      reference_telemetry.vehicle_type !=
      px4_msgs::msg::VehicleStatus::VEHICLE_TYPE_ROTARY_WING ||
      !reference_telemetry.velocity_valid || !reference_telemetry.xy_global ||
      !reference_telemetry.z_global)
    {
      throw std::runtime_error("PX4 state changed before OrbitPoint execution");
    }
    const std::optional<GlobalPosition> global_center = enu_to_global(
      center_position, reference_telemetry.reference_latitude_deg,
      reference_telemetry.reference_longitude_deg,
      reference_telemetry.reference_altitude_amsl_m);
    if (!global_center) {
      throw std::runtime_error("Orbit center cannot be represented as a PX4 global position");
    }

    const double signed_radius_m = goal->clockwise ? radius_m : -radius_m;
    const std::uint8_t yaw_behavior = goal->face_center ?
      orbit_yaw_face_center : orbit_yaw_uncontrolled;
    if (!request_transition(
        "Orbit handoff",
        orbit_command(signed_radius_m, goal->tangential_speed_mps, yaw_behavior, *global_center),
        [](const VehicleTelemetry & current) {
          return current.navigation_state ==
                 px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_ORBIT;
        }, is_cancelled, failure_message, LocalPhase::Motion, goal_deadline,
        LocalPhase::OrbitHandoff).succeeded())
    {
      throw std::runtime_error(failure_message);
    }

    const std::chrono::steady_clock::time_point confirmation_deadline =
      std::min(goal_deadline, deadline_after(
        std::chrono::duration<double>(orbit_mode_confirmation_duration).count()));
    while (std::chrono::steady_clock::now() < confirmation_deadline) {
      if (is_cancelled()) {
        throw std::runtime_error("goal canceled while confirming PX4 Orbit mode");
      }
      const VehicleTelemetry current = px4_adapter_->telemetry();
      if (!has_fresh_control_telemetry(current, false) || !current.armed ||
        current.navigation_state != px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_ORBIT ||
        !current.velocity_valid || !has_same_local_reference(current, reference_telemetry))
      {
        throw std::runtime_error(
                "PX4 Orbit mode was interrupted or local position reference changed");
      }
      std::this_thread::sleep_for(worker_poll_interval);
    }

    feedback_status = "approaching_circle";
    std::shared_ptr<OrbitPoint::Feedback> approach_feedback =
      std::make_shared<OrbitPoint::Feedback>();
    approach_feedback->completed_revolutions = 0.0F;
    approach_feedback->radial_error_m = std::numeric_limits<float>::quiet_NaN();
    approach_feedback->yaw_error_rad = std::numeric_limits<float>::quiet_NaN();
    approach_feedback->status = feedback_status;
    goal_handle->publish_feedback(approach_feedback);
    std::chrono::steady_clock::time_point last_feedback = std::chrono::steady_clock::now();
    RCLCPP_INFO(
      get_logger(), "Orbit mode stable; waiting for commanded radius %.2f m and altitude %.2f m",
      radius_m, center_position[2]);
    while (std::chrono::steady_clock::now() < goal_deadline) {
      if (is_cancelled()) {
        throw std::runtime_error("goal canceled during OrbitPoint");
      }
      const VehicleTelemetry current = px4_adapter_->telemetry();
      if (!has_fresh_control_telemetry(current, true) || !current.armed || current.landed ||
        current.navigation_state != px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_ORBIT ||
        current.in_transition_mode || !current.velocity_valid || current.failsafe ||
        (goal->face_center && (!current.yaw_valid ||
        current.heading_revision != reference_telemetry.heading_revision)))
      {
        throw std::runtime_error("PX4 Orbit mode was interrupted or telemetry became invalid");
      }
      if (!has_same_local_reference(current, reference_telemetry)) {
        throw std::runtime_error("PX4 local position reference or reset counter changed during Orbit");
      }
      const std::uint64_t sample_timestamp_us =
        current.local_observation.sample_timestamp_us.value_or(0U);
      const std::optional<OrbitProgressSample> progress_sample =
        orbit_progress.update(current.position_enu, sample_timestamp_us);
      bool can_confirm_completion = false;
      if (sample_timestamp_us == 0U) {
        radial_error_m = std::numeric_limits<double>::quiet_NaN();
        yaw_error_rad = std::numeric_limits<double>::quiet_NaN();
        yaw_outside_tolerance_since = {};
        feedback_status = "waiting_for_orbit_sample";
      } else if (progress_sample) {
        const OrbitProgressSample & sample = *progress_sample;
        radial_error_m = sample.radial_error_m;
        completed_revolutions = sample.completed_revolutions;
        if (sample.is_discontinuous) {
          // Revoke authority before concurrent cancellation can use the rejected position.
          release_local_control();
          std::ostringstream diagnostic;
          diagnostic << "PX4 position samples were discontinuous during Orbit (sample_timestamp="
                     << sample_timestamp_us << " us, interval=" << sample.elapsed_sec
                     << " s, displacement=" << sample.displacement_m << " m, allowed="
                     << sample.maximum_displacement_m << " m)";
          throw std::runtime_error(diagnostic.str());
        }
        feedback_status = sample.in_orbit_band ? "orbiting" : "approaching_circle";
        can_confirm_completion = sample.in_orbit_band;
        if (goal->face_center && sample.in_orbit_band) {
          const std::optional<double> expected_yaw_rad = yaw_toward_position(
            current.position_enu, center_position);
          if (!expected_yaw_rad.has_value()) {
            throw std::runtime_error("Orbit center has no horizontal yaw bearing");
          }
          yaw_error_rad = std::abs(angular_error(
            *expected_yaw_rad, current.yaw_enu_rad));
          if (yaw_error_rad > yaw_tolerance_rad) {
            if (yaw_outside_tolerance_since == std::chrono::steady_clock::time_point{}) {
              yaw_outside_tolerance_since = std::chrono::steady_clock::now();
            } else if (std::chrono::steady_clock::now() - yaw_outside_tolerance_since >=
              orbit_yaw_error_duration)
            {
              std::ostringstream diagnostic;
              diagnostic << "Orbit yaw remained outside tolerance (target_yaw="
                         << *expected_yaw_rad << " rad, measured_yaw="
                         << current.yaw_enu_rad << " rad, error=" << yaw_error_rad
                         << " rad, tolerance=" << yaw_tolerance_rad << " rad, duration="
                         << orbit_yaw_error_duration.count() << " s)";
              throw std::runtime_error(diagnostic.str());
            }
          } else {
            yaw_outside_tolerance_since = std::chrono::steady_clock::time_point{};
          }
        } else {
          yaw_error_rad = std::numeric_limits<double>::quiet_NaN();
          yaw_outside_tolerance_since = std::chrono::steady_clock::time_point{};
        }
      }
      if (std::chrono::steady_clock::now() - last_feedback >= feedback_interval) {
        std::shared_ptr<OrbitPoint::Feedback> feedback =
          std::make_shared<OrbitPoint::Feedback>();
        feedback->completed_revolutions = static_cast<float>(completed_revolutions);
        feedback->radial_error_m = std::isfinite(radial_error_m) ?
          static_cast<float>(radial_error_m) : std::numeric_limits<float>::quiet_NaN();
        feedback->yaw_error_rad = static_cast<float>(yaw_error_rad);
        feedback->status = feedback_status;
        goal_handle->publish_feedback(feedback);
        last_feedback = std::chrono::steady_clock::now();
      }
      if (can_confirm_completion && completed_revolutions >= static_cast<double>(goal->revolutions) &&
        yaw_outside_tolerance_since == std::chrono::steady_clock::time_point{})
      {
        recovery_attempted = true;
        feedback_status = "restoring_hold";
        RCLCPP_INFO(
          get_logger(), "Orbit target reached (completed_revolutions=%.2f); restoring Offboard",
          completed_revolutions);
        std::shared_ptr<OrbitPoint::Feedback> feedback =
          std::make_shared<OrbitPoint::Feedback>();
        feedback->completed_revolutions = static_cast<float>(completed_revolutions);
        feedback->radial_error_m = static_cast<float>(radial_error_m);
        feedback->yaw_error_rad = static_cast<float>(yaw_error_rad);
        feedback->status = feedback_status;
        goal_handle->publish_feedback(feedback);
        if (!start_local_control(goal_deadline, is_shutdown, failure_message) ||
          !establish_offboard_hold(failure_message, is_shutdown) || !retain_local_hold())
        {
          throw std::runtime_error(
                  "Orbit completed but Offboard hold was not confirmed: " + failure_message);
        }
        recovery_confirmed = true;
        if (is_cancelled()) {
          result->success = false;
          result->completed_revolutions = static_cast<float>(completed_revolutions);
          result->message = "Orbit canceled after Offboard position hold was confirmed";
          RCLCPP_WARN(
            get_logger(), "OrbitPoint canceled during hold recovery "
            "(completed_revolutions=%.2f)", completed_revolutions);
          goal_handle->canceled(result);
          return;
        }
        result->success = true;
        result->completed_revolutions = static_cast<float>(completed_revolutions);
        result->message = "Orbit completed and Offboard position hold confirmed";
        RCLCPP_INFO(
          get_logger(), "OrbitPoint succeeded (completed_revolutions=%.2f)",
          completed_revolutions);
        goal_handle->succeed(result);
        return;
      }
      std::this_thread::sleep_for(worker_poll_interval);
    }
    throw std::runtime_error("OrbitPoint timed out before completing the requested revolutions");
  } catch (const std::exception & exception) {
    failure_message = exception.what();
    bool cancellation_requested = is_cancelled();
    if (cancellation_requested && !recovery_attempted) {
      std::string recovery_failure;
      recovery_confirmed = start_local_control(goal_deadline, is_shutdown, recovery_failure) &&
        establish_offboard_hold(recovery_failure, is_shutdown) && retain_local_hold();
      if (!recovery_confirmed) {
        failure_message += "; " + recovery_failure;
      }
    }
    cancellation_requested = cancellation_requested || is_cancelled();
    if (!recovery_confirmed) {
      release_local_control();
    }
    result->success = false;
    result->completed_revolutions = static_cast<float>(completed_revolutions);
    const VehicleTelemetry telemetry = px4_adapter_->telemetry();
    std::ostringstream diagnostic;
    diagnostic << failure_message << " (completed_revolutions=" << completed_revolutions
               << ", radial_error=" << radial_error_m << " m, face_center="
               << (goal->face_center ? "true" : "false")
               << ", yaw_valid=" << (telemetry.yaw_valid ? "true" : "false")
               << ", measured_yaw=" << telemetry.yaw_enu_rad
               << " rad, nav_state=" << static_cast<unsigned int>(telemetry.navigation_state)
               << ')';
    result->message = diagnostic.str();
    if (cancellation_requested && recovery_confirmed) {
      RCLCPP_WARN(
        get_logger(), "OrbitPoint canceled after hold recovery (completed_revolutions=%.2f): %s",
        completed_revolutions, result->message.c_str());
      goal_handle->canceled(result);
    } else {
      RCLCPP_ERROR(
        get_logger(), "OrbitPoint failed (completed_revolutions=%.2f): %s",
        completed_revolutions, result->message.c_str());
      goal_handle->abort(result);
    }
  }
}

}  // namespace vehicle_control
