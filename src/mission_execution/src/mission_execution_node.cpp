// Copyright 2026 DroneSwarming maintainers.
#include "mission_execution/mission_execution_node.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <future>
#include <limits>
#include <optional>
#include <regex>
#include <stdexcept>
#include <type_traits>
#include <utility>

#include "mission_execution/child_lifecycle.hpp"
#include "mission_execution/geometry.hpp"
#include <swarm_geometry/geography.hpp>

namespace mission_execution
{
namespace
{

namespace supervision = swarm_interfaces::local_supervision;
constexpr std::chrono::milliseconds callback_poll_interval(100);
constexpr double minimum_child_result_timeout_sec = 60.0;
constexpr std::chrono::seconds cancellation_grace_period(15);
constexpr std::chrono::milliseconds shutdown_grace_period(750);
constexpr double result_timeout_margin_sec = 30.0;
constexpr double minimum_look_at_distance_m = 0.1;
constexpr std::size_t minimum_trajectory_points = 2;
constexpr std::size_t maximum_plan_json_bytes = 65536;
constexpr std::size_t maximum_planned_waypoints = 256;
constexpr float maximum_planned_position_tolerance_m = 10.0F;
constexpr float maximum_planned_orbit_timeout_sec = 600.0F;
constexpr double maximum_timeout_sec = 3600.0;
constexpr float maximum_waypoint_timeout_sec = 600.0F;

using Land = swarm_interfaces::action::Land;
using LandHandle = rclcpp_action::ServerGoalHandle<Land>;
constexpr char landing_queued[] = "LAND_QUEUED";
constexpr char landing_sent[] = "LAND_SENT";
constexpr char landing_descent_reported[] = "LAND_DESCENT_REPORTED";
constexpr char landing_confirmed[] = "LAND_LANDED_DISARMED";
constexpr char landing_unconfirmed[] = "LAND_UNCONFIRMED";
constexpr char landing_not_sent[] = "LAND_NOT_SENT";

enum class ChildDispatch {NotAttempted, Attempted, Sent};

/// Publishes public landing progress without interrupting the accepted command.
void publish_landing_status(const std::shared_ptr<LandHandle> & handle, const std::string & status)
{
  try {
    if (handle->is_active()) {
      std::shared_ptr<Land::Feedback> feedback = std::make_shared<Land::Feedback>();
      feedback->status = status;
      handle->publish_feedback(feedback);
    }
  } catch (const std::exception & exception) {
    RCLCPP_WARN(
      rclcpp::get_logger("mission_execution"), "Could not publish landing feedback: %s",
      exception.what());
  }
}

/// Stores synchronization state for one asynchronous child action.
template<typename ActionT>
struct ChildActionState
{
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;
  using WrappedResult = typename GoalHandle::WrappedResult;

  ChildLifecycle lifecycle;
  std::mutex mutex;
  std::condition_variable condition;
  std::optional<WrappedResult> result;
  typename GoalHandle::SharedPtr accepted_goal;

  /// Commits a correlated transition with the child mutex held.
  bool record(
    const ChildEvent event,
    const std::optional<rclcpp_action::GoalUUID> & child_id = std::nullopt)
  {
    const std::optional<ChildLifecycle> next = advance_child(lifecycle, event, child_id);
    if (!next) {
      return false;
    }
    lifecycle = *next;
    return true;
  }
};

/// Retains verified native feedback for one dispatched route until its action ends.
struct NativeMissionProgress
{
  std::mutex mutex;
  std::uint32_t completed_waypoints{0};
  std::string failure;
  bool is_closed{false};
};

/// Reports child success and whether parent cancellation can be confirmed safely.
struct ChildActionOutcome
{
  bool succeeded{false};
  std::string message;
  bool cancellation_completed{true};
  std::optional<rclcpp_action::ResultCode> terminal_code{};
};

/// Identifies action result codes that establish a transport terminal state.
bool is_terminal_child_code(const rclcpp_action::ResultCode code)
{
  return code == rclcpp_action::ResultCode::SUCCEEDED ||
         code == rclcpp_action::ResultCode::ABORTED ||
         code == rclcpp_action::ResultCode::CANCELED;
}

/// Sends one cancellation for the accepted goal while retaining its reservation until terminal.
template<typename ActionT>
void request_child_cancel(
  const typename rclcpp_action::Client<ActionT>::SharedPtr & client,
  const std::shared_ptr<ChildActionState<ActionT>> & child_state,
  const typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr & goal)
{
  {
    std::lock_guard<std::mutex> lock(child_state->mutex);
    if (!child_state->record(ChildEvent::SendCancel)) {
      return;
    }
  }
  try {
    if (rclcpp::ok()) {
      client->async_cancel_goal(goal);
      return;
    }
  } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
    // Terminal delivery can erase the goal before the cancellation call acquires it.
  } catch (const std::exception & exception) {
    RCLCPP_ERROR(
      rclcpp::get_logger("mission_execution"), "Child cancellation request failed: %s",
      exception.what());
  }
  std::lock_guard<std::mutex> lock(child_state->mutex);
  child_state->record(ChildEvent::LoseContact);
}

/// Runs a child action and forwards its feedback.
/// Propagates parent cancellation and waits for the child's terminal result.
template<typename ActionT, typename GoalT, typename FeedbackCallback>
ChildActionOutcome run_child_action(
  const typename rclcpp_action::Client<ActionT>::SharedPtr & client,
  const std::shared_ptr<std::atomic<bool>> & child_pending,
  const rclcpp_action::GoalUUID & parent_id,
  const GoalT & goal,
  const std::chrono::steady_clock::time_point & response_deadline,
  const std::chrono::steady_clock::time_point & result_deadline,
  const std::function<bool()> & parent_is_canceling,
  const std::function<bool()> & is_stopping,
  const std::function<std::string()> & validate_state,
  const std::function<std::string()> & execution_error,
  FeedbackCallback feedback_callback,
  const std::function<void(rclcpp_action::ResultCode, const typename ActionT::Result &)> &
  copy_result = [](rclcpp_action::ResultCode, const typename ActionT::Result &) {},
  const std::function<void(ChildDispatch)> & observe_dispatch = [](ChildDispatch) {},
  const std::function<std::string(const rclcpp_action::GoalUUID &)> & activate_child =
  [](const rclcpp_action::GoalUUID &) {return std::string{};})
{
  using Client = rclcpp_action::Client<ActionT>;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;
  using WrappedResult = typename GoalHandle::WrappedResult;
  using Feedback = typename ActionT::Feedback;

  while (std::chrono::steady_clock::now() < response_deadline && rclcpp::ok()) {
    if (parent_is_canceling()) {
      return {false, "Command interrupted before starting the child action"};
    }
    if (!child_pending->load() && client->wait_for_action_server(callback_poll_interval)) {
      break;
    }
    std::this_thread::sleep_for(callback_poll_interval);
  }
  if (parent_is_canceling()) {
    return {false, "Command interrupted before starting the child action"};
  }
  if (child_pending->load()) {
    return {false, "Previous vehicle operation has no confirmed terminal result", false};
  }
  if (!client->action_server_is_ready()) {
    return {false, "Vehicle-control action server is unavailable"};
  }

  const std::string state_failure = validate_state();
  if (!state_failure.empty()) {
    return {false, state_failure};
  }
  const std::string initial_execution_error = execution_error();
  if (!initial_execution_error.empty()) {
    return {false, initial_execution_error, false};
  }
  std::shared_ptr<ChildActionState<ActionT>> child_state =
    std::make_shared<ChildActionState<ActionT>>();
  child_state->lifecycle.parent_id = parent_id;
  const std::weak_ptr<Client> weak_client = client;
  typename Client::SendGoalOptions options;
  options.feedback_callback = [feedback_callback](
      typename GoalHandle::SharedPtr,
      const std::shared_ptr<const Feedback> feedback) {
        feedback_callback(*feedback);
      };
  options.goal_response_callback = [child_state, child_pending, weak_client](
      typename GoalHandle::SharedPtr accepted_goal) {
      bool should_cancel = false;
      {
        std::lock_guard<std::mutex> lock(child_state->mutex);
        if (!accepted_goal) {
          if (child_state->record(ChildEvent::Reject)) {
            child_pending->store(false);
          }
          return;
        }
        if (!child_state->record(ChildEvent::Accept, accepted_goal->get_goal_id())) {
          return;
        }
        child_state->accepted_goal = accepted_goal;
        should_cancel = child_state->lifecycle.phase == ChildPhase::CancelRequested;
      }
      if (should_cancel) {
        const std::shared_ptr<Client> active_client = weak_client.lock();
        if (active_client) {
          request_child_cancel<ActionT>(active_client, child_state, accepted_goal);
        }
      }
    };
  options.result_callback = [child_state, child_pending](const WrappedResult & result) {
      {
        std::lock_guard<std::mutex> lock(child_state->mutex);
        const ChildEvent event = is_terminal_child_code(result.code) ?
          ChildEvent::ReportTerminal : ChildEvent::ReportUnknown;
        if (!child_state->record(event, result.goal_id)) {
          return;
        }
        child_state->result = result;
        if (child_state->lifecycle.phase == ChildPhase::Terminal) {
          child_pending->store(false);
        }
      }
      child_state->condition.notify_all();
    };
  if (std::chrono::steady_clock::now() >= std::min(response_deadline, result_deadline)) {
    return {false, "Child action budget expired before dispatch"};
  }
  child_pending->store(true);
  observe_dispatch(ChildDispatch::Attempted);
  std::shared_future<typename GoalHandle::SharedPtr> goal_response =
    client->async_send_goal(goal, options);
  observe_dispatch(ChildDispatch::Sent);

  while (goal_response.wait_for(callback_poll_interval) != std::future_status::ready) {
    std::string response_error;
    if (parent_is_canceling()) {
      response_error = "Command interrupted while awaiting the child goal response";
    } else if (std::chrono::steady_clock::now() >= response_deadline || !rclcpp::ok()) {
      response_error = "Timed out waiting for the child goal response";
    } else {
      response_error = execution_error();
    }
    if (!response_error.empty()) {
      typename GoalHandle::SharedPtr late_goal;
      {
        std::lock_guard<std::mutex> lock(child_state->mutex);
        late_goal = child_state->accepted_goal;
        child_state->record(late_goal ? ChildEvent::RequestCancel : ChildEvent::LoseContact);
      }
      if (late_goal) {
        request_child_cancel<ActionT>(client, child_state, late_goal);
      }
      return {false, response_error + "; late acceptance will be canceled", false};
    }
  }
  typename GoalHandle::SharedPtr child_goal = goal_response.get();
  if (!child_goal) {
    return {false, "Vehicle-control rejected the child action goal"};
  }
  {
    std::lock_guard<std::mutex> lock(child_state->mutex);
    if (child_state->record(ChildEvent::Accept, child_goal->get_goal_id())) {
      child_state->accepted_goal = child_goal;
    }
  }

  bool cancellation_sent = false;
  bool child_timed_out = false;
  std::string execution_failure = parent_is_canceling() ?
    std::string{} : activate_child(child_goal->get_goal_id());
  std::chrono::steady_clock::time_point cancel_deadline = result_deadline;
  std::optional<std::chrono::steady_clock::time_point> shutdown_deadline;
  for (;;) {
    if (!rclcpp::ok()) {
      std::lock_guard<std::mutex> lock(child_state->mutex);
      child_state->record(ChildEvent::LoseContact);
      return {false, "ROS shutdown interrupted the command", false};
    }
    const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
    if (is_stopping() && !shutdown_deadline) {
      shutdown_deadline = now + shutdown_grace_period;
    }
    if (execution_failure.empty()) {
      execution_failure = execution_error();
    }
    std::optional<WrappedResult> terminal_result;
    {
      std::lock_guard<std::mutex> lock(child_state->mutex);
      terminal_result = child_state->result;
    }
    if (terminal_result) {
      if (!is_terminal_child_code(terminal_result->code)) {
        return {false, "Child terminal state is unknown; further dispatch is blocked", false};
      }
      if (terminal_result->result) {
        copy_result(terminal_result->code, *terminal_result->result);
      }
      if (!execution_failure.empty()) {
        return {false, execution_failure, false};
      }
      if (child_timed_out || now >= result_deadline) {
        return {false, "Child action exceeded its result deadline", false};
      }
      if (terminal_result->code == rclcpp_action::ResultCode::CANCELED) {
        return {false, terminal_result->result && !terminal_result->result->message.empty() ?
          terminal_result->result->message : "Active child action was canceled",
          true, terminal_result->code};
      }
      if (terminal_result->code == rclcpp_action::ResultCode::SUCCEEDED &&
        terminal_result->result && terminal_result->result->success)
      {
        if (parent_is_canceling()) {
          return {false, "Command interrupted; active child action finished",
            true, terminal_result->code};
        }
          return {true, terminal_result->result->message, true, terminal_result->code};
      }
      return {false, terminal_result->result ? terminal_result->result->message :
        "Child action returned no result", false};
    }
    if (!cancellation_sent &&
      (parent_is_canceling() || !execution_failure.empty() || now >= result_deadline))
    {
      {
        std::lock_guard<std::mutex> lock(child_state->mutex);
        child_state->record(ChildEvent::RequestCancel);
      }
      request_child_cancel<ActionT>(client, child_state, child_goal);
      cancellation_sent = true;
      child_timed_out = now >= result_deadline;
      // PX4 landing can reject cancellation after committing to descent.
      cancel_deadline = std::is_same_v<ActionT, swarm_interfaces::action::Land> ?
        std::max(result_deadline, now + cancellation_grace_period) :
        now + cancellation_grace_period;
    }
    if (shutdown_deadline && now >= *shutdown_deadline) {
      std::lock_guard<std::mutex> lock(child_state->mutex);
      child_state->record(ChildEvent::LoseContact);
      return {false, "Executor shutdown interrupted child drain; terminal state is unknown", false};
    }
    if (cancellation_sent && now >= cancel_deadline) {
      std::lock_guard<std::mutex> lock(child_state->mutex);
      child_state->record(ChildEvent::LoseContact);
      return {false, "Child cancellation has no confirmed terminal result; further dispatch is blocked", false};
    }
    std::unique_lock<std::mutex> lock(child_state->mutex);
    child_state->condition.wait_for(
      lock, callback_poll_interval, [&child_state]() {return child_state->result.has_value();});
  }
}

/// Ends unsuccessful requests with a cancellation status only when the caller canceled.
template<typename ActionT>
void finish_unsuccessful(
  const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & handle,
  const std::shared_ptr<typename ActionT::Result> & result, const bool cancellation_completed = true)
{
  result->success = false;
  if (handle->is_canceling() && cancellation_completed) {
    handle->canceled(result);
  } else {
    handle->abort(result);
  }
}

/// Rejects non-finite or negative durations before reserving command authority.
bool is_valid_timeout(const float timeout_sec)
{
  return std::isfinite(timeout_sec) && timeout_sec >= 0.0F &&
         static_cast<double>(timeout_sec) <= maximum_timeout_sec;
}

/// Checks application positions at the command boundary.
bool is_finite_point(const geometry_msgs::msg::Point & point)
{
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

/// Validates public operation fields; vehicle control applies its execution limits again.
bool is_valid_goal(const swarm_interfaces::action::Takeoff::Goal & goal, const MissionLimits &)
{
  return is_standalone_takeoff_climb_valid(goal.altitude_m);
}

/// Validates the absolute navigation contract and optional look-at position.
bool is_valid_goal(const swarm_interfaces::action::NavigateTo::Goal & goal, const MissionLimits &)
{
  const bool is_geographic = goal.frame_id == "wgs84";
  const bool is_frame_valid = is_geographic || goal.frame_id == "local_enu" ||
    goal.frame_id == "relative_enu" || goal.frame_id == "relative_body";
  const bool is_target_valid = is_geographic ?
    swarm_geometry::is_valid(swarm_geometry::from_message(goal.geographic_target)) :
    is_finite_point(goal.target_position);
  const bool is_look_at_valid = !goal.look_at_target || (is_geographic ?
    swarm_geometry::is_valid(swarm_geometry::from_message(goal.look_at_geographic_position)) :
    (is_finite_point(goal.look_at_position) &&
    std::hypot(goal.look_at_position.x - goal.target_position.x,
    goal.look_at_position.y - goal.target_position.y) > minimum_look_at_distance_m));
  return is_frame_valid && is_target_valid && is_look_at_valid &&
         goal.position_tolerance_m <= maximum_planned_position_tolerance_m &&
         is_valid_timeout(goal.position_tolerance_m) && is_valid_timeout(goal.timeout_sec);
}

/// Validates trajectory time order, positions, and requested heading fields.
bool is_valid_goal(
  const swarm_interfaces::action::FollowTrajectory::Goal & goal, const MissionLimits &)
{
  if (goal.points.size() < minimum_trajectory_points || goal.points.front().time_from_start_sec != 0.0F ||
    !is_valid_timeout(goal.timeout_sec) || !is_valid_timeout(goal.position_tolerance_m) ||
    !is_valid_timeout(goal.yaw_tolerance_rad) ||
    (!goal.control_yaw && goal.yaw_tolerance_rad != 0.0F))
  {
    return false;
  }
  float previous_time_sec = -1.0F;
  for (const swarm_interfaces::msg::TrajectoryPoint & point : goal.points) {
    if (!is_finite_point(point.position) || !std::isfinite(point.time_from_start_sec) ||
      point.time_from_start_sec <= previous_time_sec ||
      (goal.control_yaw && !std::isfinite(point.yaw_rad)))
    {
      return false;
    }
    previous_time_sec = point.time_from_start_sec;
  }
  return true;
}

/// Validates an orbit's application frame, geometry, and positive duration.
bool is_valid_goal(
  const swarm_interfaces::action::OrbitPoint::Goal & goal, const MissionLimits & limits)
{
  return goal.frame_id == "local_enu" && is_finite_point(goal.center_position) &&
         are_standalone_orbit_bounds_valid(goal, limits) &&
         std::isfinite(goal.revolutions) && goal.revolutions > 0.0F &&
         is_valid_timeout(goal.yaw_tolerance_rad) &&
         (goal.face_center || goal.yaw_tolerance_rad == 0.0F);
}

/// Rejects invalid landing requests before they can interrupt ordinary flight.
bool is_valid_goal(const swarm_interfaces::action::Land::Goal & goal, const MissionLimits &)
{
  return is_valid_timeout(goal.timeout_sec);
}

/// Builds a steady-clock deadline duration_sec into the future.
std::chrono::steady_clock::time_point deadline_after(const double duration_sec)
{
  const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
  const std::chrono::duration<double> remaining = std::chrono::steady_clock::time_point::max() - now;
  if (duration_sec >= remaining.count()) {
    return std::chrono::steady_clock::time_point::max();
  }
  return now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(duration_sec));
}

}  // namespace

MissionExecutionNode::MissionExecutionNode(const rclcpp::NodeOptions & options)
: Node("mission_execution", options)
{
  rcl_interfaces::msg::ParameterDescriptor startup_setting;
  startup_setting.read_only = true;
  startup_setting.description = "Absolute path to the authenticated local Offboard supervisor";
  const std::string supervisor_socket =
    declare_parameter<std::string>(supervision::socket_parameter, "", startup_setting);
  startup_setting.description = "Master switch for public flight commands";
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
  RCLCPP_INFO(
    get_logger(), "Flight commands %s with profile %s and configured native takeoff height %.2f m",
    flight_capabilities_.enabled ? "enabled" : "disabled", capability_profile.c_str(),
    native_takeoff_altitude_m);

  startup_setting.additional_constraints.clear();
  startup_setting.description = "Require a fixed WGS84 and AMSL recovery destination on stored routes";
  require_explicit_landing_ = declare_parameter<bool>("require_explicit_landing", false, startup_setting);
  startup_setting.description = "Require the local controller to verify its commissioned PX4 identity";
  require_verified_px4_identity_ = declare_parameter<bool>(
    "require_verified_px4_identity", false, startup_setting);
  telemetry_timeout_sec_ = declare_parameter<double>("telemetry_timeout_sec", 1.0);
  starting_position_timeout_sec_ = declare_parameter<double>("starting_position_timeout_sec", 10.0);
  action_server_timeout_sec_ = declare_parameter<double>("action_server_timeout_sec", 10.0);
  child_result_timeout_sec_ = declare_parameter<double>("child_result_timeout_sec", 90.0);
  default_waypoint_timeout_sec_ = declare_parameter<double>("default_waypoint_timeout_sec", 30.0);
  startup_setting.description = "Maximum normal mission duration in seconds, including preparation";
  maximum_mission_duration_sec_ = declare_parameter<double>(
    "maximum_mission_duration_sec", maximum_mission_duration_sec_, startup_setting);
  rcl_interfaces::msg::ParameterDescriptor limit_setting;
  limit_setting.read_only = true;
  mission_limits_.maximum_altitude_m = declare_parameter<double>(
    "maximum_plan_altitude_m", mission_limits_.maximum_altitude_m, limit_setting);
  mission_limits_.maximum_distance_m = declare_parameter<double>(
    "maximum_plan_distance_m", mission_limits_.maximum_distance_m, limit_setting);
  mission_limits_.maximum_orbit_radius_m = declare_parameter<double>(
    "max_orbit_radius_m", mission_limits_.maximum_orbit_radius_m, limit_setting);
  mission_limits_.maximum_orbit_speed_mps = declare_parameter<double>(
    "max_orbit_speed_mps", mission_limits_.maximum_orbit_speed_mps, limit_setting);
  mission_limits_.maximum_orbit_center_distance_m = declare_parameter<double>(
    "max_orbit_center_distance_m", mission_limits_.maximum_orbit_center_distance_m, limit_setting);
  validate_mission_limits(mission_limits_);
  if (native_takeoff_altitude_m > mission_limits_.maximum_altitude_m) {
    throw std::invalid_argument("native_takeoff_altitude_m exceeds maximum_plan_altitude_m");
  }
  const std::string vehicle_namespace(get_namespace());
  local_frame_id_ = vehicle_namespace == "/" ? "local_enu" :
    vehicle_namespace.substr(1) + "/local_enu";
  vehicle_id_ = declare_parameter<std::string>("vehicle_id", "");
  if (vehicle_id_.empty()) {
    vehicle_id_ = vehicle_namespace == "/" ? "uav_1" : vehicle_namespace.substr(1);
    std::replace(vehicle_id_.begin(), vehicle_id_.end(), '/', '_');
  }
  if (!std::regex_match(vehicle_id_, std::regex("[A-Za-z][A-Za-z0-9_-]{0,63}"))) {
    throw std::invalid_argument("vehicle_id must be an ASCII letter followed by up to 63 ID characters");
  }
  if (!std::isfinite(telemetry_timeout_sec_) || telemetry_timeout_sec_ <= 0.0 ||
    telemetry_timeout_sec_ > maximum_timeout_sec ||
    !std::isfinite(starting_position_timeout_sec_) || starting_position_timeout_sec_ <= 0.0 ||
    starting_position_timeout_sec_ > maximum_timeout_sec ||
    !std::isfinite(action_server_timeout_sec_) || action_server_timeout_sec_ <= 0.0 ||
    action_server_timeout_sec_ > maximum_timeout_sec ||
    !std::isfinite(child_result_timeout_sec_) ||
    child_result_timeout_sec_ < minimum_child_result_timeout_sec ||
    child_result_timeout_sec_ > maximum_timeout_sec ||
    !std::isfinite(maximum_mission_duration_sec_) || maximum_mission_duration_sec_ <= 0.0 ||
    maximum_mission_duration_sec_ > maximum_timeout_sec ||
    !std::isfinite(default_waypoint_timeout_sec_) || default_waypoint_timeout_sec_ <= 0.0 ||
    default_waypoint_timeout_sec_ > static_cast<double>(maximum_waypoint_timeout_sec))
  {
    throw std::invalid_argument("mission-execution timeouts must be finite and positive");
  }

  onboard_client_ = rclcpp_action::create_client<swarm_interfaces::action::FlyMission>(
    this, "vehicle_control/fly_mission");
  takeoff_client_ = rclcpp_action::create_client<swarm_interfaces::action::Takeoff>(
    this, "vehicle_control/takeoff");
  navigation_client_ = rclcpp_action::create_client<swarm_interfaces::action::NavigateTo>(
    this, "vehicle_control/navigate_to");
  orbit_client_ = rclcpp_action::create_client<swarm_interfaces::action::OrbitPoint>(
    this, "vehicle_control/orbit_point");
  land_client_ = rclcpp_action::create_client<swarm_interfaces::action::Land>(this, "vehicle_control/land");
  trajectory_client_ = rclcpp_action::create_client<swarm_interfaces::action::FollowTrajectory>(
    this, "vehicle_control/follow_trajectory");
  takeoff_server_ = create_operation_server<swarm_interfaces::action::Takeoff>(
    "mission_execution/takeoff", takeoff_client_);
  navigation_server_ = create_operation_server<swarm_interfaces::action::NavigateTo>(
    "mission_execution/navigate_to", navigation_client_);
  trajectory_server_ = create_operation_server<swarm_interfaces::action::FollowTrajectory>(
    "mission_execution/follow_trajectory", trajectory_client_);
  orbit_server_ = create_operation_server<swarm_interfaces::action::OrbitPoint>(
    "mission_execution/orbit_point", orbit_client_);
  land_server_ = create_operation_server<swarm_interfaces::action::Land>(
    "mission_execution/land", land_client_, true);
  state_subscription_ = create_subscription<swarm_interfaces::msg::VehicleState>(
    "vehicle_state", 10,
    [this](const swarm_interfaces::msg::VehicleState & message) {
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        latest_vehicle_state_ = message;
        has_vehicle_state_ = true;
        vehicle_state_received_ = std::chrono::steady_clock::now();
      }
      state_condition_.notify_all();
    });

  mission_server_ = rclcpp_action::create_server<Mission>(
    this, "execute_waypoint_mission",
    [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Mission::Goal> goal) {
      const bool is_geographic = goal->frame_id == "wgs84";
      bool is_valid = (is_geographic || goal->frame_id.empty() || goal->frame_id == "relative_enu" ||
        goal->frame_id == "relative_body") &&
        (is_geographic ? goal->waypoint_offsets.empty() : goal->waypoint_positions.empty()) &&
        goal->waypoint_positions.size() <= maximum_planned_waypoints &&
        goal->waypoint_offsets.size() <= maximum_planned_waypoints &&
        std::isfinite(goal->takeoff_altitude_m) && goal->takeoff_altitude_m > 0.0F &&
        std::isfinite(goal->position_tolerance_m) && goal->position_tolerance_m >= 0.0F &&
        std::isfinite(goal->waypoint_timeout_sec) && goal->waypoint_timeout_sec >= 0.0F &&
        goal->waypoint_timeout_sec <= maximum_waypoint_timeout_sec;
      const bool uses_native_landing = goal->land_after_waypoints && !goal->orbit_after_waypoints;
      is_valid = is_valid && (!require_explicit_landing_ || goal->has_explicit_landing_position) &&
        (!uses_native_landing || goal->has_explicit_landing_position ||
        !goal->waypoint_positions.empty() || !goal->waypoint_offsets.empty());
      if (goal->has_explicit_landing_position) {
        is_valid = is_valid && uses_native_landing && swarm_geometry::is_valid(
          swarm_geometry::from_message(goal->landing_position));
      }
      if (goal->look_at_point_of_interest) {
        is_valid = is_valid && (!goal->waypoint_offsets.empty() || !goal->waypoint_positions.empty()) &&
          std::isfinite(goal->look_at_offset.x) && std::isfinite(goal->look_at_offset.y) &&
          std::isfinite(goal->look_at_offset.z);
      }
      if (goal->orbit_after_waypoints) {
        is_valid = is_valid && std::isfinite(goal->orbit_center_offset.x) &&
          std::isfinite(goal->orbit_center_offset.y) &&
          std::isfinite(goal->orbit_center_offset.z) &&
          std::isfinite(goal->orbit_radius_m) && goal->orbit_radius_m >= 1.0F &&
          std::isfinite(goal->orbit_tangential_speed_mps) &&
          goal->orbit_tangential_speed_mps > 0.0F &&
          std::isfinite(goal->orbit_revolutions) && goal->orbit_revolutions > 0.0F &&
          std::isfinite(goal->orbit_timeout_sec) && goal->orbit_timeout_sec > 0.0F;
      }
      for (const geometry_msgs::msg::Point & waypoint : goal->waypoint_offsets) {
        is_valid = is_valid && std::isfinite(waypoint.x) && std::isfinite(waypoint.y) &&
          std::isfinite(waypoint.z);
      }
      for (const swarm_interfaces::msg::GeographicPosition & waypoint : goal->waypoint_positions) {
        is_valid = is_valid && swarm_geometry::is_valid(swarm_geometry::from_message(waypoint));
      }
      if (is_geographic && goal->look_at_point_of_interest) {
        is_valid = is_valid && swarm_geometry::is_valid(
          swarm_geometry::from_message(goal->look_at_geographic_position));
      }
      if (is_geographic && goal->orbit_after_waypoints) {
        is_valid = is_valid && swarm_geometry::is_valid(
          swarm_geometry::from_message(goal->orbit_center_geographic));
      }
      return reserve_command(is_valid, false, goal->orbit_after_waypoints) ?
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
    },
    [](const std::shared_ptr<MissionHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this](const std::shared_ptr<MissionHandle> handle) {
      enqueue_goal<Mission>(
        handle, [this, handle]() {execute_mission<Mission>(handle, handle->get_goal());});
    });

  planner_client_ = create_client<PlanFlight>("mission_planner/plan_flight");
  flight_plan_server_ = rclcpp_action::create_server<FlightPlan>(
    this, "mission_execution/execute_flight_plan",
    [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const FlightPlan::Goal> goal) {
      return reserve_command(!goal->plan_json.empty() && goal->plan_json.size() <=
        maximum_plan_json_bytes) ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
        rclcpp_action::GoalResponse::REJECT;
    },
    [](const std::shared_ptr<FlightPlanHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this](const std::shared_ptr<FlightPlanHandle> handle) {
      enqueue_goal<FlightPlan>(handle, [this, handle]() {execute_flight_plan(handle);});
    });
  if (flight_capabilities_.allows(true) && !supervisor_socket.empty()) {
    local_supervisor_ = std::make_unique<LocalSupervisorClient>(supervisor_socket);
    supervision_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    supervision_timer_ = create_wall_timer(
      supervision::renewal_period, [this]() {renew_supervision();}, supervision_group_);
  }
  worker_thread_ = std::thread(&MissionExecutionNode::worker_loop, this);
}

MissionExecutionNode::~MissionExecutionNode()
{
  stop();
}

void MissionExecutionNode::stop()
{
  stopping_.store(true);
  if (local_supervisor_) {
    local_supervisor_->close();
  }
  {
    std::lock_guard<std::mutex> lock(worker_mutex_);
    worker_stopping_ = true;
  }
  worker_condition_.notify_all();
  state_condition_.notify_all();
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
}

bool MissionExecutionNode::reserve_command(
  const bool is_goal_valid, const bool is_landing, const bool requires_simulation_profile)
{
  if (!flight_capabilities_.allows(requires_simulation_profile)) {
    RCLCPP_WARN(
      get_logger(), "Rejecting command: %s",
      flight_capabilities_.enabled ? "operation excluded by the flight capability profile" :
      "flight commands are disabled");
    return false;
  }
  if (requires_simulation_profile && !local_supervisor_) {
    RCLCPP_WARN(get_logger(), "Rejecting Offboard operation without a configured local supervisor");
    return false;
  }
  if (!is_goal_valid) {
    RCLCPP_WARN(get_logger(), "Rejecting command: goal fields are invalid");
    return false;
  }
  if (require_verified_px4_identity_) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!has_fresh_state()) {
      RCLCPP_WARN(get_logger(), "Rejecting command: commissioned PX4 identity unavailable");
      return false;
    }
  }
  std::lock_guard<std::mutex> lock(command_mutex_);
  if (stopping_.load() || landing_pending_ || (command_active_ && !is_landing)) {
    RCLCPP_WARN(get_logger(), "Rejecting command: another command or landing is active");
    return false;
  }
  command_active_ = true;
  landing_pending_ = is_landing;
  return true;
}

bool MissionExecutionNode::command_is_interrupted()
{
  std::lock_guard<std::mutex> lock(command_mutex_);
  return landing_pending_ || stopping_.load() || !rclcpp::ok();
}

bool MissionExecutionNode::has_fresh_state() const
{
  return has_vehicle_state_ && latest_vehicle_state_.connection_epoch != 0U &&
         latest_vehicle_state_.header.frame_id == local_frame_id_ &&
         (!require_verified_px4_identity_ || latest_vehicle_state_.px4_identity_verified) &&
         std::chrono::steady_clock::now() - vehicle_state_received_ <=
         std::chrono::duration<double>(telemetry_timeout_sec_);
}

std::string MissionExecutionNode::state_error(
  const bool is_takeoff, const bool is_landing, const bool requires_yaw)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!has_fresh_state() || !latest_vehicle_state_.position_valid ||
    !is_finite_point(latest_vehicle_state_.position))
  {
    return "No fresh, valid local_enu vehicle position was received";
  }
  if (!latest_vehicle_state_.status_valid || !latest_vehicle_state_.land_state_valid) {
    return "Vehicle arm, mode, or land state is unknown";
  }
  if (latest_vehicle_state_.failsafe && !is_landing) {
    return "Vehicle failsafe is active";
  }
  if (requires_yaw && (!latest_vehicle_state_.yaw_valid ||
    !std::isfinite(latest_vehicle_state_.yaw_rad)))
  {
    return "Requested heading control requires valid vehicle yaw";
  }
  if ((is_takeoff && (latest_vehicle_state_.armed || !latest_vehicle_state_.landed)) ||
    (!is_takeoff && !is_landing && (!latest_vehicle_state_.armed ||
    latest_vehicle_state_.landed ||
    (!latest_vehicle_state_.offboard && !latest_vehicle_state_.holding))))
  {
    return "Vehicle state is incompatible with the requested operation";
  }
  return {};
}

std::string MissionExecutionNode::active_state_error(
  const ChildOperation operation, const std::uint64_t connection_epoch, const bool requires_yaw)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!has_fresh_state()) {
    return "Vehicle telemetry became stale or invalid during the child action";
  }
  if (latest_vehicle_state_.connection_epoch != connection_epoch) {
    return "Vehicle connection epoch changed during the child action";
  }
  if (!latest_vehicle_state_.status_valid || !latest_vehicle_state_.land_state_valid) {
    return "Vehicle arm, mode, or land state became unknown during the child action";
  }
  if (latest_vehicle_state_.failsafe && operation != ChildOperation::Landing) {
    return "Vehicle failsafe became active during the child action";
  }
  if (operation == ChildOperation::NativeMission) {
    if (!latest_vehicle_state_.global_position_valid ||
      !swarm_geometry::is_valid(
        swarm_geometry::from_message(latest_vehicle_state_.geographic_position)))
    {
      return "Vehicle geographic position became invalid during the native mission";
    }
    return {};
  }
  if (!latest_vehicle_state_.position_valid || !is_finite_point(latest_vehicle_state_.position)) {
    return "Vehicle local position became invalid during the child action";
  }
  if (requires_yaw && (!latest_vehicle_state_.yaw_valid ||
    !std::isfinite(latest_vehicle_state_.yaw_rad)))
  {
    return "Vehicle yaw became invalid during the child action";
  }
  if ((operation == ChildOperation::LocalFlight || operation == ChildOperation::Orbit) &&
    (!latest_vehicle_state_.armed || latest_vehicle_state_.landed))
  {
    return "Vehicle is no longer armed and airborne during the child action";
  }
  if (operation == ChildOperation::LocalFlight &&
    !latest_vehicle_state_.offboard && !latest_vehicle_state_.holding)
  {
    return "Vehicle left Offboard or native Hold during the child action";
  }
  return {};
}

std::optional<swarm_interfaces::msg::VehicleState> MissionExecutionNode::mission_handoff_state(
  const MissionHandoff phase, const std::uint64_t connection_epoch,
  const bool requires_local_position)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  const swarm_interfaces::msg::VehicleState & state = latest_vehicle_state_;
  if (!has_fresh_state() || state.connection_epoch != connection_epoch ||
    !state.status_valid || !state.land_state_valid || state.failsafe ||
    (requires_local_position && (!state.position_valid || !is_finite_point(state.position))))
  {
    return std::nullopt;
  }
  const bool landed_disarmed = state.landed && !state.armed && !state.offboard;
  if (phase == MissionHandoff::Landed || phase == MissionHandoff::NativeStop ||
    phase == MissionHandoff::LocalStop)
  {
    if (landed_disarmed) {
      return state;
    }
    if (phase == MissionHandoff::Landed) {
      return std::nullopt;
    }
  }
  const bool expects_native_hold =
    phase == MissionHandoff::NativeHold || phase == MissionHandoff::NativeStop;
  const bool is_expected_mode = expects_native_hold ?
    state.holding && !state.offboard : state.offboard && !state.holding;
  return state.armed && !state.landed && !state.mission && is_expected_mode ?
    std::optional{state} : std::nullopt;
}

std::optional<swarm_interfaces::msg::VehicleState> MissionExecutionNode::wait_for_handoff(
  const MissionHandoff phase, const std::uint64_t connection_epoch,
  const bool requires_local_position, const std::function<bool()> & is_interrupted,
  const std::chrono::steady_clock::time_point operation_deadline)
{
  const auto deadline = std::min(deadline_after(action_server_timeout_sec_), operation_deadline);
  while (std::chrono::steady_clock::now() < deadline) {
    if (is_interrupted()) {
      return std::nullopt;
    }
    const std::optional<swarm_interfaces::msg::VehicleState> state =
      mission_handoff_state(phase, connection_epoch, requires_local_position);
    if (state) {
      return state;
    }
    std::this_thread::sleep_for(callback_poll_interval);
  }
  return std::nullopt;
}

template<typename ActionT>
typename rclcpp_action::Server<ActionT>::SharedPtr MissionExecutionNode::create_operation_server(
  const std::string & name,
  const typename rclcpp_action::Client<ActionT>::SharedPtr & client,
  const bool is_landing)
{
  using Handle = rclcpp_action::ServerGoalHandle<ActionT>;
  return rclcpp_action::create_server<ActionT>(
    this, name,
    [this, is_landing](const rclcpp_action::GoalUUID &,
    std::shared_ptr<const typename ActionT::Goal> goal) {
      bool requires_simulation_profile = !is_landing;
      bool is_goal_valid = is_valid_goal(*goal, mission_limits_);
      if constexpr (std::is_same_v<ActionT, swarm_interfaces::action::Takeoff>) {
        requires_simulation_profile = !flight_capabilities_.uses_native_takeoff();
        is_goal_valid = is_goal_valid &&
          flight_capabilities_.allows_takeoff(static_cast<double>(goal->altitude_m));
      }
      return reserve_command(is_goal_valid, is_landing, requires_simulation_profile) ?
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
    },
    [is_landing](const std::shared_ptr<Handle>) {
      // An accepted public landing remains committed through PX4 touchdown.
      return is_landing ? rclcpp_action::CancelResponse::REJECT :
             rclcpp_action::CancelResponse::ACCEPT;
    },
    [this, client, is_landing](const std::shared_ptr<Handle> handle) {
      if constexpr (std::is_same_v<ActionT, Land>) {
        publish_landing_status(handle, landing_queued);
      }
      enqueue_goal<ActionT>(handle, [this, handle, client, is_landing]() {
        execute_operation<ActionT>(handle, client, is_landing);
      }, is_landing);
    });
}

template<typename ActionT>
void MissionExecutionNode::execute_operation(
  const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & goal_handle,
  const typename rclcpp_action::Client<ActionT>::SharedPtr & client, const bool is_landing)
{
  std::shared_ptr<typename ActionT::Result> result = std::make_shared<typename ActionT::Result>();
  if constexpr (std::is_same_v<ActionT, swarm_interfaces::action::NavigateTo> ||
    std::is_same_v<ActionT, swarm_interfaces::action::FollowTrajectory>)
  {
    result->final_distance_m = std::numeric_limits<float>::quiet_NaN();
    result->final_yaw_error_rad = std::numeric_limits<float>::quiet_NaN();
  }
  const std::shared_ptr<const typename ActionT::Goal> goal = goal_handle->get_goal();
  ChildDispatch dispatch = ChildDispatch::NotAttempted;
  std::optional<rclcpp_action::GoalUUID> supervised_goal;
  const bool needs_supervision = !is_landing &&
    !(std::is_same_v<ActionT, swarm_interfaces::action::Takeoff> &&
    flight_capabilities_.uses_native_takeoff());
  try {
    const std::function<bool()> is_interrupted = [this, goal_handle, is_landing]() {
        return goal_handle->is_canceling() || stopping_.load() || !rclcpp::ok() ||
               (!is_landing && command_is_interrupted());
      };
    bool requires_yaw = false;
    if constexpr (std::is_same_v<ActionT, swarm_interfaces::action::NavigateTo>) {
      requires_yaw = goal->look_at_target || goal->frame_id == "relative_body";
    } else if constexpr (std::is_same_v<ActionT, swarm_interfaces::action::FollowTrajectory>) {
      requires_yaw = goal->control_yaw;
    } else if constexpr (std::is_same_v<ActionT, swarm_interfaces::action::OrbitPoint>) {
      requires_yaw = goal->face_center;
    }
    const std::string state_failure = state_error(
      std::is_same_v<ActionT, swarm_interfaces::action::Takeoff>, is_landing, requires_yaw);
    if (!state_failure.empty()) {
      throw std::runtime_error(state_failure);
    }
    double result_timeout_sec = child_result_timeout_sec_;
    if constexpr (!std::is_same_v<ActionT, swarm_interfaces::action::Takeoff>) {
      result_timeout_sec = std::max(
        result_timeout_sec, static_cast<double>(goal->timeout_sec) + result_timeout_margin_sec);
    }
    typename ActionT::Goal child_goal = *goal;
    swarm_interfaces::msg::VehicleState snapshot;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      snapshot = latest_vehicle_state_;
    }
    bool requires_active_yaw = requires_yaw;
    ChildOperation operation = ChildOperation::LocalFlight;
    if constexpr (std::is_same_v<ActionT, swarm_interfaces::action::NavigateTo>) {
      child_goal = resolve_navigation(*goal, snapshot);
      requires_active_yaw = goal->look_at_target;
    } else if constexpr (std::is_same_v<ActionT, swarm_interfaces::action::Takeoff>) {
      operation = ChildOperation::Takeoff;
    } else if constexpr (std::is_same_v<ActionT, swarm_interfaces::action::OrbitPoint>) {
      operation = ChildOperation::Orbit;
    } else if constexpr (std::is_same_v<ActionT, swarm_interfaces::action::Land>) {
      operation = ChildOperation::Landing;
    }
    const ChildActionOutcome outcome = run_child_action<ActionT>(
      client, child_pending_, goal_handle->get_goal_id(), child_goal,
      deadline_after(action_server_timeout_sec_), deadline_after(result_timeout_sec),
      is_interrupted,
      [this]() {return stopping_.load();},
      [this, is_landing, requires_yaw, needs_supervision]() {
        const std::string failure = state_error(
          std::is_same_v<ActionT, swarm_interfaces::action::Takeoff>, is_landing, requires_yaw);
        if (!failure.empty()) {
          return failure;
        }
        return !needs_supervision || local_supervisor_->prepare() ?
          std::string{} : "Local supervisor is unavailable before Offboard dispatch";
      },
      [this, operation, connection_epoch = snapshot.connection_epoch, requires_active_yaw,
      &supervised_goal]() {
        const std::string failure = active_state_error(operation, connection_epoch, requires_active_yaw);
        if (!failure.empty()) {
          return failure;
        }
        return !supervised_goal || local_supervisor_->owns(*supervised_goal, connection_epoch) ?
          std::string{} : "Local supervisor no longer owns the accepted child";
      },
      [goal_handle](const typename ActionT::Feedback & feedback) {
        if constexpr (std::is_same_v<ActionT, Land>) {
          publish_landing_status(
            goal_handle, feedback.status == "PX4 landing in progress" ?
            landing_descent_reported : feedback.status);
        } else if (goal_handle->is_active()) {
          goal_handle->publish_feedback(std::make_shared<typename ActionT::Feedback>(feedback));
        }
      },
      [result](rclcpp_action::ResultCode, const typename ActionT::Result & child_result) {
        *result = child_result;
      },
      [this, &dispatch, goal_handle](const ChildDispatch phase) {
        dispatch = phase;
        if constexpr (std::is_same_v<ActionT, Land>) {
          if (phase == ChildDispatch::Attempted && local_supervisor_) {
            local_supervisor_->release();
          } else if (phase == ChildDispatch::Sent) {
            publish_landing_status(goal_handle, landing_sent);
          }
        }
      },
      [this, needs_supervision, &supervised_goal, &is_interrupted,
      epoch = snapshot.connection_epoch](const rclcpp_action::GoalUUID & child_id) {
        if (!needs_supervision) {
          return std::string{};
        }
        const std::string failure = claim_supervision(child_id, epoch, is_interrupted);
        if (failure.empty()) {
          supervised_goal = child_id;
        }
        return failure;
      });
    if (supervised_goal && !outcome.succeeded && !outcome.cancellation_completed) {
      local_supervisor_->close();
    }
    bool cancellation_completed = outcome.cancellation_completed;
    result->success = outcome.succeeded && !is_interrupted();
    result->message = outcome.message;
    if constexpr (std::is_same_v<ActionT, swarm_interfaces::action::OrbitPoint>) {
      if (result->success && (!std::isfinite(result->completed_revolutions) ||
        result->completed_revolutions < goal->revolutions))
      {
        local_supervisor_->close();
        result->success = false;
        cancellation_completed = false;
        result->message = "Orbit result did not confirm the requested revolutions";
      }
    }
    if constexpr (std::is_same_v<ActionT, Land>) {
      if (result->success && result->landed) {
        result->success = wait_for_handoff(
          MissionHandoff::Landed, snapshot.connection_epoch, false, is_interrupted).has_value();
        if (!result->success) {
          result->message = "Fresh telemetry did not confirm touchdown and disarm";
        }
      } else if (result->success) {
        result->success = false;
        result->message = "Child result did not confirm touchdown";
      }
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        result->landed = has_fresh_state() &&
          latest_vehicle_state_.connection_epoch == snapshot.connection_epoch &&
          latest_vehicle_state_.land_state_valid && latest_vehicle_state_.landed;
      }
      const char * const status = result->success && result->landed ? landing_confirmed :
        (dispatch == ChildDispatch::NotAttempted ? landing_not_sent : landing_unconfirmed);
      result->success = result->success && result->landed;
      result->message = std::string(status) + ": " + result->message;
      publish_landing_status(goal_handle, status);
    } else if (result->success) {
      const std::function<bool()> handoff_is_interrupted =
        [this, &is_interrupted, &supervised_goal, needs_supervision,
        epoch = snapshot.connection_epoch]() {
          return is_interrupted() || (needs_supervision &&
                 (!supervised_goal || !local_supervisor_->owns(*supervised_goal, epoch)));
        };
      const MissionHandoff expected_hold = needs_supervision ?
        MissionHandoff::OffboardHold : MissionHandoff::NativeHold;
      if (!wait_for_handoff(expected_hold, snapshot.connection_epoch, true, handoff_is_interrupted)) {
        if (supervised_goal) {
          local_supervisor_->close();
        }
        result->success = false;
        cancellation_completed = false;
        result->message = needs_supervision ?
          "Fresh vehicle state did not confirm a supervised Offboard handoff" :
          "Fresh vehicle state did not confirm a native Hold handoff";
      }
    } else if (cancellation_completed && outcome.terminal_code && goal_handle->is_canceling()) {
      const MissionHandoff expected_stop = needs_supervision ?
        MissionHandoff::LocalStop : MissionHandoff::NativeStop;
      const std::optional<swarm_interfaces::msg::VehicleState> stopped = wait_for_handoff(
        expected_stop, snapshot.connection_epoch, false,
        [this]() {return stopping_.load() || !rclcpp::ok();});
      cancellation_completed = stopped && (stopped->landed ||
        (stopped->position_valid && is_finite_point(stopped->position) &&
        (!needs_supervision ||
        (supervised_goal && local_supervisor_->owns(*supervised_goal, snapshot.connection_epoch)))));
      if (!cancellation_completed) {
        if (supervised_goal) {
          local_supervisor_->close();
        }
        result->message = "Fresh vehicle state did not confirm the takeoff or local flight cancellation handoff";
      }
    }
    if (!is_landing) {
      std::lock_guard<std::mutex> lock(command_mutex_);
      if (landing_pending_) {
        result->message = "Command superseded by explicit landing: " + result->message;
      }
    }
    if (result->success) {
      goal_handle->succeed(result);
    } else {
      finish_unsuccessful<ActionT>(goal_handle, result, cancellation_completed);
    }
  } catch (const std::exception & exception) {
    if (supervised_goal) {
      local_supervisor_->close();
    }
    result->message = exception.what();
    if constexpr (std::is_same_v<ActionT, Land>) {
      const char * const status = dispatch == ChildDispatch::NotAttempted ?
        landing_not_sent : landing_unconfirmed;
      result->message = std::string(status) + ": " + result->message;
      publish_landing_status(goal_handle, status);
    }
    finish_unsuccessful<ActionT>(goal_handle, result, !child_pending_->load());
  }
}

template<typename ActionT>
void MissionExecutionNode::enqueue_goal(
  const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & handle,
  std::function<void()> job, const bool is_landing)
{
  std::function<void()> accepted_work = [this, handle, job = std::move(job), is_landing]() {
      std::string failure;
      try {
        if (stopping_.load()) {
          throw std::runtime_error("Executor shutdown interrupted the accepted command");
        }
        job();
      } catch (const std::exception & exception) {
        failure = exception.what();
      } catch (...) {
        failure = "Command worker threw a nonstandard exception";
      }
      try {
        if (rclcpp::ok() && handle->is_active()) {
          std::shared_ptr<typename ActionT::Result> result =
            std::make_shared<typename ActionT::Result>();
          result->message = failure.empty() ?
            "Command worker returned without completing the accepted goal" : std::move(failure);
          finish_unsuccessful<ActionT>(handle, result, false);
        }
      } catch (const std::exception & exception) {
        RCLCPP_ERROR(get_logger(), "Could not complete accepted command: %s", exception.what());
      } catch (...) {
        RCLCPP_ERROR(get_logger(), "Could not complete accepted command due to an unknown error");
      }
      release_command(is_landing);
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

void MissionExecutionNode::release_command(const bool is_landing)
{
  std::lock_guard<std::mutex> lock(command_mutex_);
  if (is_landing) {
    landing_pending_ = false;
  }
  command_active_ = landing_pending_;
}

void MissionExecutionNode::worker_loop()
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

swarm_interfaces::msg::VehicleState MissionExecutionNode::starting_state(
  const std::function<bool()> & is_interrupted,
  const std::chrono::steady_clock::time_point operation_deadline)
{
  const auto deadline = std::min(deadline_after(starting_position_timeout_sec_), operation_deadline);
  std::unique_lock<std::mutex> lock(state_mutex_);
  while (std::chrono::steady_clock::now() < deadline && rclcpp::ok()) {
    if (is_interrupted()) {
      throw std::runtime_error("Command interrupted before a starting position was available");
    }
    if (has_fresh_state() && latest_vehicle_state_.position_valid &&
      latest_vehicle_state_.global_position_valid && is_finite_point(latest_vehicle_state_.position) &&
      swarm_geometry::is_valid(swarm_geometry::from_message(latest_vehicle_state_.geographic_position)))
    {
      return latest_vehicle_state_;
    }
    state_condition_.wait_for(lock, callback_poll_interval);
  }
  throw std::runtime_error("No fresh, valid local and geographic start position was received");
}

std::string MissionExecutionNode::frame_error(
  const swarm_interfaces::msg::VehicleState & captured_state)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!has_fresh_state() || !latest_vehicle_state_.position_valid ||
    !is_finite_point(latest_vehicle_state_.position))
  {
    return "Vehicle position became stale or invalid during the translated mission";
  }
  if (latest_vehicle_state_.connection_epoch != captured_state.connection_epoch ||
    latest_vehicle_state_.local_frame_revision != captured_state.local_frame_revision ||
    (captured_state.global_reference_valid && !latest_vehicle_state_.global_reference_valid))
  {
    return "Local coordinate frame changed; translated mission targets are no longer valid";
  }
  return {};
}

std::string MissionExecutionNode::global_state_error(const std::uint64_t connection_epoch)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!has_fresh_state() || !latest_vehicle_state_.global_position_valid ||
    !swarm_geometry::is_valid(swarm_geometry::from_message(latest_vehicle_state_.geographic_position)))
  {
    return "No fresh, valid geographic vehicle position was received";
  }
  if (latest_vehicle_state_.connection_epoch != connection_epoch) {
    return "Vehicle connection epoch changed after the starting position was captured";
  }
  return {};
}

std::string MissionExecutionNode::claim_supervision(
  const rclcpp_action::GoalUUID & child_id, const std::uint64_t epoch,
  const std::function<bool()> & is_interrupted)
{
  const supervision::Clock::time_point deadline = supervision::Clock::now() + supervision::lease_duration;
  while (!is_interrupted() && supervision::Clock::now() < deadline) {
    const SupervisorClaim decision = local_supervisor_->claim(child_id, epoch);
    if (decision == SupervisorClaim::Owned) {
      return {};
    }
    if (decision == SupervisorClaim::Failed) {
      return "Local supervisor denied or could not confirm the accepted child";
    }
    std::this_thread::sleep_for(supervision::renewal_period);
  }
  local_supervisor_->close();
  return "Local supervisor claim was interrupted or expired";
}

void MissionExecutionNode::renew_supervision()
{
  std::uint64_t observed_epoch = 0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const swarm_interfaces::msg::VehicleState & state = latest_vehicle_state_;
    if (!stopping_.load() && has_fresh_state() && state.status_valid &&
      state.land_state_valid && state.position_valid && is_finite_point(state.position) &&
      !state.failsafe)
    {
      observed_epoch = state.connection_epoch;
    }
  }
  if (observed_epoch == 0U) {
    local_supervisor_->close();
  } else if (!local_supervisor_->renew(observed_epoch)) {
    RCLCPP_WARN(get_logger(), "Local supervisor renewal failed; the session was closed");
  }
}

void MissionExecutionNode::execute_flight_plan(
  const std::shared_ptr<FlightPlanHandle> & goal_handle)
{
  const std::function<bool()> is_interrupted = [this, goal_handle]() {
      return goal_handle->is_canceling() || command_is_interrupted();
    };
  const auto started_at = std::chrono::steady_clock::now();
  try {
    const auto operation_deadline = checked_deadline(
      started_at, maximum_mission_duration_sec_, maximum_timeout_sec);
    const swarm_interfaces::msg::VehicleState initial_state =
      starting_state(is_interrupted, operation_deadline);
    const std::string state_failure = state_error(true, false, false);
    if (!state_failure.empty()) {
      throw std::runtime_error(state_failure);
    }
    std::shared_ptr<FlightPlan::Feedback> feedback = std::make_shared<FlightPlan::Feedback>();
    feedback->status = "Compiling JSON flight intent for " + vehicle_id_;
    goal_handle->publish_feedback(feedback);
    const auto deadline = std::min(deadline_after(action_server_timeout_sec_), operation_deadline);
    while (!planner_client_->wait_for_service(callback_poll_interval)) {
      if (is_interrupted()) {
        throw std::runtime_error("JSON mission interrupted before planning");
      }
      if (std::chrono::steady_clock::now() >= deadline) {
        throw std::runtime_error("Mission planner service is unavailable");
      }
    }
    if (is_interrupted()) {
      throw std::runtime_error("JSON mission interrupted before planning");
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      throw std::runtime_error("JSON mission planning budget expired before service dispatch");
    }
    std::shared_ptr<PlanFlight::Request> request = std::make_shared<PlanFlight::Request>();
    request->plan_json = goal_handle->get_goal()->plan_json;
    request->vehicle_id = vehicle_id_;
    request->starting_state = initial_state;
    rclcpp::Client<PlanFlight>::FutureAndRequestId pending = planner_client_->async_send_request(request);
    while (pending.wait_for(callback_poll_interval) != std::future_status::ready) {
      if (is_interrupted() || std::chrono::steady_clock::now() >= deadline) {
        planner_client_->remove_pending_request(pending);
        throw std::runtime_error(is_interrupted() ? "JSON mission interrupted during planning" :
                "Mission planner response timed out");
      }
    }
    const PlanFlight::Response::SharedPtr planned = pending.get();
    if (!planned->success) {
      throw std::runtime_error("Flight plan rejected: " + planned->message);
    }
    if (is_interrupted()) {
      throw std::runtime_error("JSON mission interrupted after planning");
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      throw std::runtime_error("Mission planner response timed out");
    }
    const std::string frame_failure = global_state_error(initial_state.connection_epoch);
    if (!frame_failure.empty()) {
      throw std::runtime_error(frame_failure);
    }
    if (!(planned->position_tolerance_m > 0.0F)) {
      throw std::invalid_argument("Planned waypoint position tolerance (m) must be positive");
    }
    if (planned->waypoint_positions.empty() && !planned->orbit_after_waypoints &&
      !planned->has_explicit_landing_position)
    {
      throw std::invalid_argument("Planned route requires waypoints, a circle, or explicit landing");
    }
    if (planned->orbit_after_waypoints &&
      (planned->orbit_revolutions != 1.0F ||
      !(planned->orbit_timeout_sec > 0.0F &&
      planned->orbit_timeout_sec <= maximum_planned_orbit_timeout_sec)))
    {
      throw std::invalid_argument("Planned orbit requires one revolution and a timeout of at most 600 s");
    }
    std::shared_ptr<Mission::Goal> mission = std::make_shared<Mission::Goal>();
    mission->frame_id = "wgs84";
    mission->takeoff_altitude_m = planned->takeoff_altitude_m;
    mission->waypoint_positions = planned->waypoint_positions;
    mission->position_tolerance_m = planned->position_tolerance_m;
    mission->land_after_waypoints = true;
    mission->has_explicit_landing_position = planned->has_explicit_landing_position;
    mission->landing_position = planned->landing_position;
    mission->orbit_after_waypoints = planned->orbit_after_waypoints;
    mission->orbit_center_geographic = planned->orbit_center_geographic;
    mission->orbit_radius_m = planned->orbit_radius_m;
    mission->orbit_tangential_speed_mps = planned->orbit_tangential_speed_mps;
    mission->orbit_revolutions = planned->orbit_revolutions;
    mission->orbit_timeout_sec = planned->orbit_timeout_sec;
    execute_mission<FlightPlan>(goal_handle, mission, initial_state, started_at);
  } catch (const std::exception & exception) {
    std::shared_ptr<FlightPlan::Result> result = std::make_shared<FlightPlan::Result>();
    result->message = exception.what();
    finish_unsuccessful<FlightPlan>(goal_handle, result);
  }
}

template<typename ActionT>
void MissionExecutionNode::execute_mission(
  const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & goal_handle,
  const std::shared_ptr<const Mission::Goal> & input_goal,
  const std::optional<swarm_interfaces::msg::VehicleState> & captured_state,
  const std::chrono::steady_clock::time_point started_at)
{
  std::shared_ptr<typename ActionT::Result> result = std::make_shared<typename ActionT::Result>();
  result->completed_waypoints = 0;
  result->orbit_completed = false;
  const std::function<bool()> parent_is_canceling = [this, goal_handle]() {
      return goal_handle->is_canceling() || command_is_interrupted();
    };
  const std::shared_ptr<NativeMissionProgress> native_progress =
    std::make_shared<NativeMissionProgress>();
  const std::function<void(std::uint32_t, std::uint32_t, float, const std::string &)> publish_feedback =
    [goal_handle](const std::uint32_t current_waypoint, const std::uint32_t completed_waypoints,
      const float distance_to_target, const std::string & status) {
      std::shared_ptr<typename ActionT::Feedback> feedback =
        std::make_shared<typename ActionT::Feedback>();
      feedback->current_waypoint = current_waypoint;
      feedback->completed_waypoints = completed_waypoints;
      feedback->distance_to_target_m = distance_to_target;
      feedback->status = status;
      if (goal_handle->is_active()) {
        goal_handle->publish_feedback(feedback);
      }
    };

  try {
    const auto maximum_deadline = checked_deadline(
      started_at, maximum_mission_duration_sec_, maximum_timeout_sec);
    const swarm_interfaces::msg::VehicleState initial_state = captured_state ?
      *captured_state : starting_state(parent_is_canceling, maximum_deadline);
    const std::shared_ptr<const Mission::Goal> goal =
      std::make_shared<Mission::Goal>(resolve_mission(*input_goal, initial_state));
    swarm_interfaces::action::FlyMission::Goal onboard_goal;
    onboard_goal.starting_position = initial_state.geographic_position;
    const std::optional<swarm_interfaces::msg::GeographicPosition> landing_position =
      goal->has_explicit_landing_position ? std::optional{goal->landing_position} : std::nullopt;
    if (require_explicit_landing_ && !landing_position) {
      throw std::invalid_argument("Stored missions require an explicit WGS84 and AMSL landing position");
    }
    onboard_goal.takeoff_position = validate_mission(
      *goal, initial_state, mission_limits_, flight_capabilities_.allows(true) && local_supervisor_,
      landing_position);
    const MissionBudget budget = mission_budget(
      goal->waypoint_positions.size(), static_cast<double>(goal->waypoint_timeout_sec),
      default_waypoint_timeout_sec_, child_result_timeout_sec_ + result_timeout_margin_sec,
      maximum_mission_duration_sec_);
    const double orbit_result_timeout = goal->orbit_after_waypoints ?
      std::max(child_result_timeout_sec_, static_cast<double>(goal->orbit_timeout_sec) + 30.0) : 0.0;
    const bool lands_after_orbit = goal->land_after_waypoints && goal->orbit_after_waypoints;
    const double landing_result_timeout = lands_after_orbit ? child_result_timeout_sec_ : 0.0;
    const double handoff_timeout = action_server_timeout_sec_ *
      (1.0 + static_cast<double>(goal->orbit_after_waypoints) + static_cast<double>(lands_after_orbit));
    const double normal_duration = checked_mission_duration(
      {starting_position_timeout_sec_, captured_state ? action_server_timeout_sec_ : 0.0,
        budget.total_sec, orbit_result_timeout, landing_result_timeout, handoff_timeout},
      maximum_mission_duration_sec_);
    const auto operation_deadline = checked_deadline(
      started_at, normal_duration, maximum_mission_duration_sec_);
    const auto phase_deadline = [operation_deadline](const double allowance_sec) {
        return std::min(deadline_after(allowance_sec), operation_deadline);
      };
    if (std::chrono::steady_clock::now() >= operation_deadline) {
      throw std::runtime_error("Normal mission budget expired during preflight");
    }
    if (goal->orbit_after_waypoints && !local_supervisor_->prepare()) {
      throw std::runtime_error("Local supervisor is unavailable before mission orbit dispatch");
    }
    onboard_goal.position_tolerance_m = goal->position_tolerance_m;
    onboard_goal.waypoint_timeout_sec = budget.waypoint_timeout_sec;
    onboard_goal.look_at_point_of_interest = goal->look_at_point_of_interest;
    onboard_goal.look_at_position = goal->look_at_geographic_position;
    onboard_goal.land_after_waypoints = goal->land_after_waypoints && !goal->orbit_after_waypoints;
    if (landing_position) {
      onboard_goal.has_explicit_landing_position = true;
      onboard_goal.landing_position = *landing_position;
    }
    onboard_goal.waypoint_positions = goal->waypoint_positions;
    const std::size_t expected_waypoints = onboard_goal.waypoint_positions.size();
    std::optional<std::uint32_t> reported_waypoints;
    bool is_result_status_consistent = false;
    bool reports_success = false;
    const std::uint64_t connection_epoch = initial_state.connection_epoch;
    const ChildActionOutcome onboard_outcome = run_child_action<swarm_interfaces::action::FlyMission>(
      onboard_client_, child_pending_, goal_handle->get_goal_id(), onboard_goal,
      phase_deadline(action_server_timeout_sec_), phase_deadline(budget.total_sec),
      parent_is_canceling,
      [this]() {return stopping_.load();},
      [this, connection_epoch]() {
        const std::string state_failure = state_error(true, false, false);
        return state_failure.empty() ? global_state_error(connection_epoch) : state_failure;
      },
      [this, connection_epoch, native_progress]() {
        {
          std::lock_guard<std::mutex> lock(native_progress->mutex);
          if (!native_progress->failure.empty()) {
            return native_progress->failure;
          }
        }
        return active_state_error(ChildOperation::NativeMission, connection_epoch);
      },
      [publish_feedback, native_progress, expected_waypoints](
        const swarm_interfaces::action::FlyMission::Feedback & feedback) {
        std::lock_guard<std::mutex> lock(native_progress->mutex);
        if (native_progress->is_closed || !native_progress->failure.empty()) {
          return;
        }
        if (feedback.completed_waypoints < native_progress->completed_waypoints ||
          feedback.completed_waypoints > expected_waypoints ||
          (feedback.current_waypoint != 0 &&
          (feedback.current_waypoint > expected_waypoints ||
          feedback.current_waypoint != feedback.completed_waypoints + 1U)))
        {
          native_progress->failure = "Invalid native mission feedback: current waypoint " +
            std::to_string(feedback.current_waypoint) + ", completed " +
            std::to_string(feedback.completed_waypoints) + "/" + std::to_string(expected_waypoints) +
            ", previously verified " + std::to_string(native_progress->completed_waypoints);
          return;
        }
        native_progress->completed_waypoints = feedback.completed_waypoints;
        publish_feedback(feedback.current_waypoint, feedback.completed_waypoints,
          feedback.distance_to_target_m, feedback.status);
      },
      [&reported_waypoints, &is_result_status_consistent, &reports_success](
        const rclcpp_action::ResultCode code,
        const swarm_interfaces::action::FlyMission::Result & child_result) {
        reported_waypoints = child_result.completed_waypoints;
        reports_success = child_result.success;
        is_result_status_consistent = reports_success ?
          code == rclcpp_action::ResultCode::SUCCEEDED :
          code == rclcpp_action::ResultCode::ABORTED || code == rclcpp_action::ResultCode::CANCELED;
      });
    std::string native_progress_failure;
    {
      std::lock_guard<std::mutex> lock(native_progress->mutex);
      native_progress->is_closed = true;
      native_progress_failure = native_progress->failure;
      if (native_progress_failure.empty() && reported_waypoints) {
        if (!is_result_status_consistent) {
          native_progress_failure = "Native mission ROS status conflicts with its result";
        } else if (*reported_waypoints < native_progress->completed_waypoints ||
          *reported_waypoints > expected_waypoints ||
          (reports_success && *reported_waypoints != expected_waypoints))
        {
          native_progress_failure = "Invalid native mission result: completed " +
            std::to_string(*reported_waypoints) + "/" + std::to_string(expected_waypoints) +
            ", previously verified " + std::to_string(native_progress->completed_waypoints);
        } else {
          native_progress->completed_waypoints = *reported_waypoints;
        }
      }
      result->completed_waypoints = native_progress->completed_waypoints;
    }
    if (!native_progress_failure.empty() || !onboard_outcome.succeeded) {
      result->message = "Onboard mission failed or was interrupted: " +
        (native_progress_failure.empty() ? onboard_outcome.message : native_progress_failure);
      bool cancellation_completed =
        native_progress_failure.empty() && onboard_outcome.cancellation_completed;
      if (cancellation_completed && onboard_outcome.terminal_code && goal_handle->is_canceling()) {
        cancellation_completed = wait_for_handoff(
          MissionHandoff::NativeStop, connection_epoch, false,
          [this]() {return stopping_.load() || !rclcpp::ok();}).has_value();
        if (!cancellation_completed) {
          result->message = "Fresh vehicle state did not confirm the native cancellation handoff";
        }
      }
      finish_unsuccessful<ActionT>(goal_handle, result, cancellation_completed);
      return;
    }

    const auto require_handoff = [this, connection_epoch, &parent_is_canceling, operation_deadline](
      const MissionHandoff phase, const bool requires_local_position, const std::string & description)
      -> swarm_interfaces::msg::VehicleState {
        const std::optional<swarm_interfaces::msg::VehicleState> state = wait_for_handoff(
          phase, connection_epoch, requires_local_position, parent_is_canceling, operation_deadline);
        if (state) {
          return *state;
        }
        if (parent_is_canceling()) {
          throw std::runtime_error("Mission interrupted during " + description);
        }
        throw std::runtime_error("Fresh vehicle state did not confirm " + description);
      };
    const swarm_interfaces::msg::VehicleState handoff_state = require_handoff(
      onboard_goal.land_after_waypoints ? MissionHandoff::Landed : MissionHandoff::NativeHold,
      goal->orbit_after_waypoints,
      onboard_goal.land_after_waypoints ? "native landing and disarm" : "native Hold handoff");
    const std::uint32_t completed_waypoints = result->completed_waypoints;
    if (goal->orbit_after_waypoints) {
      RCLCPP_INFO(get_logger(), "Starting mission OrbitPoint child action");
      publish_feedback(0, completed_waypoints, 0.0F, "Orbiting point of interest");
      swarm_interfaces::action::OrbitPoint::Goal orbit_goal;
      orbit_goal.center_position = local_orbit_center(
        goal->orbit_center_geographic, handoff_state, mission_limits_);
      orbit_goal.frame_id = "local_enu";
      orbit_goal.radius_m = goal->orbit_radius_m;
      orbit_goal.clockwise = goal->orbit_clockwise;
      orbit_goal.tangential_speed_mps = goal->orbit_tangential_speed_mps;
      orbit_goal.revolutions = goal->orbit_revolutions;
      orbit_goal.timeout_sec = goal->orbit_timeout_sec;
      float completed_revolutions = 0.0F;
      std::optional<rclcpp_action::GoalUUID> supervised_orbit;
      const ChildActionOutcome orbit_outcome = run_child_action<swarm_interfaces::action::OrbitPoint>(
        orbit_client_, child_pending_, goal_handle->get_goal_id(), orbit_goal,
        phase_deadline(action_server_timeout_sec_), phase_deadline(orbit_result_timeout),
        parent_is_canceling,
        [this]() {return stopping_.load();},
        [this, connection_epoch]() {
          return mission_handoff_state(MissionHandoff::NativeHold, connection_epoch, true) &&
                 local_supervisor_->prepare() ?
            std::string{} : "Fresh vehicle state lost native Hold before orbit dispatch";
        },
        [this, handoff_state, &supervised_orbit]() {
          const std::string state_failure =
            active_state_error(ChildOperation::Orbit, handoff_state.connection_epoch);
          if (!state_failure.empty()) {
            return state_failure;
          }
          return !supervised_orbit ||
                 local_supervisor_->owns(*supervised_orbit, handoff_state.connection_epoch) ?
            frame_error(handoff_state) : "Local supervisor no longer owns the accepted orbit";
        },
        [goal_handle, completed_waypoints](const swarm_interfaces::action::OrbitPoint::Feedback & child_feedback) {
          std::shared_ptr<typename ActionT::Feedback> feedback =
            std::make_shared<typename ActionT::Feedback>();
          feedback->completed_waypoints = completed_waypoints;
          feedback->distance_to_target_m = std::numeric_limits<float>::quiet_NaN();
          feedback->orbit_completed_revolutions = child_feedback.completed_revolutions;
          feedback->status = child_feedback.status;
          if (goal_handle->is_active()) {
            goal_handle->publish_feedback(feedback);
          }
        },
        [&completed_revolutions](rclcpp_action::ResultCode,
          const swarm_interfaces::action::OrbitPoint::Result & orbit_result) {
          completed_revolutions = orbit_result.completed_revolutions;
        },
        [](ChildDispatch) {},
        [this, connection_epoch, &parent_is_canceling, &supervised_orbit, operation_deadline](
          const rclcpp_action::GoalUUID & child_id) {
          const std::string failure = claim_supervision(
            child_id, connection_epoch, [&parent_is_canceling, operation_deadline]() {
              return parent_is_canceling() || std::chrono::steady_clock::now() >= operation_deadline;
            });
          if (failure.empty()) {
            supervised_orbit = child_id;
          }
          return failure;
        });
      if (!orbit_outcome.succeeded) {
        if (supervised_orbit && !orbit_outcome.cancellation_completed) {
          local_supervisor_->close();
        }
        result->message = "Orbit failed: " + orbit_outcome.message;
        RCLCPP_ERROR(get_logger(), "%s", result->message.c_str());
        finish_unsuccessful<ActionT>(goal_handle, result, orbit_outcome.cancellation_completed);
        return;
      }
      if (!std::isfinite(completed_revolutions) || completed_revolutions < orbit_goal.revolutions) {
        throw std::runtime_error("Orbit result did not confirm the requested revolutions");
      }
      require_handoff(MissionHandoff::OffboardHold, true, "Offboard hold after orbit");
      result->orbit_completed = true;
      RCLCPP_INFO(get_logger(), "Mission OrbitPoint child action completed");
    }

    if (lands_after_orbit) {
      publish_feedback(0, completed_waypoints, 0.0F, "Landing");
      swarm_interfaces::action::Land::Goal land_goal;
      land_goal.timeout_sec = 0.0F;
      bool has_landed = false;
      const ChildActionOutcome land_outcome = run_child_action<swarm_interfaces::action::Land>(
        land_client_, child_pending_, goal_handle->get_goal_id(), land_goal,
        phase_deadline(action_server_timeout_sec_), phase_deadline(landing_result_timeout),
        parent_is_canceling,
        [this]() {return stopping_.load();},
        [this, connection_epoch]() {
          return mission_handoff_state(MissionHandoff::OffboardHold, connection_epoch, true) ?
            std::string{} : "Fresh vehicle state lost Offboard hold before landing dispatch";
        },
        [this, connection_epoch]() {
          return active_state_error(ChildOperation::Landing, connection_epoch);
        },
        [publish_feedback, completed_waypoints](const swarm_interfaces::action::Land::Feedback & feedback) {
          publish_feedback(0, completed_waypoints, 0.0F, feedback.status);
        },
        [&has_landed](rclcpp_action::ResultCode, const swarm_interfaces::action::Land::Result & land_result) {
          has_landed = land_result.landed;
        },
        [this](const ChildDispatch phase) {
          if (phase == ChildDispatch::Attempted) {
            local_supervisor_->release();
          }
        });
      if (!land_outcome.succeeded) {
        result->message = "Landing failed: " + land_outcome.message;
        finish_unsuccessful<ActionT>(goal_handle, result, land_outcome.cancellation_completed);
        return;
      }
      if (!has_landed) {
        throw std::runtime_error("Landing result did not confirm touchdown");
      }
      require_handoff(MissionHandoff::Landed, false, "landing and disarm");
    }

    if (parent_is_canceling()) {
      result->success = false;
      result->message = "Mission canceled before completion";
      finish_unsuccessful<ActionT>(goal_handle, result);
      return;
    }

    if (std::chrono::steady_clock::now() >= operation_deadline) {
      throw std::runtime_error("Normal mission deadline expired before completion");
    }
    result->success = true;
    result->message = result->orbit_completed ?
      "Waypoint mission and orbit completed" : "Waypoint mission completed";
    RCLCPP_INFO(get_logger(), "%s", result->message.c_str());
    goal_handle->succeed(result);
  } catch (const std::exception & exception) {
    result->success = false;
    result->message = exception.what();
    RCLCPP_ERROR(get_logger(), "Waypoint mission failed: %s", exception.what());
    {
      std::lock_guard<std::mutex> lock(native_progress->mutex);
      native_progress->is_closed = true;
      result->completed_waypoints = native_progress->completed_waypoints;
    }
    finish_unsuccessful<ActionT>(goal_handle, result, !child_pending_->load());
  }
}

}  // namespace mission_execution
