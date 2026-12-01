// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "vehicle_control/command_transition.hpp"
#include "vehicle_control/local_authority.hpp"
#include "vehicle_control/local_supervisor.hpp"
#include "vehicle_control/trajectory.hpp"
#include "vehicle_control/onboard_mission.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <swarm_interfaces/action/land.hpp>
#include <swarm_interfaces/action/follow_trajectory.hpp>
#include <swarm_interfaces/action/navigate_to.hpp>
#include <swarm_interfaces/action/orbit_point.hpp>
#include <swarm_interfaces/action/takeoff.hpp>
#include <swarm_interfaces/flight_capabilities.hpp>
#include <swarm_interfaces/msg/vehicle_state.hpp>

namespace vehicle_control
{

/// Exposes vehicle actions and state through native missions and Offboard control.
class VehicleControlNode : public rclcpp::Node
{
public:
  /// Declares parameters and creates the vehicle action and telemetry interfaces.
  VehicleControlNode();
  /// Stops and joins the flight-action worker thread.
  ~VehicleControlNode() override;
  /// Stops admission and drains accepted flight work while the ROS executor still runs.
  void stop();

private:
  using Takeoff = swarm_interfaces::action::Takeoff;
  using NavigateTo = swarm_interfaces::action::NavigateTo;
  using FollowTrajectory = swarm_interfaces::action::FollowTrajectory;
  using OrbitPoint = swarm_interfaces::action::OrbitPoint;
  using Land = swarm_interfaces::action::Land;
  using FlyMission = swarm_interfaces::action::FlyMission;
  using FlyMissionHandle = rclcpp_action::ServerGoalHandle<FlyMission>;
  using TakeoffHandle = rclcpp_action::ServerGoalHandle<Takeoff>;
  using NavigateHandle = rclcpp_action::ServerGoalHandle<NavigateTo>;
  using FollowTrajectoryHandle = rclcpp_action::ServerGoalHandle<FollowTrajectory>;
  using OrbitHandle = rclcpp_action::ServerGoalHandle<OrbitPoint>;
  using LandHandle = rclcpp_action::ServerGoalHandle<Land>;

  enum class GoalKind : std::uint8_t
  {
    None,
    Takeoff,
    Navigate,
    FollowTrajectory,
    Orbit,
    Land,
    OnboardMission
  };

  struct LocalControl
  {
    LocalAuthority authority;
    swarm_interfaces::local_supervision::GoalId goal_id;
    std::chrono::steady_clock::time_point first_heartbeat_at{};
    std::optional<Position> target_position;
    std::optional<double> target_yaw_rad;
    std::optional<Position> look_at_position;
    std::chrono::steady_clock::time_point look_at_updated_at{};
  };

  struct PendingLocalControl
  {
    LocalControl control;
    std::uint64_t supervisor_connection_id;
    std::chrono::steady_clock::time_point claim_deadline;
  };

  /// Reserves a validated flight goal for the current supervisor when local control is required.
  bool reserve_goal(GoalKind kind, const rclcpp_action::GoalUUID & goal_id, bool require_yaw = false);
  /// Checks whether position telemetry is valid, finite, and recent.
  bool has_fresh_position(const VehicleTelemetry & telemetry) const;
  /// Checks fresh control telemetry and optional landing-state telemetry.
  bool has_fresh_control_telemetry(
    const VehicleTelemetry & telemetry, bool require_land_state) const;
  /// Checks the fresh commissioned DDS identity and the bound MAVLink autopilot.
  bool has_verified_px4_identity(const VehicleTelemetry & telemetry) const;
  /// Waits for a telemetry predicate while checking cancellation and deadline.
  bool wait_until(
    const std::function<bool(const VehicleTelemetry &)> & predicate,
    const std::chrono::steady_clock::time_point & deadline,
    const std::function<bool()> & is_cancelled,
    bool require_land_state,
    std::string & failure_message);
  /// Publishes at most once and reconciles its outcome through fresh vehicle status.
  CommandOutcome request_transition(
    const std::string & transition_name, const CommandRequest & command,
    const std::function<bool(const VehicleTelemetry &)> & predicate,
    const std::function<bool()> & is_cancelled,
    std::string & failure_message,
    std::optional<LocalPhase> required_local_phase = std::nullopt,
    std::chrono::steady_clock::time_point operation_deadline =
    std::chrono::steady_clock::time_point::max(),
    std::optional<LocalPhase> handoff_phase = std::nullopt,
    const VehicleTelemetry * expected_native_state = nullptr);
  /// Reconciles one published exchange while its operation and deadline are valid.
  CommandOutcome wait_for_command_result(
    const CommandExchange & exchange, std::optional<LocalPhase> local_phase,
    const std::function<bool(const VehicleTelemetry &)> & predicate,
    const std::function<bool()> & is_cancelled);
  /// Reports whether shutdown has requested that the worker stop taking side effects.
  bool command_worker_stopping();
  /// Waits through prestream while checking telemetry freshness and cancellation.
  bool wait_for_prestream(
    const std::function<bool()> & is_cancelled, std::string & failure_message);
  /// Checks the current phase and revokes control on invalid evidence. Requires the control mutex.
  bool validate_local_control(
    const VehicleTelemetry & telemetry, std::chrono::steady_clock::time_point now);
  /// Processes nonblocking session events and applies decisions under the control mutex.
  void service_local_supervision(
    const VehicleTelemetry & telemetry, std::chrono::steady_clock::time_point now);
  /// Revokes the current local target and lease while the control mutex is held.
  void revoke_local_lease();
  /// Starts the bounded prestream or continues an already-owned Offboard stream after the claim.
  bool start_local_control(
    const std::chrono::steady_clock::time_point & deadline, const std::function<bool()> & is_interrupted,
    std::string & failure_message);
  /// Captures the telemetry snapshot that confirms continuing local authority.
  bool read_local_control(VehicleTelemetry & telemetry);
  /// Closes the local publication gate before reporting failure.
  void release_local_control();
  /// Authorizes a bounded hold using the current target and confirmed airborne Offboard state.
  bool retain_local_hold();
  /// Publishes vehicle state with local ENU coordinates and freshness flags.
  void publish_state();
  /// Publishes the current valid local target while its operation owns the stream.
  void publish_control_setpoint();
  /// Releases the active goal and clears publication unless it authorized a bounded hold.
  void finish_goal();
  /// Queues an accepted goal and retains terminal responsibility through worker failure.
  template<typename ActionT>
  void enqueue_goal(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & handle,
    std::function<void()> job);
  /// Runs queued flight-action jobs until the node shuts down.
  void worker_loop();
  /// Runs takeoff through Offboard entry, arming, and reaching the target altitude.
  void execute_takeoff(const std::shared_ptr<TakeoffHandle> & goal_handle);
  /// Selects native Takeoff and verifies the requested altitude at the native Hold handoff.
  void execute_native_takeoff(const std::shared_ptr<TakeoffHandle> & goal_handle);
  /// Tracks navigation progress and holds position when navigation ends.
  void execute_navigation(const std::shared_ptr<NavigateHandle> & goal_handle);
  /// Interpolates timed ENU position and yaw setpoints while monitoring telemetry.
  void execute_follow_trajectory(
    const std::shared_ptr<FollowTrajectoryHandle> & goal_handle);
  /// Lands through PX4 Auto Land, disarms, and confirms Auto Loiter hold.
  void execute_land(const std::shared_ptr<LandHandle> & goal_handle);
  /// Commands PX4 Orbit, measures completed revolutions, and restores Offboard hold.
  void execute_orbit(const std::shared_ptr<OrbitHandle> & goal_handle);
  /// Returns whether the local-position reference matches the snapshot.
  bool has_same_local_reference(
    const VehicleTelemetry & current, const VehicleTelemetry & reference) const;
  /// Confirms settled Offboard hold, optionally transitioning from native Hold or Orbit.
  bool establish_offboard_hold(
    std::string & failure_message, const std::function<bool()> & is_interrupted,
    bool allow_mode_transition = true, double settle_timeout_sec = 15.0);
  /// Uploads a global route and monitors PX4-owned takeoff, waypoints, and landing.
  void execute_onboard_mission(const std::shared_ptr<FlyMissionHandle> & goal_handle);
  /// Confirms native Hold or landed disarm without overriding an operator-selected mode.
  bool stop_onboard_mission(std::string & failure_message, bool startup_uncertain = false);

  std::shared_ptr<Px4Adapter> px4_adapter_;
  std::unique_ptr<OnboardMission> onboard_mission_;
  OnboardLimits onboard_limits_;
  swarm_interfaces::FlightCapabilities flight_capabilities_;
  bool require_explicit_landing_{false};
  bool require_verified_px4_identity_{false};
  double setpoint_rate_hz_{20.0};
  double telemetry_timeout_sec_{1.0};
  double default_navigation_timeout_sec_{30.0};
  double default_position_tolerance_m_{0.5};
  double default_yaw_tolerance_rad_{0.2};
  double max_orbit_radius_m_{20.0};
  double max_orbit_speed_mps_{3.0};
  double max_orbit_center_distance_m_{100.0};
  double command_ack_timeout_sec_{2.0};
  double transition_timeout_sec_{5.0};
  double takeoff_timeout_sec_{30.0};
  std::uint8_t px4_system_id_{1};
  Position reserved_start_position_{};
  std::optional<GlobalPosition> reserved_native_takeoff_start_;
  GoalKind active_goal_{GoalKind::None};
  std::uint64_t active_operation_{0};
  std::uint64_t active_connection_epoch_{0};
  std::optional<LocalControl> local_control_;
  std::optional<PendingLocalControl> pending_local_control_;
  std::unique_ptr<LocalSupervisor> local_supervisor_;
  std::optional<swarm_interfaces::local_supervision::Lease> local_lease_;
  rclcpp_action::GoalUUID active_goal_id_{};
  std::uint64_t last_supervisor_sequence_{0};
  bool landing_command_started_{false};
  std::mutex control_mutex_;
  std::mutex worker_mutex_;
  std::condition_variable worker_condition_;
  std::deque<std::function<void()>> worker_jobs_;
  bool worker_stopping_{false};
  std::thread worker_thread_;

  rclcpp::Publisher<swarm_interfaces::msg::VehicleState>::SharedPtr state_publisher_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr supervision_timer_;
  rclcpp::TimerBase::SharedPtr state_timer_;
  rclcpp_action::Server<Takeoff>::SharedPtr takeoff_server_;
  rclcpp_action::Server<NavigateTo>::SharedPtr navigation_server_;
  rclcpp_action::Server<FollowTrajectory>::SharedPtr follow_trajectory_server_;
  rclcpp_action::Server<OrbitPoint>::SharedPtr orbit_server_;
  rclcpp_action::Server<Land>::SharedPtr land_server_;
  rclcpp_action::Server<FlyMission>::SharedPtr onboard_server_;
};

}  // namespace vehicle_control
