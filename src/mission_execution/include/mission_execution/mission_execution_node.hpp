// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <swarm_interfaces/action/execute_waypoint_mission.hpp>
#include <swarm_interfaces/action/execute_flight_plan.hpp>
#include <swarm_interfaces/action/fly_mission.hpp>
#include <swarm_interfaces/flight_capabilities.hpp>
#include <swarm_interfaces/action/follow_trajectory.hpp>
#include <swarm_interfaces/action/land.hpp>
#include <swarm_interfaces/action/navigate_to.hpp>
#include <swarm_interfaces/action/orbit_point.hpp>
#include <swarm_interfaces/action/takeoff.hpp>
#include <swarm_interfaces/msg/vehicle_state.hpp>
#include <swarm_interfaces/srv/plan_flight.hpp>

#include "mission_execution/geometry.hpp"
#include "mission_execution/local_supervisor_client.hpp"

namespace mission_execution
{

/// Owns application command admission, landing preemption, and vehicle action selection.
class MissionExecutionNode : public rclcpp::Node
{
public:
  /// Creates the mission action server, vehicle clients, and worker thread.
  explicit MissionExecutionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  /// Stops and joins the mission worker thread.
  ~MissionExecutionNode() override;
  /// Closes admission and drains accepted work while the ROS executor can still receive results.
  void stop();

private:
  using Mission = swarm_interfaces::action::ExecuteWaypointMission;
  using MissionHandle = rclcpp_action::ServerGoalHandle<Mission>;
  using FlightPlan = swarm_interfaces::action::ExecuteFlightPlan;
  using FlightPlanHandle = rclcpp_action::ServerGoalHandle<FlightPlan>;
  using PlanFlight = swarm_interfaces::srv::PlanFlight;

  enum class ChildOperation {Takeoff, LocalFlight, Orbit, NativeMission, Landing};
  enum class MissionHandoff {NativeHold, OffboardHold, Landed, NativeStop, LocalStop};

  /// Reserves one command or schedules landing ahead of the interrupted command.
  bool reserve_command(
    bool is_goal_valid, bool is_landing = false, bool requires_simulation_profile = false);
  /// Reports shutdown or a pending landing that interrupts ordinary flight work.
  bool command_is_interrupted();
  /// Checks transport freshness and frame identity with the state mutex held.
  bool has_fresh_state() const;
  /// Returns a diagnostic when state cannot support the selected operation.
  std::string state_error(bool is_takeoff, bool is_landing, bool requires_yaw);
  /// Checks the state required during child execution in its original connection epoch.
  std::string active_state_error(
    ChildOperation operation, std::uint64_t connection_epoch, bool requires_yaw = false);
  /// Captures fresh state in the original epoch when it confirms the requested phase.
  std::optional<swarm_interfaces::msg::VehicleState> mission_handoff_state(
    MissionHandoff phase, std::uint64_t connection_epoch, bool requires_local_position = false);
  /// Waits for independent same-epoch evidence of the requested handoff.
  std::optional<swarm_interfaces::msg::VehicleState> wait_for_handoff(
    MissionHandoff phase, std::uint64_t connection_epoch, bool requires_local_position,
    const std::function<bool()> & is_interrupted,
    std::chrono::steady_clock::time_point operation_deadline =
    std::chrono::steady_clock::time_point::max());
  /// Captures fresh local and fused geographic positions for one mission start.
  swarm_interfaces::msg::VehicleState starting_state(
    const std::function<bool()> & is_interrupted,
    std::chrono::steady_clock::time_point operation_deadline =
    std::chrono::steady_clock::time_point::max());
  /// Rejects a changed local coordinate frame while executing translated instructions.
  std::string frame_error(const swarm_interfaces::msg::VehicleState & captured_state);
  /// Checks the fused estimate and captured connection epoch across local resets.
  std::string global_state_error(std::uint64_t connection_epoch);
  /// Claims an accepted local child while its parent command can still supervise it.
  std::string claim_supervision(
    const rclcpp_action::GoalUUID & child_id, std::uint64_t epoch,
    const std::function<bool()> & is_interrupted);
  /// Renews while the local connection and the current vehicle observation remain valid.
  void renew_supervision();
  /// Sends JSON to the planning service and executes its validated selected assignment.
  void execute_flight_plan(const std::shared_ptr<FlightPlanHandle> & goal_handle);
  /// Creates a public operation endpoint with shared command admission.
  template<typename ActionT>
  typename rclcpp_action::Server<ActionT>::SharedPtr create_operation_server(
    const std::string & name,
    const typename rclcpp_action::Client<ActionT>::SharedPtr & client,
    bool is_landing = false);
  /// Checks state, dispatches one operation, and preserves child feedback and result fields.
  template<typename ActionT>
  void execute_operation(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & goal_handle,
    const typename rclcpp_action::Client<ActionT>::SharedPtr & client, bool is_landing);
  /// Queues accepted command work and retains terminal responsibility through worker failures.
  template<typename ActionT>
  void enqueue_goal(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & handle,
    std::function<void()> job, bool is_landing = false);
  /// Releases one completed public command reservation.
  void release_command(bool is_landing);
  /// Runs queued command jobs until the node shuts down.
  void worker_loop();
  /// Dispatches an onboard route and any finite-orbit tail through vehicle control.
  template<typename ActionT>
  void execute_mission(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & goal_handle,
    const std::shared_ptr<const Mission::Goal> & goal,
    const std::optional<swarm_interfaces::msg::VehicleState> & captured_state = std::nullopt,
    std::chrono::steady_clock::time_point started_at = std::chrono::steady_clock::now());

  swarm_interfaces::FlightCapabilities flight_capabilities_;
  bool require_explicit_landing_{false};
  bool require_verified_px4_identity_{false};
  double telemetry_timeout_sec_{1.0};
  double starting_position_timeout_sec_{10.0};
  double action_server_timeout_sec_{10.0};
  double child_result_timeout_sec_{90.0};
  double default_waypoint_timeout_sec_{30.0};
  double maximum_mission_duration_sec_{3600.0};
  MissionLimits mission_limits_;
  std::string vehicle_id_;
  std::string local_frame_id_;
  std::unique_ptr<LocalSupervisorClient> local_supervisor_;
  rclcpp::CallbackGroup::SharedPtr supervision_group_;
  rclcpp::TimerBase::SharedPtr supervision_timer_;
  bool command_active_{false};
  bool landing_pending_{false};
  std::atomic<bool> stopping_{false};
  std::shared_ptr<std::atomic<bool>> child_pending_{std::make_shared<std::atomic<bool>>(false)};
  std::mutex command_mutex_;
  std::mutex state_mutex_;
  std::condition_variable state_condition_;
  swarm_interfaces::msg::VehicleState latest_vehicle_state_;
  bool has_vehicle_state_{false};
  std::chrono::steady_clock::time_point vehicle_state_received_{};
  std::mutex worker_mutex_;
  std::condition_variable worker_condition_;
  std::deque<std::function<void()>> worker_jobs_;
  bool worker_stopping_{false};
  std::thread worker_thread_;

  rclcpp_action::Server<Mission>::SharedPtr mission_server_;
  rclcpp_action::Server<FlightPlan>::SharedPtr flight_plan_server_;
  rclcpp::Client<PlanFlight>::SharedPtr planner_client_;
  rclcpp_action::Server<swarm_interfaces::action::Takeoff>::SharedPtr takeoff_server_;
  rclcpp_action::Server<swarm_interfaces::action::NavigateTo>::SharedPtr navigation_server_;
  rclcpp_action::Server<swarm_interfaces::action::FollowTrajectory>::SharedPtr trajectory_server_;
  rclcpp_action::Server<swarm_interfaces::action::OrbitPoint>::SharedPtr orbit_server_;
  rclcpp_action::Server<swarm_interfaces::action::Land>::SharedPtr land_server_;
  rclcpp_action::Client<swarm_interfaces::action::Takeoff>::SharedPtr takeoff_client_;
  rclcpp_action::Client<swarm_interfaces::action::FlyMission>::SharedPtr onboard_client_;
  rclcpp_action::Client<swarm_interfaces::action::NavigateTo>::SharedPtr navigation_client_;
  rclcpp_action::Client<swarm_interfaces::action::FollowTrajectory>::SharedPtr trajectory_client_;
  rclcpp_action::Client<swarm_interfaces::action::OrbitPoint>::SharedPtr orbit_client_;
  rclcpp_action::Client<swarm_interfaces::action::Land>::SharedPtr land_client_;
  rclcpp::Subscription<swarm_interfaces::msg::VehicleState>::SharedPtr state_subscription_;
};

}  // namespace mission_execution
