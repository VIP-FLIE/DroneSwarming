// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <swarm_interfaces/action/execute_flight_plan.hpp>
#include <swarm_interfaces/action/hold_geographic.hpp>
#include <swarm_interfaces/action/land.hpp>
#include <swarm_interfaces/action/navigate_to.hpp>
#include <swarm_interfaces/action/takeoff.hpp>
#include <swarm_interfaces/msg/geographic_step.hpp>
#include <swarm_interfaces/msg/vehicle_state.hpp>
#include <swarm_interfaces/srv/plan_flight.hpp>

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

private:
  using FlightPlan = swarm_interfaces::action::ExecuteFlightPlan;
  using FlightPlanHandle = rclcpp_action::ServerGoalHandle<FlightPlan>;
  using PlanFlight = swarm_interfaces::srv::PlanFlight;
  using VehicleState = swarm_interfaces::msg::VehicleState;
  using GeographicStep = swarm_interfaces::msg::GeographicStep;
  using SteadyClock = std::chrono::steady_clock;
  using Land = swarm_interfaces::action::Land;
  using LandHandle = rclcpp_action::ServerGoalHandle<Land>;

  /// Carries the observed terminal state and cause after a geographic action.
  struct GeographicStageOutcome
  {
    std::optional<VehicleState> final_state;
    std::string message;
    std::uint8_t failure_code{FlightPlan::Result::CHILD_FAILED};
    SteadyClock::time_point interruption_started{};
  };

  /// Reserves one command or schedules landing ahead of the interrupted command.
  bool reserve_command(bool is_goal_valid, bool is_landing = false);
  /// Reports shutdown or a pending landing that interrupts ordinary flight work.
  bool command_is_interrupted();
  /// Requires fresh local position before explicit landing outside geographic authority.
  std::string landing_state_error();
  /// Keeps geographic receive age tied to a current, advancing source sample.
  void receive_state(const VehicleState & message);
  /// Returns the latest coherent position within the monotonic freshness budget.
  std::optional<VehicleState> fresh_geographic_state();
  /// Sends GeoJSON to the planning service and dispatches the admitted route in order.
  void execute_flight_plan(const std::shared_ptr<FlightPlanHandle> & goal_handle);
  /// Submits the file against one starting snapshot within the admission deadline.
  PlanFlight::Response::SharedPtr request_geographic_plan(
    const std::string & plan_json, const VehicleState & starting_state,
    SteadyClock::time_point deadline, const std::function<bool()> & is_interrupted);
  /// Runs one geographic child and checks its correlated observation before crediting completion.
  GeographicStageOutcome execute_geographic_stage(
    const GeographicStep & step, std::uint64_t epoch,
    SteadyClock::time_point deadline, const std::function<bool()> & is_interrupted,
    std::optional<SteadyClock::time_point> cancellation_deadline = std::nullopt);
  /// Confirms grounded state or requests a bounded guarded landing in the approved pad column.
  std::optional<VehicleState> recover_geographic_flight(
    std::uint64_t epoch, SteadyClock::time_point deadline);
  /// Resolves an explicit landing queued during geographic authority using the pad guard.
  bool execute_priority_geographic_landing(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<Land>> & goal_handle);
  /// Routes explicit landing through the geographic guard when a plan owns flight authority.
  void execute_landing(const std::shared_ptr<LandHandle> & goal_handle);
  /// Queues admitted command work for execution outside ROS callbacks.
  void enqueue(std::function<void()> job, bool is_landing = false);
  /// Runs queued command jobs until the node shuts down.
  void worker_loop();
  double telemetry_timeout_sec_{1.0};
  double starting_position_timeout_sec_{10.0};
  double action_server_timeout_sec_{10.0};
  double child_result_timeout_sec_{90.0};
  double maximum_plan_altitude_m_{30.0};
  double maximum_plan_distance_m_{100.0};
  std::string vehicle_id_;
  std::string site_profile_;
  bool geographic_command_active_{false};
  bool landing_requires_geographic_guard_{false};
  // A later ordinary action cannot claim unconfirmed geographic authority.
  std::uint64_t geographic_authority_epoch_{0};
  bool command_active_{false};
  bool landing_pending_{false};
  std::atomic<bool> stopping_{false};
  std::shared_ptr<std::atomic<bool>> child_pending_{std::make_shared<std::atomic<bool>>(false)};
  std::mutex command_mutex_;
  std::mutex state_mutex_;
  swarm_interfaces::msg::VehicleState latest_vehicle_state_;
  bool has_vehicle_state_{false};
  SteadyClock::time_point vehicle_state_received_{};
  VehicleState geographic_state_;
  SteadyClock::time_point geographic_state_received_{};
  bool has_advancing_geographic_state_{false};
  std::set<std::uint64_t> retired_source_epochs_;
  std::mutex worker_mutex_;
  std::condition_variable worker_condition_;
  std::deque<std::function<void()>> worker_jobs_;
  bool worker_stopping_{false};
  std::thread worker_thread_;

  rclcpp_action::Server<FlightPlan>::SharedPtr flight_plan_server_;
  rclcpp::Client<PlanFlight>::SharedPtr planner_client_;
  rclcpp_action::Server<swarm_interfaces::action::Land>::SharedPtr land_server_;
  rclcpp_action::Client<swarm_interfaces::action::Takeoff>::SharedPtr takeoff_client_;
  rclcpp_action::Client<swarm_interfaces::action::NavigateTo>::SharedPtr navigation_client_;
  rclcpp_action::Client<Land>::SharedPtr land_client_;
  rclcpp_action::Client<swarm_interfaces::action::HoldGeographic>::SharedPtr hold_client_;
  rclcpp::Subscription<swarm_interfaces::msg::VehicleState>::SharedPtr state_subscription_;
};

}  // namespace mission_execution
