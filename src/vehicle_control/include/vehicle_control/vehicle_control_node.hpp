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
#include <string>
#include <thread>

#include "vehicle_control/px4_adapter.hpp"
#include "vehicle_control/trajectory.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <swarm_interfaces/action/land.hpp>
#include <swarm_interfaces/action/hold_geographic.hpp>
#include <swarm_interfaces/action/follow_trajectory.hpp>
#include <swarm_interfaces/action/navigate_to.hpp>
#include <swarm_interfaces/action/orbit_point.hpp>
#include <swarm_interfaces/action/takeoff.hpp>
#include <swarm_interfaces/msg/vehicle_state.hpp>

namespace vehicle_control
{

/// Exposes vehicle actions and state while managing the PX4 Offboard stream.
class VehicleControlNode : public rclcpp::Node
{
public:
  /// Declares parameters and creates the vehicle action and telemetry interfaces.
  VehicleControlNode();
  /// Stops and joins the flight-action worker thread.
  ~VehicleControlNode() override;

private:
  using Takeoff = swarm_interfaces::action::Takeoff;
  using NavigateTo = swarm_interfaces::action::NavigateTo;
  using FollowTrajectory = swarm_interfaces::action::FollowTrajectory;
  using OrbitPoint = swarm_interfaces::action::OrbitPoint;
  using HoldGeographic = swarm_interfaces::action::HoldGeographic;
  using Land = swarm_interfaces::action::Land;
  using TakeoffHandle = rclcpp_action::ServerGoalHandle<Takeoff>;
  using NavigateHandle = rclcpp_action::ServerGoalHandle<NavigateTo>;
  using FollowTrajectoryHandle = rclcpp_action::ServerGoalHandle<FollowTrajectory>;
  using OrbitHandle = rclcpp_action::ServerGoalHandle<OrbitPoint>;
  using HoldHandle = rclcpp_action::ServerGoalHandle<HoldGeographic>;
  using LandHandle = rclcpp_action::ServerGoalHandle<Land>;

  enum class GoalKind : std::uint8_t
  {
    None,
    Takeoff,
    Navigate,
    FollowTrajectory,
    Orbit,
    Hold,
    Land
  };

  /// Reserves a validated flight goal and optionally requires valid yaw telemetry.
  bool reserve_goal(
    GoalKind kind, bool require_yaw = false, std::optional<GlobalPosition> target = std::nullopt);
  /// Applies position, pad, cruise, and authority constraints before geographic reservation.
  bool can_reserve_geographic(
    GoalKind kind, const GlobalPosition & target, const VehicleTelemetry & telemetry) const;
  /// Preserves site-relative commanded position and velocity across estimator-frame changes.
  struct GeographicMotion
  {
    std::optional<GlobalPosition> target;
    Position position_site{};
    Position velocity_site{};
    GlobalPosition last_observation{};
    std::uint64_t last_sample_usec{0};
    std::uint64_t source_epoch{0};
    std::chrono::steady_clock::time_point last_setpoint{};
    std::uint8_t initial_navigation_state{0};
    bool offboard_entry_requested{false};
    bool arming_requested{false};
  };

  /// Checks fresh coherent position, velocity, controller identity, and landing-state evidence.
  bool has_fresh_geographic_state(const VehicleTelemetry & telemetry) const;
  /// Checks ongoing geographic stream ownership before a command or completion.
  bool has_geographic_authority(const VehicleTelemetry & telemetry);
  /// Starts a shaped geographic move from the last emitted position and velocity.
  void set_geographic_target(const GlobalPosition & target);
  /// Drops the old destination and brakes within the reserved motion volume.
  void brake_geographic_motion();
  /// Clears command authority. Caller holds control_mutex_.
  void revoke_stream();
  /// Advances the shaped geographic command and projects it for one PX4 setpoint.
  std::optional<Position> geographic_setpoint(const VehicleTelemetry & telemetry);
  /// Indicates that the shaped command has acquired its final geographic destination.
  bool geographic_command_reached(const GlobalPosition & target);
  /// Requires consecutive advancing settled samples for a geographic arrival or hold.
  std::optional<VehicleTelemetry> wait_for_geographic_arrival(
    const GlobalPosition & target, double hold_duration_sec,
    const std::chrono::steady_clock::time_point & deadline,
    const std::function<bool()> & is_cancelled,
    const std::function<void(double, double, const VehicleTelemetry &)> & progress,
    std::string & failure);
  /// Runs PX4 prestream, Offboard transition, and arming for a geographic takeoff.
  void execute_geographic_takeoff(const std::shared_ptr<TakeoffHandle> & handle);
  /// Runs a paced geographic transit to a measured settled arrival.
  void execute_geographic_navigation(const std::shared_ptr<NavigateHandle> & handle);
  /// Measures a continuous dwell at a geographic target.
  void execute_geographic_hold(const std::shared_ptr<HoldHandle> & handle);
  /// Hands a settled pad approach to PX4 and independently confirms touchdown.
  void execute_geographic_land(const std::shared_ptr<LandHandle> & handle);
  /// Indicates that worker polling must terminate.
  bool is_stopping() const;

  /// Checks whether position telemetry is valid, finite, and recent.
  bool has_fresh_position(const VehicleTelemetry & telemetry) const;
  /// Checks fresh control telemetry and optional landing-state telemetry.
  bool has_fresh_control_telemetry(
    const VehicleTelemetry & telemetry, bool require_land_state) const;
  /// Waits for a telemetry predicate while checking cancellation and deadline.
  bool wait_until(
    const std::function<bool(const VehicleTelemetry &)> & predicate,
    const std::chrono::steady_clock::time_point & deadline,
    const std::function<bool()> & is_cancelled,
    bool require_land_state,
    std::string & failure_message);
  /// Retries a PX4 command until its telemetry transition predicate succeeds.
  bool request_transition(
    const std::string & transition_name, std::uint32_t command,
    float parameter_1, float parameter_2, float parameter_3,
    const std::function<bool(const VehicleTelemetry &)> & predicate,
    const std::function<bool()> & is_cancelled, std::string & failure_message,
    std::chrono::steady_clock::time_point deadline =
    std::chrono::steady_clock::time_point::max());
  /// Waits for an accepted acknowledgment matching command and generation.
  bool wait_for_command_acknowledgement(
    std::uint32_t command, std::uint64_t generation,
    const std::chrono::steady_clock::time_point & deadline,
    const std::function<bool()> & is_cancelled,
    std::string & failure_message);
  /// Waits through prestream while checking telemetry freshness and cancellation.
  bool wait_for_prestream(
    const std::chrono::steady_clock::time_point & deadline,
    const std::function<bool()> & is_cancelled,
    std::string & failure_message);
  /// Sets the active target to the latest finite vehicle position.
  void hold_current_position();
  /// Publishes vehicle state with local ENU coordinates and freshness flags.
  void publish_state();
  /// Captures matching action evidence and state topic data from one telemetry observation.
  swarm_interfaces::msg::VehicleState make_state(const VehicleTelemetry & telemetry);
  /// Publishes requested Offboard prestream and active airborne Offboard setpoints.
  void publish_control_setpoint();
  /// Releases the active goal and clears stream state after PX4 exits Offboard.
  void finish_goal();
  /// Queues flight-action work for execution outside ROS callbacks.
  void enqueue(std::function<void()> job);
  /// Runs queued flight-action jobs until the node shuts down.
  void worker_loop();
  /// Runs takeoff through Offboard entry, arming, and reaching the target altitude.
  void execute_takeoff(const std::shared_ptr<TakeoffHandle> & goal_handle);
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
  /// Restores Offboard position hold after PX4 exits Orbit under this action's control.
  bool restore_offboard_after_orbit(std::string & failure_message);

  std::shared_ptr<Px4Adapter> px4_adapter_;
  bool enable_flight_commands_{false};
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
  std::string vehicle_id_;
  std::optional<GeographicMotion> geographic_motion_;
  std::uint64_t reserved_source_epoch_{0};
  std::uint64_t stream_source_epoch_{0};
  Position reserved_start_position_{};
  double reserved_start_yaw_rad_{0.0};
  Position target_position_{};
  std::optional<Position> look_at_position_enu_;
  std::optional<double> target_yaw_rad_;
  std::chrono::steady_clock::time_point look_at_setpoint_updated_at_{};
  bool goal_active_{false};
  bool landing_command_started_{false};
  bool stream_requested_{false};
  bool stream_mode_established_{false};
  bool stream_seen_armed_{false};
  std::mutex control_mutex_;
  std::mutex worker_mutex_;
  std::condition_variable worker_condition_;
  std::deque<std::function<void()>> worker_jobs_;
  std::atomic<bool> worker_stopping_{false};
  std::thread worker_thread_;

  rclcpp::Publisher<swarm_interfaces::msg::VehicleState>::SharedPtr state_publisher_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr state_timer_;
  rclcpp_action::Server<Takeoff>::SharedPtr takeoff_server_;
  rclcpp_action::Server<NavigateTo>::SharedPtr navigation_server_;
  rclcpp_action::Server<FollowTrajectory>::SharedPtr follow_trajectory_server_;
  rclcpp_action::Server<OrbitPoint>::SharedPtr orbit_server_;
  rclcpp_action::Server<HoldGeographic>::SharedPtr hold_server_;
  rclcpp_action::Server<Land>::SharedPtr land_server_;
};

}  // namespace vehicle_control
