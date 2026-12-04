// Copyright 2026 DroneSwarming maintainers.
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include <gtest/gtest.h>

#include "mission_execution/geographic_plan.hpp"
#include "mission_execution/mission_execution_node.hpp"

namespace mission_execution
{
namespace
{

using Takeoff = swarm_interfaces::action::Takeoff;
using NavigateTo = swarm_interfaces::action::NavigateTo;
using FollowTrajectory = swarm_interfaces::action::FollowTrajectory;
using OrbitPoint = swarm_interfaces::action::OrbitPoint;
using Land = swarm_interfaces::action::Land;
using Mission = swarm_interfaces::action::ExecuteWaypointMission;
using FlightPlan = swarm_interfaces::action::ExecuteFlightPlan;
using HoldGeographic = swarm_interfaces::action::HoldGeographic;
using PlanFlight = swarm_interfaces::srv::PlanFlight;
using Step = swarm_interfaces::msg::GeographicStep;
using State = swarm_interfaces::msg::VehicleState;
constexpr std::chrono::seconds test_timeout(3);

/// Polls observable ROS state without blocking executor callbacks.
bool wait_until(const std::function<bool()> & predicate)
{
  const std::chrono::steady_clock::time_point deadline =
    std::chrono::steady_clock::now() + test_timeout;
  while (!predicate() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return predicate();
}

/// Leaves each child running until the test supplies its terminal result.
template<typename ActionT>
class ControlledAction
{
public:
  using Handle = rclcpp_action::ServerGoalHandle<ActionT>;

  ControlledAction(const std::shared_ptr<rclcpp::Node> & node, const std::string & name)
  {
    server = rclcpp_action::create_server<ActionT>(
      node, "vehicle_control/" + name,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const typename ActionT::Goal>) {
        std::this_thread::sleep_for(response_delay);
        return should_reject ? rclcpp_action::GoalResponse::REJECT :
               rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const std::shared_ptr<Handle>) {
        ++cancellations;
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<Handle> handle) {
        std::lock_guard<std::mutex> lock(mutex_);
        handles_.push_back(handle);
      });
  }

  std::shared_ptr<Handle> goal(const std::size_t index = 0)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return index < handles_.size() ? handles_[index] : nullptr;
  }

  std::size_t count()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return handles_.size();
  }

  void succeed(const std::size_t index = 0)
  {
    std::shared_ptr<typename ActionT::Result> result = std::make_shared<typename ActionT::Result>();
    result->success = true;
    result->message = "Child completed";
    goal(index)->succeed(result);
  }

  void succeed_geographic(const State & state, const std::size_t index = 0)
  {
    std::shared_ptr<typename ActionT::Result> result = std::make_shared<typename ActionT::Result>();
    result->success = true;
    result->message = "Geographic child completed";
    result->geographic_completion_valid = true;
    result->final_state = state;
    if constexpr (std::is_same_v<ActionT, Land>) {
      result->landed = state.landed;
    }
    goal(index)->succeed(result);
  }

  void finish_canceled(const std::size_t index = 0)
  {
    goal(index)->canceled(std::make_shared<typename ActionT::Result>());
  }

  typename rclcpp_action::Server<ActionT>::SharedPtr server;
  std::atomic<unsigned int> cancellations{0};
  bool should_reject{false};
  std::chrono::milliseconds response_delay{0};

private:
  std::mutex mutex_;
  std::vector<std::shared_ptr<Handle>> handles_;
};

class CommandAuthority : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    static unsigned int test_number = 0;
    const std::string test_namespace = "/command_test_" + std::to_string(++test_number);
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=" + test_namespace});
    options.parameter_overrides({
      rclcpp::Parameter("vehicle_id", std::string("uav_1")),
      rclcpp::Parameter("telemetry_timeout_sec", 0.3),
      rclcpp::Parameter("starting_position_timeout_sec", 0.5),
      rclcpp::Parameter("action_server_timeout_sec", 0.5)});
    mission_ = std::make_shared<MissionExecutionNode>(options);
    peer_ = std::make_shared<rclcpp::Node>("command_test_peer", test_namespace);
    takeoff_ = std::make_unique<ControlledAction<Takeoff>>(peer_, "takeoff");
    navigation_ = std::make_unique<ControlledAction<NavigateTo>>(peer_, "navigate_to");
    trajectory_ = std::make_unique<ControlledAction<FollowTrajectory>>(peer_, "follow_trajectory");
    orbit_ = std::make_unique<ControlledAction<OrbitPoint>>(peer_, "orbit_point");
    land_ = std::make_unique<ControlledAction<Land>>(peer_, "land");
    hold_ = std::make_unique<ControlledAction<HoldGeographic>>(peer_, "hold_geographic");
    planner_ = peer_->create_service<PlanFlight>(
      "mission_planner/plan_flight",
      [this](const std::shared_ptr<PlanFlight::Request> request,
      const std::shared_ptr<PlanFlight::Response> response) {
        ++planner_requests_;
        std::this_thread::sleep_for(std::chrono::milliseconds(planner_delay_ms_.load()));
        std::lock_guard<std::mutex> lock(planner_mutex_);
        *response = planned_;
        EXPECT_EQ(request->vehicle_id, "uav_1");
        EXPECT_EQ(request->site_profile, "vip_windy_solo_v1");
      });
    publisher_ = peer_->create_publisher<swarm_interfaces::msg::VehicleState>("vehicle_state", 10);
    state_.header.frame_id = "local_enu";
    state_.position_valid = true;
    state_.yaw_valid = true;
    state_.landed = true;
    timer_ = peer_->create_wall_timer(std::chrono::milliseconds(20), [this]() {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (state_.source_epoch != 0U) {
        state_.source_sample_time_usec += 20000U;
      }
      publisher_->publish(state_);
    });
    executor_.add_node(mission_);
    executor_.add_node(peer_);
    spin_thread_ = std::thread([this]() {executor_.spin();});
    ASSERT_TRUE(wait_until([this]() {return publisher_->get_subscription_count() == 1U;}));
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
  }

  void TearDown() override
  {
    executor_.cancel();
    spin_thread_.join();
    executor_.remove_node(mission_);
    executor_.remove_node(peer_);
    mission_.reset();
  }

  void set_airborne()
  {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      state_.armed = true;
      state_.landed = false;
      state_.offboard = true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
  }

  template<typename ActionT>
  typename rclcpp_action::Client<ActionT>::SharedPtr client(const std::string & operation)
  {
    typename rclcpp_action::Client<ActionT>::SharedPtr action_client =
      rclcpp_action::create_client<ActionT>(peer_, operation == "execute_waypoint_mission" ?
      operation : "mission_execution/" + operation);
    EXPECT_TRUE(action_client->wait_for_action_server(test_timeout));
    retained_clients_.push_back(action_client);
    return action_client;
  }

  template<typename ActionT>
  typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr send(
    const typename rclcpp_action::Client<ActionT>::SharedPtr & action_client,
    const typename ActionT::Goal & goal)
  {
    std::shared_future<typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr> response =
      action_client->async_send_goal(goal);
    EXPECT_EQ(response.wait_for(test_timeout), std::future_status::ready);
    return response.get();
  }

  NavigateTo::Goal navigation_goal()
  {
    NavigateTo::Goal goal;
    goal.frame_id = "local_enu";
    goal.target_position.x = 5.0;
    goal.timeout_sec = 20.0F;
    return goal;
  }

  OrbitPoint::Goal orbit_goal()
  {
    OrbitPoint::Goal goal;
    goal.frame_id = "local_enu";
    goal.radius_m = 3.0F;
    goal.tangential_speed_mps = 1.0F;
    goal.revolutions = 1.0F;
    goal.timeout_sec = 30.0F;
    return goal;
  }

  Mission::Goal mission_goal()
  {
    Mission::Goal goal;
    goal.takeoff_altitude_m = 3.0F;
    geometry_msgs::msg::Point offset;
    offset.x = 3.0;
    offset.z = 3.0;
    goal.waypoint_offsets.push_back(offset);
    offset.y = 3.0;
    goal.waypoint_offsets.push_back(offset);
    return goal;
  }

  State set_geographic_state(
    const swarm_geometry::GlobalPosition & position, const bool is_airborne,
    const double east_speed_mps = 0.0)
  {
    const swarm_geometry::GlobalPosition pad = landing_pad();
    const std::optional<swarm_geometry::Position> local = swarm_geometry::global_to_enu(position, pad);
    EXPECT_TRUE(local.has_value());
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      state_.vehicle_id = "uav_1";
      state_.source_epoch = 1;
      state_.local_frame_revision = 1;
      state_.velocity_valid = true;
      state_.velocity.x = east_speed_mps;
      state_.global_position_valid = true;
      state_.global_reference_valid = true;
      state_.global_position = swarm_geometry::to_message(position);
      state_.reference_latitude_deg = pad.latitude_deg;
      state_.reference_longitude_deg = pad.longitude_deg;
      state_.reference_altitude_amsl_m = pad.altitude_amsl_m;
      state_.position.x = (*local)[0];
      state_.position.y = (*local)[1];
      state_.position.z = (*local)[2];
      state_.armed = is_airborne;
      state_.offboard = is_airborne;
      state_.landed = !is_airborne;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(65));
    std::lock_guard<std::mutex> lock(state_mutex_);
    return state_;
  }

  PlanFlight::Response geographic_plan()
  {
    PlanFlight::Response response;
    response.success = true;
    response.mission_id = "solo_test";
    response.vehicle_id = "uav_1";
    response.site_profile = "vip_windy_solo_v1";
    // SHA-256 of the exact payload sent by geographic_goal().
    response.plan_sha256 = "44136fa355b3678a1146ad16f7e8649e94fb4fc21fe77e8310c060f61caaff8a";
    response.mission_timeout_sec = 100.0;
    const swarm_geometry::GlobalPosition pad = landing_pad();
    const swarm_geometry::GlobalPosition cruise{pad.latitude_deg, pad.longitude_deg, 3.0};
    const swarm_geometry::GlobalPosition north{pad.latitude_deg + 0.00006, pad.longitude_deg, 3.0};
    const std::function<void(
      std::uint8_t, const std::string &, const swarm_geometry::GlobalPosition &, double, double)> add =
      [&response](
      const std::uint8_t action, const std::string & id, const swarm_geometry::GlobalPosition & target,
      const double timeout_sec, const double duration_sec) {
        Step step;
        step.sequence = static_cast<std::uint32_t>(response.steps.size() + 1U);
        step.feature_id = id;
        step.action = action;
        step.target = swarm_geometry::to_message(target);
        step.timeout_sec = timeout_sec;
        step.hold_duration_sec = duration_sec;
        response.steps.push_back(step);
      };
    add(Step::TAKEOFF, "takeoff", cruise, 20.0, 0.0);
    add(Step::GOTO, "outbound", north, 15.0, 0.0);
    add(Step::HOLD, "hold", north, 5.0, 0.1);
    add(Step::GOTO, "return", cruise, 15.0, 0.0);
    add(Step::LAND, "land", pad, 20.0, 0.0);
    return response;
  }

  void serve_plan(const PlanFlight::Response & response)
  {
    std::lock_guard<std::mutex> lock(planner_mutex_);
    planned_ = response;
  }

  FlightPlan::Goal geographic_goal()
  {
    FlightPlan::Goal goal;
    goal.plan_json = "{}";
    return goal;
  }

  std::shared_ptr<MissionExecutionNode> mission_;
  std::shared_ptr<rclcpp::Node> peer_;
  rclcpp::executors::MultiThreadedExecutor executor_{rclcpp::ExecutorOptions(), 3};
  std::thread spin_thread_;
  std::unique_ptr<ControlledAction<Takeoff>> takeoff_;
  std::unique_ptr<ControlledAction<NavigateTo>> navigation_;
  std::unique_ptr<ControlledAction<FollowTrajectory>> trajectory_;
  std::unique_ptr<ControlledAction<OrbitPoint>> orbit_;
  std::unique_ptr<ControlledAction<Land>> land_;
  std::unique_ptr<ControlledAction<HoldGeographic>> hold_;
  std::vector<std::shared_ptr<rclcpp::Waitable>> retained_clients_;
  rclcpp::Service<PlanFlight>::SharedPtr planner_;
  PlanFlight::Response planned_;
  std::mutex planner_mutex_;
  std::atomic<unsigned int> planner_requests_{0};
  std::atomic<int> planner_delay_ms_{0};
  rclcpp::Publisher<swarm_interfaces::msg::VehicleState>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::mutex state_mutex_;
  swarm_interfaces::msg::VehicleState state_;
};

TEST_F(CommandAuthority, TakeoffAndLandingUseInternalActions)
{
  const rclcpp_action::Client<Takeoff>::SharedPtr takeoff_client = client<Takeoff>("takeoff");
  Takeoff::Goal goal;
  goal.altitude_m = 3.0F;
  const rclcpp_action::ClientGoalHandle<Takeoff>::SharedPtr handle = send<Takeoff>(takeoff_client, goal);
  ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(wait_until([this]() {return takeoff_->count() == 1U;}));
  EXPECT_FLOAT_EQ(takeoff_->goal()->get_goal()->altitude_m, 3.0F);
  takeoff_->succeed();
  EXPECT_EQ(takeoff_client->async_get_result(handle).get().code, rclcpp_action::ResultCode::SUCCEEDED);
  const rclcpp_action::Client<Land>::SharedPtr land_client = client<Land>("land");
  const rclcpp_action::ClientGoalHandle<Land>::SharedPtr landing = send<Land>(land_client, Land::Goal());
  ASSERT_NE(landing, nullptr);
  ASSERT_TRUE(wait_until([this]() {return land_->count() == 1U;}));
  EXPECT_TRUE(land_client->async_cancel_goal(landing).get()->goals_canceling.empty());
  std::shared_ptr<Land::Result> landed = std::make_shared<Land::Result>();
  landed->success = true;
  landed->landed = true;
  land_->goal()->succeed(landed);
  EXPECT_TRUE(land_client->async_get_result(landing).get().result->landed);
}

TEST_F(CommandAuthority, TrajectoryPreservesFeedbackAndFailureMeasurements)
{
  set_airborne();
  const rclcpp_action::Client<FollowTrajectory>::SharedPtr action_client =
    client<FollowTrajectory>("follow_trajectory");
  FollowTrajectory::Goal goal;
  goal.points.resize(2);
  goal.points[1].time_from_start_sec = 2.0F;
  goal.points[1].position.x = 1.0;
  const std::shared_ptr<std::atomic<bool>> received_feedback =
    std::make_shared<std::atomic<bool>>(false);
  rclcpp_action::Client<FollowTrajectory>::SendGoalOptions options;
  options.feedback_callback = [received_feedback](
    rclcpp_action::ClientGoalHandle<FollowTrajectory>::SharedPtr,
    const std::shared_ptr<const FollowTrajectory::Feedback> feedback) {
      received_feedback->store(feedback->elapsed_sec == 1.0F && feedback->distance_to_target_m == 0.25F);
    };
  const rclcpp_action::ClientGoalHandle<FollowTrajectory>::SharedPtr handle =
    action_client->async_send_goal(goal, options).get();
  ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(wait_until([this]() {return trajectory_->count() == 1U;}));
  EXPECT_EQ(trajectory_->goal()->get_goal()->points.size(), 2U);
  std::shared_ptr<FollowTrajectory::Feedback> feedback = std::make_shared<FollowTrajectory::Feedback>();
  feedback->elapsed_sec = 1.0F;
  feedback->distance_to_target_m = 0.25F;
  ASSERT_TRUE(wait_until([this, &received_feedback, &feedback]() {
      if (!received_feedback->load()) {
        trajectory_->goal()->publish_feedback(feedback);
      }
      return received_feedback->load();
    }));
  std::shared_ptr<FollowTrajectory::Result> result = std::make_shared<FollowTrajectory::Result>();
  result->message = "Tracking failed";
  result->final_distance_m = 2.5F;
  result->final_yaw_error_rad = 0.4F;
  trajectory_->goal()->abort(result);
  const rclcpp_action::ClientGoalHandle<FollowTrajectory>::WrappedResult outcome =
    action_client->async_get_result(handle).get();
  EXPECT_EQ(outcome.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_FALSE(outcome.result->success);
  EXPECT_EQ(outcome.result->message, "Tracking failed");
  EXPECT_FLOAT_EQ(outcome.result->final_distance_m, 2.5F);
  EXPECT_FLOAT_EQ(outcome.result->final_yaw_error_rad, 0.4F);
}

TEST_F(CommandAuthority, NavigationCancellationWaitsForChildAndRejectsConflicts)
{
  set_airborne();
  const rclcpp_action::Client<NavigateTo>::SharedPtr action_client = client<NavigateTo>("navigate_to");
  const rclcpp_action::ClientGoalHandle<NavigateTo>::SharedPtr handle =
    send<NavigateTo>(action_client, navigation_goal());
  ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(wait_until([this]() {return navigation_->count() == 1U;}));
  const rclcpp_action::Client<Mission>::SharedPtr mission_client = client<Mission>("execute_waypoint_mission");
  EXPECT_EQ(send<Mission>(mission_client, mission_goal()), nullptr);
  EXPECT_EQ(send<NavigateTo>(action_client, navigation_goal()), nullptr);
  EXPECT_FALSE(action_client->async_cancel_goal(handle).get()->goals_canceling.empty());
  ASSERT_TRUE(wait_until([this]() {return navigation_->cancellations.load() == 1U;}));
  std::shared_future<rclcpp_action::ClientGoalHandle<NavigateTo>::WrappedResult> outcome =
    action_client->async_get_result(handle);
  EXPECT_EQ(outcome.wait_for(std::chrono::milliseconds(150)), std::future_status::timeout);
  navigation_->finish_canceled();
  ASSERT_EQ(outcome.wait_for(test_timeout), std::future_status::ready);
  EXPECT_EQ(outcome.get().code, rclcpp_action::ResultCode::CANCELED);
}

TEST_F(CommandAuthority, OrbitCancellationPreservesProgress)
{
  set_airborne();
  const rclcpp_action::Client<OrbitPoint>::SharedPtr action_client = client<OrbitPoint>("orbit_point");
  const rclcpp_action::ClientGoalHandle<OrbitPoint>::SharedPtr handle =
    send<OrbitPoint>(action_client, orbit_goal());
  ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(wait_until([this]() {return orbit_->count() == 1U;}));
  action_client->async_cancel_goal(handle).get();
  ASSERT_TRUE(wait_until([this]() {return orbit_->cancellations.load() == 1U;}));
  std::shared_ptr<OrbitPoint::Result> result = std::make_shared<OrbitPoint::Result>();
  result->completed_revolutions = 0.25F;
  orbit_->goal()->canceled(result);
  const rclcpp_action::ClientGoalHandle<OrbitPoint>::WrappedResult outcome =
    action_client->async_get_result(handle).get();
  EXPECT_EQ(outcome.code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_FLOAT_EQ(outcome.result->completed_revolutions, 0.25F);
}

TEST_F(CommandAuthority, ExplicitLandingInterruptsNavigationAfterChildTerminates)
{
  set_airborne();
  const rclcpp_action::Client<NavigateTo>::SharedPtr action_client = client<NavigateTo>("navigate_to");
  const rclcpp_action::ClientGoalHandle<NavigateTo>::SharedPtr handle =
    send<NavigateTo>(action_client, navigation_goal());
  ASSERT_TRUE(wait_until([this]() {return navigation_->count() == 1U;}));
  const rclcpp_action::Client<Land>::SharedPtr land_client = client<Land>("land");
  Land::Goal invalid_landing;
  invalid_landing.timeout_sec = std::numeric_limits<float>::quiet_NaN();
  EXPECT_EQ(send<Land>(land_client, invalid_landing), nullptr);
  EXPECT_EQ(navigation_->cancellations.load(), 0U);
  const rclcpp_action::ClientGoalHandle<Land>::SharedPtr landing = send<Land>(land_client, Land::Goal());
  ASSERT_NE(landing, nullptr);
  ASSERT_TRUE(wait_until([this]() {return navigation_->cancellations.load() == 1U;}));
  EXPECT_EQ(land_->count(), 0U);
  navigation_->finish_canceled();
  ASSERT_TRUE(wait_until([this]() {return land_->count() == 1U;}));
  EXPECT_EQ(action_client->async_get_result(handle).get().code, rclcpp_action::ResultCode::ABORTED);
  land_->succeed();
  EXPECT_TRUE(land_client->async_get_result(landing).get().result->success);
}

TEST_F(CommandAuthority, StaleAndNonfiniteStateCannotDispatch)
{
  const rclcpp_action::Client<Takeoff>::SharedPtr action_client = client<Takeoff>("takeoff");
  timer_->cancel();
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  Takeoff::Goal goal;
  goal.altitude_m = 3.0F;
  const rclcpp_action::ClientGoalHandle<Takeoff>::SharedPtr stale = send<Takeoff>(action_client, goal);
  ASSERT_NE(stale, nullptr);
  EXPECT_EQ(action_client->async_get_result(stale).get().code, rclcpp_action::ResultCode::ABORTED);
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.position.x = std::numeric_limits<double>::infinity();
  }
  timer_->reset();
  std::this_thread::sleep_for(std::chrono::milliseconds(60));
  const rclcpp_action::ClientGoalHandle<Takeoff>::SharedPtr invalid = send<Takeoff>(action_client, goal);
  ASSERT_NE(invalid, nullptr);
  EXPECT_EQ(action_client->async_get_result(invalid).get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(takeoff_->count(), 0U);
  const rclcpp_action::Client<NavigateTo>::SharedPtr navigation_client = client<NavigateTo>("navigate_to");
  const rclcpp_action::ClientGoalHandle<NavigateTo>::SharedPtr navigation =
    send<NavigateTo>(navigation_client, navigation_goal());
  ASSERT_NE(navigation, nullptr);
  const rclcpp_action::ClientGoalHandle<NavigateTo>::WrappedResult navigation_result =
    navigation_client->async_get_result(navigation).get();
  EXPECT_EQ(navigation_result.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_TRUE(std::isnan(navigation_result.result->final_distance_m));
  EXPECT_TRUE(std::isnan(navigation_result.result->final_yaw_error_rad));
}

TEST_F(CommandAuthority, UnavailableAndRejectedChildServersReturnFailure)
{
  takeoff_->server.reset();
  const rclcpp_action::Client<Takeoff>::SharedPtr action_client = client<Takeoff>("takeoff");
  Takeoff::Goal goal;
  goal.altitude_m = 3.0F;
  const rclcpp_action::ClientGoalHandle<Takeoff>::SharedPtr handle = send<Takeoff>(action_client, goal);
  ASSERT_NE(handle, nullptr);
  const rclcpp_action::ClientGoalHandle<Takeoff>::WrappedResult outcome =
    action_client->async_get_result(handle).get();
  EXPECT_EQ(outcome.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_NE(outcome.result->message.find("unavailable"), std::string::npos);
  set_airborne();
  orbit_->should_reject = true;
  const rclcpp_action::Client<OrbitPoint>::SharedPtr orbit_client = client<OrbitPoint>("orbit_point");
  const rclcpp_action::ClientGoalHandle<OrbitPoint>::SharedPtr rejected =
    send<OrbitPoint>(orbit_client, orbit_goal());
  ASSERT_NE(rejected, nullptr);
  EXPECT_EQ(orbit_client->async_get_result(rejected).get().code, rclcpp_action::ResultCode::ABORTED);
}

TEST_F(CommandAuthority, MissionOffsetsUseOneOriginAndCompleteOptionalLanding)
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.position.x = 10.0;
    state_.position.y = 20.0;
    state_.position.z = 1.0;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(60));
  const rclcpp_action::Client<Mission>::SharedPtr action_client = client<Mission>("execute_waypoint_mission");
  Mission::Goal goal = mission_goal();
  goal.land_after_waypoints = true;
  const rclcpp_action::ClientGoalHandle<Mission>::SharedPtr handle = send<Mission>(action_client, goal);
  ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(wait_until([this]() {return takeoff_->count() == 1U;}));
  set_airborne();
  takeoff_->succeed();
  ASSERT_TRUE(wait_until([this]() {return navigation_->count() == 1U;}));
  EXPECT_DOUBLE_EQ(navigation_->goal()->get_goal()->target_position.x, 13.0);
  EXPECT_DOUBLE_EQ(navigation_->goal()->get_goal()->target_position.z, 4.0);
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.position.x = 13.0;
    state_.position.z = 4.0;
  }
  navigation_->succeed();
  ASSERT_TRUE(wait_until([this]() {return navigation_->count() == 2U;}));
  EXPECT_DOUBLE_EQ(navigation_->goal(1)->get_goal()->target_position.x, 13.0);
  EXPECT_DOUBLE_EQ(navigation_->goal(1)->get_goal()->target_position.y, 23.0);
  navigation_->succeed(1);
  ASSERT_TRUE(wait_until([this]() {return land_->count() == 1U;}));
  land_->succeed();
  const rclcpp_action::ClientGoalHandle<Mission>::WrappedResult outcome =
    action_client->async_get_result(handle).get();
  EXPECT_EQ(outcome.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(outcome.result->completed_waypoints, 2U);
}

TEST_F(CommandAuthority, ExplicitLandingPreemptsWaypointMission)
{
  const rclcpp_action::Client<Mission>::SharedPtr action_client = client<Mission>("execute_waypoint_mission");
  const rclcpp_action::ClientGoalHandle<Mission>::SharedPtr handle = send<Mission>(action_client, mission_goal());
  ASSERT_TRUE(wait_until([this]() {return takeoff_->count() == 1U;}));
  set_airborne();
  takeoff_->succeed();
  ASSERT_TRUE(wait_until([this]() {return navigation_->count() == 1U;}));
  const rclcpp_action::Client<Land>::SharedPtr land_client = client<Land>("land");
  const rclcpp_action::ClientGoalHandle<Land>::SharedPtr landing = send<Land>(land_client, Land::Goal());
  ASSERT_NE(landing, nullptr);
  ASSERT_TRUE(wait_until([this]() {return navigation_->cancellations.load() == 1U;}));
  navigation_->finish_canceled();
  ASSERT_TRUE(wait_until([this]() {return land_->count() == 1U;}));
  land_->succeed();
  const rclcpp_action::ClientGoalHandle<Mission>::WrappedResult outcome =
    action_client->async_get_result(handle).get();
  EXPECT_EQ(outcome.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(outcome.result->completed_waypoints, 0U);
  EXPECT_EQ(navigation_->count(), 1U);
  EXPECT_TRUE(land_client->async_get_result(landing).get().result->success);
}

TEST_F(CommandAuthority, LateAcceptanceIsCanceledAndBlocksOverlappingLanding)
{
  set_airborne();
  navigation_->response_delay = std::chrono::milliseconds(800);
  const rclcpp_action::Client<NavigateTo>::SharedPtr action_client = client<NavigateTo>("navigate_to");
  const rclcpp_action::ClientGoalHandle<NavigateTo>::SharedPtr handle =
    send<NavigateTo>(action_client, navigation_goal());
  ASSERT_NE(handle, nullptr);
  const rclcpp_action::ClientGoalHandle<NavigateTo>::WrappedResult outcome =
    action_client->async_get_result(handle).get();
  EXPECT_EQ(outcome.code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_TRUE(wait_until([this]() {return navigation_->cancellations.load() == 1U;}));
  const rclcpp_action::Client<Land>::SharedPtr land_client = client<Land>("land");
  const rclcpp_action::ClientGoalHandle<Land>::SharedPtr blocked = send<Land>(land_client, Land::Goal());
  ASSERT_NE(blocked, nullptr);
  EXPECT_EQ(land_client->async_get_result(blocked).get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(land_->count(), 0U);
  navigation_->finish_canceled();
  const rclcpp_action::ClientGoalHandle<Land>::SharedPtr landing = send<Land>(land_client, Land::Goal());
  ASSERT_NE(landing, nullptr);
  ASSERT_TRUE(wait_until([this]() {return land_->count() == 1U;}));
  land_->succeed();
  EXPECT_TRUE(land_client->async_get_result(landing).get().result->success);
}

TEST_F(CommandAuthority, MissionCancellationWaitsForNavigationTerminalResult)
{
  const rclcpp_action::Client<Mission>::SharedPtr action_client = client<Mission>("execute_waypoint_mission");
  const rclcpp_action::ClientGoalHandle<Mission>::SharedPtr handle = send<Mission>(action_client, mission_goal());
  ASSERT_TRUE(wait_until([this]() {return takeoff_->count() == 1U;}));
  set_airborne();
  takeoff_->succeed();
  ASSERT_TRUE(wait_until([this]() {return navigation_->count() == 1U;}));
  action_client->async_cancel_goal(handle).get();
  ASSERT_TRUE(wait_until([this]() {return navigation_->cancellations.load() == 1U;}));
  std::shared_future<rclcpp_action::ClientGoalHandle<Mission>::WrappedResult> outcome =
    action_client->async_get_result(handle);
  EXPECT_EQ(outcome.wait_for(std::chrono::milliseconds(150)), std::future_status::timeout);
  navigation_->finish_canceled();
  ASSERT_EQ(outcome.wait_for(test_timeout), std::future_status::ready);
  EXPECT_EQ(outcome.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(outcome.get().result->completed_waypoints, 0U);
  EXPECT_EQ(navigation_->count(), 1U);
  EXPECT_EQ(land_->count(), 0U);
}

TEST_F(CommandAuthority, MissionOrbitFailurePreservesWaypointCountAndSkipsLanding)
{
  const rclcpp_action::Client<Mission>::SharedPtr action_client = client<Mission>("execute_waypoint_mission");
  Mission::Goal goal = mission_goal();
  goal.waypoint_offsets.resize(1);
  goal.orbit_after_waypoints = true;
  goal.orbit_radius_m = 3.0F;
  goal.orbit_tangential_speed_mps = 1.0F;
  goal.orbit_revolutions = 1.0F;
  goal.orbit_timeout_sec = 30.0F;
  goal.land_after_waypoints = true;
  const rclcpp_action::ClientGoalHandle<Mission>::SharedPtr handle = send<Mission>(action_client, goal);
  ASSERT_TRUE(wait_until([this]() {return takeoff_->count() == 1U;}));
  set_airborne();
  takeoff_->succeed();
  ASSERT_TRUE(wait_until([this]() {return navigation_->count() == 1U;}));
  navigation_->succeed();
  ASSERT_TRUE(wait_until([this]() {return orbit_->count() == 1U;}));
  std::shared_ptr<OrbitPoint::Result> failure = std::make_shared<OrbitPoint::Result>();
  failure->message = "Orbit hold recovery failed";
  orbit_->goal()->abort(failure);
  const rclcpp_action::ClientGoalHandle<Mission>::WrappedResult outcome =
    action_client->async_get_result(handle).get();
  EXPECT_EQ(outcome.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(outcome.result->completed_waypoints, 1U);
  EXPECT_FALSE(outcome.result->orbit_completed);
  EXPECT_EQ(land_->count(), 0U);
}

TEST_F(CommandAuthority, MissionCannotAdvanceWithInvalidState)
{
  const rclcpp_action::Client<Mission>::SharedPtr action_client = client<Mission>("execute_waypoint_mission");
  const rclcpp_action::ClientGoalHandle<Mission>::SharedPtr handle = send<Mission>(action_client, mission_goal());
  ASSERT_TRUE(wait_until([this]() {return takeoff_->count() == 1U;}));
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.position_valid = false;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(60));
  takeoff_->succeed();
  const rclcpp_action::ClientGoalHandle<Mission>::WrappedResult outcome =
    action_client->async_get_result(handle).get();
  EXPECT_EQ(outcome.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(navigation_->count(), 0U);
}

TEST_F(CommandAuthority, UnconfirmedCancellationAbortsAndBlocksDispatch)
{
  set_airborne();
  const rclcpp_action::Client<NavigateTo>::SharedPtr action_client = client<NavigateTo>("navigate_to");
  const rclcpp_action::ClientGoalHandle<NavigateTo>::SharedPtr handle =
    send<NavigateTo>(action_client, navigation_goal());
  ASSERT_TRUE(wait_until([this]() {return navigation_->count() == 1U;}));
  action_client->async_cancel_goal(handle).get();
  ASSERT_TRUE(wait_until([this]() {return navigation_->cancellations.load() == 1U;}));
  std::shared_future<rclcpp_action::ClientGoalHandle<NavigateTo>::WrappedResult> outcome =
    action_client->async_get_result(handle);
  ASSERT_EQ(outcome.wait_for(std::chrono::seconds(18)), std::future_status::ready);
  EXPECT_EQ(outcome.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_NE(outcome.get().result->message.find("no confirmed terminal result"), std::string::npos);
  const rclcpp_action::Client<Land>::SharedPtr land_client = client<Land>("land");
  const rclcpp_action::ClientGoalHandle<Land>::SharedPtr landing = send<Land>(land_client, Land::Goal());
  ASSERT_NE(landing, nullptr);
  EXPECT_EQ(land_client->async_get_result(landing).get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(land_->count(), 0U);
  navigation_->finish_canceled();
}

TEST_F(CommandAuthority, FailedOrbitRecoveryAfterCancellationReturnsFailure)
{
  set_airborne();
  const rclcpp_action::Client<OrbitPoint>::SharedPtr action_client = client<OrbitPoint>("orbit_point");
  const rclcpp_action::ClientGoalHandle<OrbitPoint>::SharedPtr handle =
    send<OrbitPoint>(action_client, orbit_goal());
  ASSERT_TRUE(wait_until([this]() {return orbit_->count() == 1U;}));
  action_client->async_cancel_goal(handle).get();
  ASSERT_TRUE(wait_until([this]() {return orbit_->cancellations.load() == 1U;}));
  std::shared_ptr<OrbitPoint::Result> failure = std::make_shared<OrbitPoint::Result>();
  failure->message = "Offboard hold recovery failed";
  orbit_->goal()->abort(failure);
  const rclcpp_action::ClientGoalHandle<OrbitPoint>::WrappedResult outcome =
    action_client->async_get_result(handle).get();
  EXPECT_EQ(outcome.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_FALSE(outcome.result->success);
  EXPECT_EQ(outcome.result->message, failure->message);
}

TEST_F(CommandAuthority, GeographicMissionConfirmsOrderedStages)
{
  PlanFlight::Response plan = geographic_plan();
  plan.steps[2].hold_duration_sec = std::numeric_limits<double>::denorm_min();
  serve_plan(plan);
  set_geographic_state(landing_pad(), false);
  const rclcpp_action::Client<FlightPlan>::SharedPtr mission_client = client<FlightPlan>("execute_flight_plan");
  const rclcpp_action::ClientGoalHandle<FlightPlan>::SharedPtr handle =
    send<FlightPlan>(mission_client, geographic_goal());
  ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(wait_until([this]() {return takeoff_->count() == 1U;}));
  EXPECT_EQ(send<FlightPlan>(mission_client, geographic_goal()), nullptr);
  EXPECT_TRUE(takeoff_->goal()->get_goal()->use_geographic_target);
  EXPECT_EQ(navigation_->count(), 0U);
  takeoff_->succeed_geographic(set_geographic_state(swarm_geometry::from_message(plan.steps[0].target), true));

  ASSERT_TRUE(wait_until([this]() {return navigation_->count() == 1U;}));
  EXPECT_EQ(navigation_->goal()->get_goal()->geographic_target, plan.steps[1].target);
  EXPECT_EQ(hold_->count(), 0U);
  navigation_->succeed_geographic(
    set_geographic_state(swarm_geometry::from_message(plan.steps[1].target), true));

  ASSERT_TRUE(wait_until([this]() {return hold_->count() == 1U;}));
  EXPECT_GE(static_cast<double>(hold_->goal()->get_goal()->duration_sec), 1.0e-6);
  std::this_thread::sleep_for(std::chrono::milliseconds(120));
  hold_->succeed_geographic(set_geographic_state(swarm_geometry::from_message(plan.steps[2].target), true));

  ASSERT_TRUE(wait_until([this]() {return navigation_->count() == 2U;}));
  EXPECT_EQ(navigation_->goal(1)->get_goal()->geographic_target, plan.steps[3].target);
  EXPECT_EQ(land_->count(), 0U);
  navigation_->succeed_geographic(
    set_geographic_state(swarm_geometry::from_message(plan.steps[3].target), true), 1);

  ASSERT_TRUE(wait_until([this]() {return land_->count() == 1U;}));
  EXPECT_TRUE(land_->goal()->get_goal()->use_geographic_target);
  EXPECT_EQ(land_->goal()->get_goal()->geographic_target, plan.steps.back().target);
  land_->succeed_geographic(set_geographic_state(landing_pad(), false));
  const std::shared_future<rclcpp_action::ClientGoalHandle<FlightPlan>::WrappedResult> result =
    mission_client->async_get_result(handle);
  ASSERT_EQ(result.wait_for(test_timeout), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(result.get().result->completed_steps, 5U);
  EXPECT_EQ(result.get().result->completed_waypoints, 2U);
  EXPECT_EQ(result.get().result->run_id.size(), 32U);
  EXPECT_EQ(result.get().result->mission_id, "solo_test");
}

TEST_F(CommandAuthority, GeographicAdmissionRejectsEntireInvalidResponseBeforeTakeoff)
{
  set_geographic_state(landing_pad(), false);
  const rclcpp_action::Client<FlightPlan>::SharedPtr mission_client = client<FlightPlan>("execute_flight_plan");
  const std::vector<std::function<void(PlanFlight::Response &)>> invalidate{
    [](PlanFlight::Response & plan) {plan.vehicle_id = "unassigned";},
    [](PlanFlight::Response & plan) {plan.steps.back().target.altitude_amsl_m = 3.0;},
    [](PlanFlight::Response & plan) {plan.mission_timeout_sec = 25.0;},
    [](PlanFlight::Response & plan) {plan.plan_sha256[0] = '0';},
  };
  for (const std::function<void(PlanFlight::Response &)> & change : invalidate) {
    PlanFlight::Response plan = geographic_plan();
    change(plan);
    serve_plan(plan);
    const rclcpp_action::ClientGoalHandle<FlightPlan>::SharedPtr handle =
      send<FlightPlan>(mission_client, geographic_goal());
    ASSERT_NE(handle, nullptr);
    const std::shared_future<rclcpp_action::ClientGoalHandle<FlightPlan>::WrappedResult> result =
      mission_client->async_get_result(handle);
    ASSERT_EQ(result.wait_for(test_timeout), std::future_status::ready);
    EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(result.get().result->outcome_code, FlightPlan::Result::INVALID_PLANNER_RESPONSE);
    EXPECT_EQ(result.get().result->completed_steps, 0U);
    EXPECT_EQ(takeoff_->count(), 0U);
    EXPECT_EQ(land_->count(), 0U);
  }
}

TEST_F(CommandAuthority, GeographicDualRejectionWithAbsentTelemetryEmitsNothing)
{
  PlanFlight::Response rejection;
  rejection.validation_code = PlanFlight::Response::MULTI_VEHICLE_UNSUPPORTED;
  serve_plan(rejection);
  const rclcpp_action::Client<FlightPlan>::SharedPtr mission_client = client<FlightPlan>("execute_flight_plan");
  const rclcpp_action::ClientGoalHandle<FlightPlan>::SharedPtr handle =
    send<FlightPlan>(mission_client, geographic_goal());
  ASSERT_NE(handle, nullptr);
  const std::shared_future<rclcpp_action::ClientGoalHandle<FlightPlan>::WrappedResult> result =
    mission_client->async_get_result(handle);
  ASSERT_EQ(result.wait_for(test_timeout), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.get().result->validation_code, PlanFlight::Response::MULTI_VEHICLE_UNSUPPORTED);
  EXPECT_EQ(result.get().result->recovery_code, FlightPlan::Result::RECOVERY_NOT_REQUIRED);
  EXPECT_EQ(takeoff_->count(), 0U);
  EXPECT_EQ(land_->count(), 0U);
}

TEST_F(CommandAuthority, GeographicPlanExpiredReplyCannotDispatch)
{
  set_geographic_state(landing_pad(), false);
  serve_plan(geographic_plan());
  planner_delay_ms_.store(850);
  const rclcpp_action::Client<FlightPlan>::SharedPtr mission_client = client<FlightPlan>("execute_flight_plan");
  const rclcpp_action::ClientGoalHandle<FlightPlan>::SharedPtr handle =
    send<FlightPlan>(mission_client, geographic_goal());
  ASSERT_NE(handle, nullptr);
  const std::shared_future<rclcpp_action::ClientGoalHandle<FlightPlan>::WrappedResult> result =
    mission_client->async_get_result(handle);
  ASSERT_EQ(result.wait_for(test_timeout), std::future_status::ready);
  EXPECT_EQ(result.get().result->outcome_code, FlightPlan::Result::PLANNER_UNAVAILABLE);
  ASSERT_EQ(planner_requests_.load(), 1U);
  std::this_thread::sleep_for(std::chrono::milliseconds(900));
  EXPECT_EQ(takeoff_->count(), 0U);
}

TEST_F(CommandAuthority, GeographicPriorityLandingDrainsNavigationAndUsesPadGuard)
{
  const PlanFlight::Response plan = geographic_plan();
  serve_plan(plan);
  set_geographic_state(landing_pad(), false);
  const rclcpp_action::Client<FlightPlan>::SharedPtr mission_client = client<FlightPlan>("execute_flight_plan");
  const rclcpp_action::ClientGoalHandle<FlightPlan>::SharedPtr route =
    send<FlightPlan>(mission_client, geographic_goal());
  ASSERT_NE(route, nullptr);
  ASSERT_TRUE(wait_until([this]() {return takeoff_->count() == 1U;}));
  takeoff_->succeed_geographic(set_geographic_state(swarm_geometry::from_message(plan.steps[0].target), true));
  ASSERT_TRUE(wait_until([this]() {return navigation_->count() == 1U;}));

  const swarm_geometry::GlobalPosition approach = swarm_geometry::from_message(plan.steps[0].target);
  set_geographic_state(approach, true, 0.8);
  const rclcpp_action::Client<Land>::SharedPtr land_client = client<Land>("land");
  const rclcpp_action::ClientGoalHandle<Land>::SharedPtr landing = send<Land>(land_client, Land::Goal());
  ASSERT_NE(landing, nullptr);
  ASSERT_TRUE(wait_until([this]() {return navigation_->cancellations.load() == 1U;}));
  EXPECT_EQ(land_->count(), 0U);
  navigation_->finish_canceled();
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  EXPECT_EQ(land_->count(), 0U);
  set_geographic_state(approach, true);
  ASSERT_TRUE(wait_until([this]() {return land_->count() == 1U;}));
  EXPECT_TRUE(land_->goal()->get_goal()->use_geographic_target);
  land_->succeed_geographic(set_geographic_state(landing_pad(), false));

  const std::shared_future<rclcpp_action::ClientGoalHandle<FlightPlan>::WrappedResult> route_result =
    mission_client->async_get_result(route);
  ASSERT_EQ(route_result.wait_for(test_timeout), std::future_status::ready);
  EXPECT_EQ(route_result.get().result->outcome_code, FlightPlan::Result::CANCELED);
  EXPECT_EQ(route_result.get().result->completed_steps, 1U);
  EXPECT_EQ(route_result.get().result->recovery_code, FlightPlan::Result::RECOVERY_LANDED);
  const std::shared_future<rclcpp_action::ClientGoalHandle<Land>::WrappedResult> landing_result =
    land_client->async_get_result(landing);
  ASSERT_EQ(landing_result.wait_for(test_timeout), std::future_status::ready);
  EXPECT_TRUE(landing_result.get().result->landed);
  EXPECT_EQ(land_->count(), 1U);
  EXPECT_EQ(hold_->count(), 0U);
}

TEST_F(CommandAuthority, GeographicCancellationOutsidePadPreservesUnconfirmedAuthority)
{
  const PlanFlight::Response plan = geographic_plan();
  serve_plan(plan);
  set_geographic_state(landing_pad(), false);
  const rclcpp_action::Client<FlightPlan>::SharedPtr mission_client = client<FlightPlan>("execute_flight_plan");
  const rclcpp_action::ClientGoalHandle<FlightPlan>::SharedPtr route =
    send<FlightPlan>(mission_client, geographic_goal());
  ASSERT_NE(route, nullptr);
  ASSERT_TRUE(wait_until([this]() {return takeoff_->count() == 1U;}));
  takeoff_->succeed_geographic(set_geographic_state(swarm_geometry::from_message(plan.steps[0].target), true));
  ASSERT_TRUE(wait_until([this]() {return navigation_->count() == 1U;}));
  set_geographic_state(swarm_geometry::from_message(plan.steps[1].target), true);
  mission_client->async_cancel_goal(route).get();
  ASSERT_TRUE(wait_until([this]() {return navigation_->cancellations.load() == 1U;}));
  EXPECT_EQ(land_->count(), 0U);
  navigation_->finish_canceled();
  const std::shared_future<rclcpp_action::ClientGoalHandle<FlightPlan>::WrappedResult> result =
    mission_client->async_get_result(route);
  ASSERT_EQ(result.wait_for(test_timeout), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(result.get().result->completed_steps, 1U);
  EXPECT_EQ(result.get().result->recovery_code, FlightPlan::Result::RECOVERY_UNCONFIRMED);
  EXPECT_EQ(land_->count(), 0U);
  EXPECT_EQ(send<FlightPlan>(mission_client, geographic_goal()), nullptr);
}

TEST_F(CommandAuthority, GeographicStaleChildSuccessCannotCreditTheWaypoint)
{
  const PlanFlight::Response plan = geographic_plan();
  serve_plan(plan);
  set_geographic_state(landing_pad(), false);
  const rclcpp_action::Client<FlightPlan>::SharedPtr mission_client = client<FlightPlan>("execute_flight_plan");
  const rclcpp_action::ClientGoalHandle<FlightPlan>::SharedPtr route =
    send<FlightPlan>(mission_client, geographic_goal());
  ASSERT_NE(route, nullptr);
  ASSERT_TRUE(wait_until([this]() {return takeoff_->count() == 1U;}));
  const State takeoff_state = set_geographic_state(swarm_geometry::from_message(plan.steps[0].target), true);
  takeoff_->succeed_geographic(takeoff_state);
  ASSERT_TRUE(wait_until([this]() {return navigation_->count() == 1U;}));
  State arrival = set_geographic_state(swarm_geometry::from_message(plan.steps[1].target), true);
  arrival.source_sample_time_usec = takeoff_state.source_sample_time_usec;
  navigation_->succeed_geographic(arrival);

  const std::shared_future<rclcpp_action::ClientGoalHandle<FlightPlan>::WrappedResult> result =
    mission_client->async_get_result(route);
  ASSERT_EQ(result.wait_for(test_timeout), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.get().result->outcome_code, FlightPlan::Result::CHILD_FAILED);
  EXPECT_EQ(result.get().result->failed_step_id, plan.steps[1].feature_id);
  EXPECT_EQ(result.get().result->completed_steps, 1U);
  EXPECT_EQ(hold_->count(), 0U);
  EXPECT_EQ(land_->count(), 0U);
}

}  // namespace
}  // namespace mission_execution
