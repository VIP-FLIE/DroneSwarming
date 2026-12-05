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
using Land = swarm_interfaces::action::Land;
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
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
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
      rclcpp_action::create_client<ActionT>(peer_, "mission_execution/" + operation);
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

TEST_F(CommandAuthority, ExplicitLandingWithoutGeographicAuthorityUsesInternalAction)
{
  set_airborne();
  const rclcpp_action::Client<Land>::SharedPtr land_client = client<Land>("land");
  const rclcpp_action::ClientGoalHandle<Land>::SharedPtr landing =
    send<Land>(land_client, Land::Goal());
  ASSERT_NE(landing, nullptr);
  ASSERT_TRUE(wait_until([this]() {return land_->count() == 1U;}));
  EXPECT_FALSE(land_->goal()->get_goal()->use_geographic_target);
  EXPECT_EQ(send<Land>(land_client, Land::Goal()), nullptr);
  land_->succeed();
  const std::shared_future<rclcpp_action::ClientGoalHandle<Land>::WrappedResult> result =
    land_client->async_get_result(landing);
  ASSERT_EQ(result.wait_for(test_timeout), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(result.get().result->success);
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

TEST_F(CommandAuthority, LateGeographicChildIsCanceledBeforeLanding)
{
  const PlanFlight::Response plan = geographic_plan();
  serve_plan(plan);
  set_geographic_state(landing_pad(), false);
  navigation_->response_delay = std::chrono::milliseconds(800);
  const rclcpp_action::Client<FlightPlan>::SharedPtr mission_client =
    client<FlightPlan>("execute_flight_plan");
  const rclcpp_action::ClientGoalHandle<FlightPlan>::SharedPtr route =
    send<FlightPlan>(mission_client, geographic_goal());
  ASSERT_NE(route, nullptr);
  ASSERT_TRUE(wait_until([this]() {return takeoff_->count() == 1U;}));
  takeoff_->succeed_geographic(
    set_geographic_state(swarm_geometry::from_message(plan.steps[0].target), true));
  ASSERT_TRUE(wait_until([this]() {return navigation_->cancellations.load() == 1U;}));
  EXPECT_EQ(land_->count(), 0U);
  navigation_->finish_canceled();
  ASSERT_TRUE(wait_until([this]() {return land_->count() == 1U;}));
  EXPECT_TRUE(land_->goal()->get_goal()->use_geographic_target);
  land_->succeed_geographic(set_geographic_state(landing_pad(), false));
  const std::shared_future<rclcpp_action::ClientGoalHandle<FlightPlan>::WrappedResult> result =
    mission_client->async_get_result(route);
  ASSERT_EQ(result.wait_for(test_timeout), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.get().result->completed_steps, 1U);
  EXPECT_EQ(result.get().result->recovery_code, FlightPlan::Result::RECOVERY_LANDED);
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
