// Copyright 2026 DroneSwarming maintainers.
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/srv/vehicle_command.hpp>
#include <rclcpp/rclcpp.hpp>

#include "vehicle_control/command_transition.hpp"
#include "vehicle_control/controller_identity.hpp"
#include "vehicle_control/px4_adapter.hpp"
#include "vehicle_control/vehicle_control_node.hpp"

namespace vehicle_control
{
namespace
{

struct CommandTestTelemetry
{
  explicit CommandTestTelemetry(rclcpp::Node & node, const std::string & prefix = "/fmu")
  {
    const rclcpp::QoS qos = rclcpp::QoS(1).best_effort().transient_local();
    status = node.create_publisher<px4_msgs::msg::VehicleStatus>(
      prefix + "/out/vehicle_status_v1", qos);
    position = node.create_publisher<px4_msgs::msg::VehicleLocalPosition>(
      prefix + "/out/vehicle_local_position_v1", qos);
    land = node.create_publisher<px4_msgs::msg::VehicleLandDetected>(
      prefix + "/out/vehicle_land_detected", qos);
  }

  bool publish_until_ready(
    rclcpp::executors::SingleThreadedExecutor & executor, Px4Adapter & adapter,
    const std::uint8_t system_id = 1U)
  {
    const std::chrono::steady_clock::time_point deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
    const rclcpp::Clock clock(RCL_SYSTEM_TIME);
    while (std::chrono::steady_clock::now() < deadline) {
      const std::uint64_t timestamp_us = static_cast<std::uint64_t>(clock.now().nanoseconds() / 1000);
      px4_msgs::msg::VehicleStatus status_message;
      status_message.timestamp = timestamp_us;
      status_message.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
      status_message.system_id = system_id;
      status_message.component_id = 1U;
      status->publish(status_message);
      px4_msgs::msg::VehicleLocalPosition position_message;
      position_message.timestamp = timestamp_us;
      position_message.timestamp_sample = timestamp_us;
      position_message.xy_valid = true;
      position_message.z_valid = true;
      position->publish(position_message);
      px4_msgs::msg::VehicleLandDetected land_message;
      land_message.timestamp = timestamp_us;
      land_message.landed = true;
      land->publish(land_message);
      executor.spin_some();
      const VehicleTelemetry telemetry = adapter.telemetry();
      if (telemetry.status_valid && telemetry.position_valid && telemetry.land_state_valid) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
  }

  rclcpp::Publisher<px4_msgs::msg::VehicleStatus>::SharedPtr status;
  rclcpp::Publisher<px4_msgs::msg::VehicleLocalPosition>::SharedPtr position;
  rclcpp::Publisher<px4_msgs::msg::VehicleLandDetected>::SharedPtr land;
};

using CommandService = px4_msgs::srv::VehicleCommand;
using CommandAck = px4_msgs::msg::VehicleCommandAck;

struct ReceivedCommandRequest
{
  std::shared_ptr<rmw_request_id_t> identity;
  px4_msgs::msg::VehicleCommand command;
};

bool spin_until(
  rclcpp::executors::SingleThreadedExecutor & executor, const std::function<bool()> & condition,
  const std::chrono::steady_clock::time_point deadline)
{
  while (std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    if (condition()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return false;
}

}  // namespace

TEST(ControllerIdentity, RequiresOneConnectedAutopilotAndThePrimaryDdsComponent)
{
  EXPECT_EQ(classify_px4_status_identity(2U, 0U, 0U), ControllerIdentity::Unknown);
  EXPECT_EQ(classify_px4_status_identity(2U, 2U, 1U), ControllerIdentity::Verified);
  EXPECT_EQ(classify_px4_status_identity(2U, 3U, 1U), ControllerIdentity::Conflict);
  EXPECT_EQ(classify_px4_status_identity(2U, 2U, 2U), ControllerIdentity::Conflict);
  EXPECT_FALSE(has_expected_mavlink_autopilot(2U, {}));
  EXPECT_FALSE(has_expected_mavlink_autopilot(2U, {3U}));
  EXPECT_FALSE(has_expected_mavlink_autopilot(2U, {2U, 3U}));
  EXPECT_FALSE(has_expected_mavlink_autopilot(2U, {2U, 2U}));
  EXPECT_TRUE(has_expected_mavlink_autopilot(2U, {2U}));
}

TEST(Px4Adapter, RefusesCrossedIdentityAndLatchesAChangedStatusPublisher)
{
  rclcpp::init(0, nullptr);
  {
    const std::shared_ptr<rclcpp::Node> node = std::make_shared<rclcpp::Node>("fleet_identity_test");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    Px4Adapter alpha(*node, "/identity_test/alpha/fmu", 2U, std::chrono::seconds(1), true);
    Px4Adapter bravo(*node, "/identity_test/bravo/fmu", 3U, std::chrono::seconds(1), true);
    CommandTestTelemetry alpha_stream(*node, "/identity_test/alpha/fmu");
    CommandTestTelemetry bravo_stream(*node, "/identity_test/bravo/fmu");
    EXPECT_FALSE(alpha_stream.publish_until_ready(executor, alpha, 3U));
    EXPECT_NE(alpha.telemetry().connection_epoch, 0U);
    EXPECT_FALSE(alpha_stream.publish_until_ready(executor, alpha, 2U));
    EXPECT_FALSE(alpha.telemetry().position_valid);
    if (bravo_stream.publish_until_ready(executor, bravo, 3U)) {
      const VehicleTelemetry verified = bravo.telemetry();
      CommandTestTelemetry duplicate_source(*node, "/identity_test/bravo/fmu");
      const std::chrono::steady_clock::time_point deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
      const rclcpp::Clock clock(RCL_SYSTEM_TIME);
      while (bravo.telemetry().status_valid && std::chrono::steady_clock::now() < deadline) {
        px4_msgs::msg::VehicleStatus status;
        status.timestamp = static_cast<std::uint64_t>(clock.now().nanoseconds() / 1000);
        status.system_id = 3U;
        status.component_id = 1U;
        duplicate_source.status->publish(status);
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      EXPECT_FALSE(bravo.telemetry().status_valid);
      EXPECT_FALSE(bravo.begin_command(
        {px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0F},
        clock.now().nanoseconds() / 1000, 1U, verified, deadline, deadline).has_value());
      EXPECT_FALSE(bravo_stream.publish_until_ready(executor, bravo, 3U));
    } else {
      ADD_FAILURE() << "Correctly configured Bravo controller never became ready";
    }
  }
  rclcpp::shutdown();
}

TEST(CommandTransition, RequiresIndependentNewStatusEvenWithAnAcceptedAcknowledgment)
{
  using Clock = std::chrono::steady_clock;
  const Clock::time_point sent(std::chrono::seconds(1));
  const Clock::time_point deadline = sent + std::chrono::seconds(2);
  const Clock::time_point observed = sent + std::chrono::milliseconds(10);
  const CommandExchange exchange{1U, 1U, 3U, sent, deadline, deadline, 1'000'000'000, 1U, 4U};
  VehicleTelemetry telemetry;
  telemetry.connection_epoch = exchange.connection_epoch;
  telemetry.status_valid = true;
  telemetry.position_valid = true;
  telemetry.land_state_valid = true;
  telemetry.navigation_state = 4U;
  telemetry.status_observation = {observed, 2U, std::nullopt, 999'000'000};
  const CommandAcknowledgement accepted{CommandAcknowledgementKind::Accepted, 0U, 0U, 0, false};

  EXPECT_FALSE(evaluate_command_transition(
    exchange, {observed, telemetry, true, true, false}, accepted).has_value());
  telemetry.status_observation.dds_timestamp_ns = 0;
  EXPECT_FALSE(evaluate_command_transition(
    exchange, {observed, telemetry, true, true, false}, accepted).has_value());
  telemetry.status_observation.dds_timestamp_ns = 1'001'000'000;
  telemetry.status_observation.received = sent;
  EXPECT_FALSE(evaluate_command_transition(
    exchange, {observed, telemetry, true, true, false}, accepted).has_value());

  telemetry.status_observation.received = observed;
  const std::optional<CommandOutcome> confirmed = evaluate_command_transition(
    exchange, {observed, telemetry, true, true, false}, std::nullopt);
  ASSERT_TRUE(confirmed.has_value());
  EXPECT_EQ(CommandOutcomeKind::Confirmed, confirmed->kind);
  EXPECT_TRUE(confirmed->succeeded());
  const std::optional<CommandOutcome> late = evaluate_command_transition(
    exchange, {deadline, telemetry, true, true, false}, accepted);
  ASSERT_TRUE(late.has_value());
  EXPECT_EQ(CommandOutcomeKind::AcceptedUnconfirmed, late->kind);
  EXPECT_TRUE(late->has_uncertain_effect());
}

TEST(CommandTransition, PreservesAmbiguityAndReportsInterruptionSeparately)
{
  using Clock = std::chrono::steady_clock;
  const Clock::time_point sent(std::chrono::seconds(1));
  const Clock::time_point deadline = sent + std::chrono::seconds(2);
  const Clock::time_point observed = sent + std::chrono::milliseconds(10);
  const CommandExchange exchange{1U, 1U, 3U, sent, deadline, deadline, 1'000'000'000, 1U, 4U};
  VehicleTelemetry telemetry;
  telemetry.connection_epoch = exchange.connection_epoch;
  telemetry.status_valid = true;
  telemetry.position_valid = true;
  telemetry.land_state_valid = true;
  telemetry.navigation_state = 4U;
  telemetry.status_observation = {observed, 2U, std::nullopt, 1'001'000'000};
  CommandAcknowledgement denial{CommandAcknowledgementKind::Rejected, 2U, 3U, -4, true};

  EXPECT_FALSE(evaluate_command_transition(
    exchange, {observed, telemetry, false, true, false}, denial).has_value());
  const std::optional<CommandOutcome> unresolved = evaluate_command_transition(
    exchange, {deadline, telemetry, false, true, false}, denial);
  ASSERT_TRUE(unresolved.has_value());
  EXPECT_EQ(CommandOutcomeKind::Unknown, unresolved->kind);
  ASSERT_TRUE(unresolved->acknowledgement.has_value());
  EXPECT_EQ(-4, unresolved->acknowledgement->result_parameter_2);
  denial.is_ambiguous = false;
  const std::optional<CommandOutcome> rejected = evaluate_command_transition(
    exchange, {observed, telemetry, false, true, false}, denial);
  ASSERT_TRUE(rejected.has_value());
  EXPECT_EQ(CommandOutcomeKind::Rejected, rejected->kind);
  EXPECT_FALSE(rejected->has_uncertain_effect());

  const std::optional<CommandOutcome> canceled = evaluate_command_transition(
    exchange, {observed, telemetry, true, true, true}, std::nullopt);
  ASSERT_TRUE(canceled.has_value());
  EXPECT_EQ(CommandOutcomeKind::Confirmed, canceled->kind);
  EXPECT_EQ(CommandInterruption::Canceled, canceled->interruption);
  EXPECT_FALSE(canceled->succeeded());

  telemetry.navigation_state = 5U;
  const std::optional<CommandOutcome> takeover = evaluate_command_transition(
    exchange, {observed, telemetry, false, true, false}, std::nullopt);
  ASSERT_TRUE(takeover.has_value());
  EXPECT_EQ(CommandInterruption::Takeover, takeover->interruption);
  EXPECT_TRUE(takeover->has_uncertain_effect());

  ++telemetry.connection_epoch;
  const std::optional<CommandOutcome> reconnected = evaluate_command_transition(
    exchange, {observed, telemetry, true, true, false}, std::nullopt);
  ASSERT_TRUE(reconnected.has_value());
  EXPECT_EQ(CommandInterruption::ConnectionChanged, reconnected->interruption);
  EXPECT_EQ(CommandOutcomeKind::Unknown, reconnected->kind);
}

TEST(Px4Adapter, PublishesCompleteOrbitCommandParameters)
{
  rclcpp::init(0, nullptr);
  {
    const std::shared_ptr<rclcpp::Node> node = std::make_shared<rclcpp::Node>(
      "px4_orbit_command_test");
    Px4Adapter adapter(*node, "/fmu", 7);
    std::vector<px4_msgs::msg::VehicleCommand> published_commands;
    const rclcpp::QoS command_qos =
      rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    const rclcpp::Subscription<px4_msgs::msg::VehicleCommand>::SharedPtr command_subscription =
      node->create_subscription<px4_msgs::msg::VehicleCommand>(
      "/fmu/in/vehicle_command", command_qos,
      [&published_commands](const px4_msgs::msg::VehicleCommand & message) {
        published_commands.push_back(message);
      });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    CommandTestTelemetry mock(*node);

    const std::chrono::steady_clock::time_point connection_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (command_subscription->get_publisher_count() == 0U &&
      std::chrono::steady_clock::now() < connection_deadline)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_EQ(1U, command_subscription->get_publisher_count());
    ASSERT_TRUE(mock.publish_until_ready(executor, adapter));
    const std::vector<rclcpp::TopicEndpointInfo> publishers =
      node->get_publishers_info_by_topic("/fmu/in/vehicle_command");
    ASSERT_EQ(1U, publishers.size());
    EXPECT_EQ(rclcpp::DurabilityPolicy::Volatile, publishers.front().qos_profile().durability());

    const GlobalPosition center{42.1, -71.2, 125.5};
    const std::chrono::steady_clock::time_point exchange_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
    const std::optional<CommandExchange> exchange = adapter.begin_command(
      orbit_command(-6.0, 1.25F, 0, center), 9876, 1U, adapter.telemetry(),
      exchange_deadline, exchange_deadline);
    ASSERT_TRUE(exchange.has_value());
    const std::chrono::steady_clock::time_point message_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (published_commands.empty() && std::chrono::steady_clock::now() < message_deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    ASSERT_EQ(1U, published_commands.size());
    const px4_msgs::msg::VehicleCommand & command = published_commands.front();
    EXPECT_EQ(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_ORBIT, command.command);
    EXPECT_FLOAT_EQ(-6.0F, command.param1);
    EXPECT_FLOAT_EQ(1.25F, command.param2);
    EXPECT_FLOAT_EQ(0.0F, command.param3);
    EXPECT_TRUE(std::isnan(command.param4));
    EXPECT_DOUBLE_EQ(center.latitude_deg, command.param5);
    EXPECT_DOUBLE_EQ(center.longitude_deg, command.param6);
    EXPECT_FLOAT_EQ(static_cast<float>(center.altitude_amsl_m), command.param7);
    EXPECT_EQ(7U, command.target_system);
    adapter.finish_command(*exchange);
    executor.remove_node(node);
  }
  rclcpp::shutdown();
}

TEST(Px4Adapter, RetainsOnlyAcknowledgementsForTheCurrentExchange)
{
  rclcpp::init(0, nullptr);
  {
    const std::shared_ptr<rclcpp::Node> node = std::make_shared<rclcpp::Node>("px4_adapter_test");
    Px4Adapter adapter(*node, "/fmu", 1);
    const rclcpp::QoS acknowledgement_qos = rclcpp::QoS(1).best_effort().transient_local();
    const rclcpp::Publisher<px4_msgs::msg::VehicleCommandAck>::SharedPtr acknowledgement_publisher =
      node->create_publisher<px4_msgs::msg::VehicleCommandAck>(
      "/fmu/out/vehicle_command_ack", acknowledgement_qos);
    const rclcpp::Subscription<px4_msgs::msg::VehicleCommand>::SharedPtr command_subscription =
      node->create_subscription<px4_msgs::msg::VehicleCommand>(
      "/fmu/in/vehicle_command", 1, [](const px4_msgs::msg::VehicleCommand &) {});
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    CommandTestTelemetry mock(*node);
    ASSERT_TRUE(mock.publish_until_ready(executor, adapter));

    const std::chrono::steady_clock::time_point connection_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while ((acknowledgement_publisher->get_subscription_count() == 0U ||
      command_subscription->get_publisher_count() == 0U) &&
      std::chrono::steady_clock::now() < connection_deadline)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_EQ(1U, acknowledgement_publisher->get_subscription_count());
    ASSERT_EQ(1U, command_subscription->get_publisher_count());
    const std::vector<rclcpp::TopicEndpointInfo> subscriptions =
      node->get_subscriptions_info_by_topic("/fmu/out/vehicle_command_ack");
    ASSERT_EQ(1U, subscriptions.size());
    EXPECT_EQ(rclcpp::DurabilityPolicy::Volatile, subscriptions.front().qos_profile().durability());

    const std::function<void()> dispatch_acknowledgements = [&executor]() {
        const std::chrono::steady_clock::time_point deadline =
          std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
        while (std::chrono::steady_clock::now() < deadline) {
          executor.spin_some();
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
      };

    const std::uint32_t command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE;
    const std::uint32_t unrelated_command =
      px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM;
    px4_msgs::msg::VehicleCommandAck acknowledgement{};
    acknowledgement.command = command;
    acknowledgement.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
    acknowledgement.result_param1 = 3U;
    acknowledgement.result_param2 = -17;
    acknowledgement.target_system = 255U;
    acknowledgement.target_component = 1U;
    acknowledgement.from_external = false;
    acknowledgement_publisher->publish(acknowledgement);

    const CommandRequest request{command, 1.0F, 6.0F};
    const std::chrono::steady_clock::time_point deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
    const std::optional<CommandExchange> exchange =
      adapter.begin_command(request, 1, 1U, adapter.telemetry(), deadline, deadline);
    ASSERT_TRUE(exchange.has_value());
    EXPECT_FALSE(adapter.begin_command(
      request, 2, 2U, adapter.telemetry(), deadline, deadline).has_value());
    dispatch_acknowledgements();
    EXPECT_FALSE(adapter.command_acknowledgement(*exchange).has_value());

    acknowledgement.target_system = 1U;
    acknowledgement_publisher->publish(acknowledgement);
    dispatch_acknowledgements();
    EXPECT_FALSE(adapter.command_acknowledgement(*exchange).has_value());

    acknowledgement.target_system = 255U;
    acknowledgement.target_component = 2U;
    acknowledgement_publisher->publish(acknowledgement);
    dispatch_acknowledgements();
    EXPECT_FALSE(adapter.command_acknowledgement(*exchange).has_value());

    acknowledgement.target_component = 1U;
    acknowledgement.command = unrelated_command;
    acknowledgement_publisher->publish(acknowledgement);
    dispatch_acknowledgements();
    EXPECT_FALSE(adapter.command_acknowledgement(*exchange).has_value());

    acknowledgement.command = command;
    acknowledgement.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_IN_PROGRESS;
    acknowledgement_publisher->publish(acknowledgement);
    dispatch_acknowledgements();
    std::optional<CommandAcknowledgement> reply = adapter.command_acknowledgement(*exchange);
    ASSERT_TRUE(reply.has_value());
    EXPECT_EQ(CommandAcknowledgementKind::InProgress, reply->kind);

    acknowledgement.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
    acknowledgement_publisher->publish(acknowledgement);
    dispatch_acknowledgements();
    reply = adapter.command_acknowledgement(*exchange);
    ASSERT_TRUE(reply.has_value());
    EXPECT_EQ(CommandAcknowledgementKind::Accepted, reply->kind);
    EXPECT_EQ(px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED, reply->result);
    EXPECT_EQ(3U, reply->result_parameter_1);
    EXPECT_EQ(-17, reply->result_parameter_2);
    EXPECT_FALSE(reply->is_ambiguous);

    acknowledgement.command = unrelated_command;
    acknowledgement_publisher->publish(acknowledgement);
    dispatch_acknowledgements();
    EXPECT_TRUE(adapter.command_acknowledgement(*exchange).has_value());
    adapter.finish_command(*exchange);
    acknowledgement.command = command;
    acknowledgement_publisher->publish(acknowledgement);
    dispatch_acknowledgements();
    EXPECT_FALSE(adapter.command_acknowledgement(*exchange).has_value());

    ASSERT_TRUE(mock.publish_until_ready(executor, adapter));
    const std::chrono::steady_clock::time_point next_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
    const std::optional<CommandExchange> next =
      adapter.begin_command(request, 2, 2U, adapter.telemetry(), next_deadline, next_deadline);
    ASSERT_TRUE(next.has_value());
    EXPECT_GT(next->generation, exchange->generation);
    adapter.finish_command(*exchange);
    acknowledgement_publisher->publish(acknowledgement);
    dispatch_acknowledgements();
    reply = adapter.command_acknowledgement(*next);
    ASSERT_TRUE(reply.has_value());
    EXPECT_TRUE(reply->is_ambiguous);
    EXPECT_FALSE(adapter.command_acknowledgement(*exchange).has_value());
    adapter.finish_command(*next);

    ASSERT_TRUE(mock.publish_until_ready(executor, adapter));
    const std::chrono::steady_clock::time_point short_ack_deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(50);
    const std::optional<CommandExchange> timed =
      adapter.begin_command(request, 3, 3U, adapter.telemetry(), short_ack_deadline, next_deadline);
    ASSERT_TRUE(timed.has_value());
    dispatch_acknowledgements();
    acknowledgement_publisher->publish(acknowledgement);
    dispatch_acknowledgements();
    EXPECT_FALSE(adapter.command_acknowledgement(*timed).has_value());
    adapter.finish_command(*timed);
    executor.remove_node(node);
  }
  rclcpp::shutdown();
}

TEST(Px4Adapter, CorrelatesServiceResponsesAndReleasesObsoleteRequests)
{
  using Clock = std::chrono::steady_clock;
  rclcpp::init(0, nullptr);
  {
    const std::shared_ptr<rclcpp::Node> node =
      std::make_shared<rclcpp::Node>("px4_command_service_test");
    const std::string prefix = "/service_test/fmu";
    Px4Adapter adapter(*node, prefix, 7U, std::chrono::seconds(1), true, Px4CommandTransport::Service);
    CommandTestTelemetry mock(*node, prefix);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    ASSERT_TRUE(mock.publish_until_ready(executor, adapter, 7U));

    std::size_t topic_commands = 0;
    const rclcpp::Subscription<px4_msgs::msg::VehicleCommand>::SharedPtr topic_subscription =
      node->create_subscription<px4_msgs::msg::VehicleCommand>(
      prefix + "/in/vehicle_command", 1,
      [&topic_commands](const px4_msgs::msg::VehicleCommand &) {++topic_commands;});
    const CommandRequest request{px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0F, 4.0F};
    const Clock::time_point unavailable_deadline = Clock::now() + std::chrono::seconds(2);
    EXPECT_FALSE(adapter.begin_command(
      request, 1, 1U, adapter.telemetry(), unavailable_deadline, unavailable_deadline).has_value());
    EXPECT_EQ(0U, topic_subscription->get_publisher_count());

    std::vector<ReceivedCommandRequest> received;
    const rclcpp::Service<CommandService>::SharedPtr service = node->create_service<CommandService>(
      prefix + "/vehicle_command",
      [&received](
        const std::shared_ptr<rmw_request_id_t> identity,
        const std::shared_ptr<CommandService::Request> message) {
        received.push_back({identity, message->request});
      });
    const std::function<std::optional<CommandExchange>(std::uint64_t, std::chrono::milliseconds)>
    begin = [&](const std::uint64_t operation, const std::chrono::milliseconds reply_timeout)
      {
        std::optional<CommandExchange> exchange;
        if (mock.publish_until_ready(executor, adapter, 7U)) {
          const Clock::time_point discovery_deadline = Clock::now() + std::chrono::seconds(2);
          spin_until(executor, [&]() {
              const Clock::time_point now = Clock::now();
              exchange = adapter.begin_command(
                request, 1, operation, adapter.telemetry(),
                now + reply_timeout, now + std::chrono::seconds(2));
              return exchange.has_value();
            }, discovery_deadline);
        }
        return exchange;
      };
    const std::function<bool(std::size_t)> wait_for_requests = [&](const std::size_t count) {
        return spin_until(executor, [&]() {return received.size() >= count;},
                 Clock::now() + std::chrono::seconds(2));
      };
    const std::function<void(std::size_t, std::uint8_t, std::uint8_t)> respond =
      [&](const std::size_t index, const std::uint8_t result, const std::uint8_t requester_system) {
        CommandService::Response response;
        response.reply.command = request.command;
        response.reply.result = result;
        response.reply.result_param1 = 3U;
        response.reply.result_param2 = -17;
        response.reply.target_system = requester_system;
        response.reply.target_component = 1U;
        service->send_response(*received.at(index).identity, response);
      };
    const std::function<std::optional<CommandAcknowledgement>(const CommandExchange &)> read_reply =
      [&](const CommandExchange & exchange) {
        std::optional<CommandAcknowledgement> reply;
        spin_until(executor, [&]() {
            reply = adapter.command_acknowledgement(exchange);
            return reply.has_value();
          }, exchange.acknowledgement_deadline);
        return reply;
      };

    const std::optional<CommandExchange> expired = begin(1U, std::chrono::milliseconds(250));
    ASSERT_TRUE(expired.has_value());
    ASSERT_TRUE(wait_for_requests(1U));
    EXPECT_EQ(7U, received[0].command.target_system);
    EXPECT_EQ(1U, received[0].command.target_component);
    EXPECT_EQ(255U, received[0].command.source_system);
    EXPECT_EQ(1U, received[0].command.source_component);
    EXPECT_FLOAT_EQ(4.0F, received[0].command.param2);
    EXPECT_TRUE(received[0].command.from_external);
    EXPECT_FALSE(read_reply(*expired).has_value());
    EXPECT_FALSE(adapter.command_acknowledgement(*expired).has_value());
    EXPECT_FALSE(adapter.begin_command(
      request, 1, 2U, adapter.telemetry(), unavailable_deadline, unavailable_deadline).has_value());
    adapter.finish_command(*expired);

    const std::optional<CommandExchange> canceled = begin(2U, std::chrono::seconds(1));
    ASSERT_TRUE(canceled.has_value());
    ASSERT_TRUE(wait_for_requests(2U));
    adapter.finish_command(*canceled);

    const std::optional<CommandExchange> current = begin(3U, std::chrono::seconds(1));
    ASSERT_TRUE(current.has_value());
    ASSERT_TRUE(wait_for_requests(3U));
    respond(0U, CommandAck::VEHICLE_CMD_RESULT_DENIED, 255U);
    respond(1U, CommandAck::VEHICLE_CMD_RESULT_DENIED, 255U);
    respond(2U, CommandAck::VEHICLE_CMD_RESULT_ACCEPTED, 255U);
    const std::optional<CommandAcknowledgement> accepted = read_reply(*current);
    ASSERT_TRUE(accepted.has_value());
    EXPECT_EQ(CommandAcknowledgementKind::Accepted, accepted->kind);
    EXPECT_EQ(CommandAck::VEHICLE_CMD_RESULT_ACCEPTED, accepted->result);
    EXPECT_EQ(3U, accepted->result_parameter_1);
    EXPECT_EQ(-17, accepted->result_parameter_2);
    EXPECT_FALSE(accepted->is_ambiguous);
    EXPECT_FALSE(adapter.command_acknowledgement(*expired).has_value());
    EXPECT_FALSE(adapter.command_acknowledgement(*canceled).has_value());
    adapter.finish_command(*current);

    const std::optional<CommandExchange> malformed = begin(4U, std::chrono::seconds(1));
    ASSERT_TRUE(malformed.has_value());
    ASSERT_TRUE(wait_for_requests(4U));
    respond(3U, CommandAck::VEHICLE_CMD_RESULT_ACCEPTED, 99U);
    const std::optional<CommandAcknowledgement> invalid = read_reply(*malformed);
    ASSERT_TRUE(invalid.has_value());
    EXPECT_EQ(CommandAcknowledgementKind::Unknown, invalid->kind);
    EXPECT_TRUE(invalid->is_ambiguous);
    adapter.finish_command(*malformed);

    const std::optional<CommandExchange> denied = begin(5U, std::chrono::seconds(1));
    ASSERT_TRUE(denied.has_value());
    ASSERT_TRUE(wait_for_requests(5U));
    respond(4U, CommandAck::VEHICLE_CMD_RESULT_DENIED, 255U);
    const std::optional<CommandAcknowledgement> rejection = read_reply(*denied);
    ASSERT_TRUE(rejection.has_value());
    EXPECT_EQ(CommandAcknowledgementKind::Rejected, rejection->kind);
    EXPECT_FALSE(rejection->is_ambiguous);
    EXPECT_EQ(0U, topic_commands);
    adapter.finish_command(*denied);

    const std::optional<CommandExchange> conflicted = begin(6U, std::chrono::seconds(1));
    ASSERT_TRUE(conflicted.has_value());
    ASSERT_TRUE(wait_for_requests(6U));
    const rclcpp::Clock clock(RCL_SYSTEM_TIME);
    px4_msgs::msg::VehicleStatus wrong_identity;
    wrong_identity.timestamp = static_cast<std::uint64_t>(clock.now().nanoseconds() / 1000);
    wrong_identity.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    wrong_identity.system_id = 8U;
    wrong_identity.component_id = 1U;
    mock.status->publish(wrong_identity);
    ASSERT_TRUE(spin_until(executor, [&]() {return !adapter.telemetry().status_valid;},
      Clock::now() + std::chrono::seconds(1)));
    respond(5U, CommandAck::VEHICLE_CMD_RESULT_ACCEPTED, 255U);
    executor.spin_some();
    EXPECT_FALSE(adapter.command_acknowledgement(*conflicted).has_value());
    const Clock::time_point conflict_deadline = Clock::now() + std::chrono::seconds(1);
    EXPECT_FALSE(adapter.begin_command(
      request, 1, 7U, adapter.telemetry(), conflict_deadline, conflict_deadline).has_value());
    executor.remove_node(node);
  }
  rclcpp::shutdown();
}

TEST(Px4Adapter, ChecksSetpointFloatBoundariesAndOptionalYaw)
{
  const double maximum = static_cast<double>(std::numeric_limits<float>::max());
  const double beyond = std::nextafter(maximum, std::numeric_limits<double>::infinity());
  EXPECT_TRUE(can_encode_position_setpoint({maximum, -maximum, 0.0}, 0.0));
  EXPECT_TRUE(can_encode_position_setpoint({0.0, 0.0, 0.0}, std::nullopt));
  EXPECT_FALSE(can_encode_position_setpoint({beyond, 0.0, 0.0}, std::nullopt));
  EXPECT_FALSE(can_encode_position_setpoint({0.0, -beyond, 0.0}, std::nullopt));
  EXPECT_FALSE(can_encode_position_setpoint(
      {0.0, 0.0, 0.0}, std::numeric_limits<double>::quiet_NaN()));
}

TEST(Px4Adapter, RejectsUnencodableNativeOrbitBeforeDispatch)
{
  const GlobalPosition center{42.1, -71.2, 125.5};
  EXPECT_THROW(
    orbit_command(std::numeric_limits<double>::max(), 1.0F, 0, center), std::invalid_argument);
  EXPECT_THROW(
    orbit_command(std::numeric_limits<double>::denorm_min(), 1.0F, 0, center),
    std::invalid_argument);
  EXPECT_THROW(
    orbit_command(1.0, 0.0F, 0, center), std::invalid_argument);
  EXPECT_THROW(
    orbit_command(1.0, 1.0F, 0, {42.1, -71.2, std::numeric_limits<double>::max()}),
    std::invalid_argument);
  EXPECT_THROW(
    orbit_command(1.0, 1.0F, 0, {91.0, -71.2, 125.5}), std::invalid_argument);
}

TEST(Px4Adapter, ConvertsOptionalEnuYawToNedSetpointYaw)
{
  rclcpp::init(0, nullptr);
  {
    const std::shared_ptr<rclcpp::Node> node = std::make_shared<rclcpp::Node>(
      "px4_yaw_setpoint_test");
    Px4Adapter adapter(*node, "/fmu", 1);
    std::vector<px4_msgs::msg::TrajectorySetpoint> published_setpoints;
    std::size_t heartbeat_count = 0U;
    const rclcpp::QoS setpoint_qos =
      rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    const rclcpp::Subscription<px4_msgs::msg::TrajectorySetpoint>::SharedPtr setpoint_subscription =
      node->create_subscription<px4_msgs::msg::TrajectorySetpoint>(
      "/fmu/in/trajectory_setpoint", setpoint_qos,
      [&published_setpoints](const px4_msgs::msg::TrajectorySetpoint & message) {
        published_setpoints.push_back(message);
      });
    const auto heartbeat_subscription = node->create_subscription<px4_msgs::msg::OffboardControlMode>(
      "/fmu/in/offboard_control_mode", setpoint_qos,
      [&heartbeat_count](const px4_msgs::msg::OffboardControlMode &) {++heartbeat_count;});
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    const std::chrono::steady_clock::time_point connection_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while ((setpoint_subscription->get_publisher_count() == 0U ||
      heartbeat_subscription->get_publisher_count() == 0U) &&
      std::chrono::steady_clock::now() < connection_deadline)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_EQ(1U, setpoint_subscription->get_publisher_count());
    ASSERT_EQ(1U, heartbeat_subscription->get_publisher_count());
    const std::vector<rclcpp::TopicEndpointInfo> publishers =
      node->get_publishers_info_by_topic("/fmu/in/trajectory_setpoint");
    ASSERT_EQ(1U, publishers.size());
    EXPECT_EQ(rclcpp::DurabilityPolicy::Volatile, publishers.front().qos_profile().durability());

    EXPECT_FALSE(adapter.publish_position_setpoint({2.0, 3.0, 4.0}, -1, 0.0));
    EXPECT_FALSE(adapter.publish_position_setpoint(
        {std::numeric_limits<double>::max(), 0.0, 0.0}, 1000));
    executor.spin_some(std::chrono::milliseconds(30));
    EXPECT_EQ(heartbeat_count, 0U);
    EXPECT_TRUE(published_setpoints.empty());
    EXPECT_TRUE(adapter.publish_position_setpoint({2.0, 3.0, 4.0}, 1000, 0.0));
    const std::chrono::steady_clock::time_point message_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (published_setpoints.empty() && std::chrono::steady_clock::now() < message_deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    ASSERT_EQ(1U, published_setpoints.size());
    EXPECT_FLOAT_EQ(3.0F, published_setpoints.front().position[0]);
    EXPECT_FLOAT_EQ(2.0F, published_setpoints.front().position[1]);
    EXPECT_FLOAT_EQ(-4.0F, published_setpoints.front().position[2]);
    EXPECT_NEAR(1.57079632679, published_setpoints.front().yaw, 1.0e-6);

    EXPECT_TRUE(adapter.publish_position_setpoint({2.0, 3.0, 4.0}, 2000, std::nullopt));
    const std::chrono::steady_clock::time_point uncontrolled_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (published_setpoints.size() < 2U &&
      std::chrono::steady_clock::now() < uncontrolled_deadline)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_EQ(2U, published_setpoints.size());
    EXPECT_TRUE(std::isnan(published_setpoints.back().yaw));
    executor.remove_node(node);
  }
  rclcpp::shutdown();
}

TEST(Px4Adapter, RevisesTheLocalFrameOnlyWhenItsReferenceOrResetChanges)
{
  rclcpp::init(0, nullptr);
  {
    const std::shared_ptr<rclcpp::Node> node = std::make_shared<rclcpp::Node>("frame_revision_test");
    Px4Adapter adapter(*node, "/frame_test/fmu", 1);
    const rclcpp::Publisher<px4_msgs::msg::VehicleLocalPosition>::SharedPtr publisher =
      node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
      "/frame_test/fmu/out/vehicle_local_position_v1",
      rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().transient_local());
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    const std::chrono::steady_clock::time_point connection_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (publisher->get_subscription_count() == 0U &&
      std::chrono::steady_clock::now() < connection_deadline)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_EQ(publisher->get_subscription_count(), 1U);
    px4_msgs::msg::VehicleLocalPosition position;
    position.xy_valid = true;
    position.z_valid = true;
    position.xy_global = true;
    position.z_global = true;
    position.ref_lat = 47.0;
    position.ref_lon = 8.0;
    position.ref_alt = 500.0F;
    position.ref_timestamp = 1;
    position.timestamp = 1000U;
    position.timestamp_sample = position.timestamp;
    publisher->publish(position);
    for (int spin = 0; spin < 2; ++spin) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const std::function<void(float)> publish_and_wait = [&](const float north_m) {
        position.timestamp += 10000U;
        position.timestamp_sample = position.timestamp;
        position.x = north_m;
        publisher->publish(position);
        const std::chrono::steady_clock::time_point deadline =
          std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (adapter.telemetry().position_enu[1] != static_cast<double>(north_m) &&
          std::chrono::steady_clock::now() < deadline)
        {
          executor.spin_some();
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        EXPECT_DOUBLE_EQ(adapter.telemetry().position_enu[1], static_cast<double>(north_m));
      };
    publish_and_wait(1.0F);
    const std::uint64_t initial_revision = adapter.telemetry().local_frame_revision;
    const std::uint64_t initial_heading_revision = adapter.telemetry().heading_revision;
    EXPECT_GT(initial_revision, 0U);
    EXPECT_GT(initial_heading_revision, 0U);
    publish_and_wait(2.0F);
    EXPECT_EQ(adapter.telemetry().local_frame_revision, initial_revision);
    position.ref_lon += 0.001;
    position.ref_timestamp = 2;
    publish_and_wait(3.0F);
    EXPECT_EQ(adapter.telemetry().local_frame_revision, initial_revision + 1U);
    ++position.xy_reset_counter;
    publish_and_wait(4.0F);
    EXPECT_EQ(adapter.telemetry().local_frame_revision, initial_revision + 2U);
    ++position.z_reset_counter;
    publish_and_wait(5.0F);
    EXPECT_EQ(adapter.telemetry().local_frame_revision, initial_revision + 3U);
    EXPECT_EQ(adapter.telemetry().heading_revision, initial_heading_revision);
    ++position.heading_reset_counter;
    publish_and_wait(6.0F);
    EXPECT_EQ(adapter.telemetry().local_frame_revision, initial_revision + 3U);
    EXPECT_EQ(adapter.telemetry().heading_revision, initial_heading_revision + 1U);
    EXPECT_DOUBLE_EQ(adapter.telemetry().reference_longitude_deg, position.ref_lon);
    executor.remove_node(node);
  }
  rclcpp::shutdown();
}

TEST(FlightCapabilities, StartupSettingsAreReadOnly)
{
  rclcpp::init(0, nullptr);
  {
    const std::shared_ptr<VehicleControlNode> control = std::make_shared<VehicleControlNode>();
    EXPECT_FALSE(control->get_parameter("enable_flight_commands").as_bool());
    EXPECT_EQ("topic", control->get_parameter("px4_command_transport").as_string());
    EXPECT_FALSE(control->set_parameter(
      rclcpp::Parameter("px4_command_transport", "service")).successful);
    EXPECT_DOUBLE_EQ(0.0, control->get_parameter("native_takeoff_altitude_m").as_double());
    EXPECT_FALSE(control->set_parameter(
      rclcpp::Parameter("native_takeoff_altitude_m", 3.0)).successful);
    EXPECT_FALSE(control->set_parameter(rclcpp::Parameter("local_supervisor_socket", "/trial")).successful);
    EXPECT_FALSE(control->set_parameter(rclcpp::Parameter("px4_system_id", 2)).successful);
    EXPECT_FALSE(control->set_parameter(rclcpp::Parameter("setpoint_rate_hz", 10.0)).successful);
    EXPECT_EQ("native", control->get_parameter("flight_capability_profile").as_string());
    EXPECT_FALSE(control->set_parameter(
      rclcpp::Parameter("enable_flight_commands", true)).successful);
    EXPECT_FALSE(control->set_parameter(
      rclcpp::Parameter("flight_capability_profile", "offboard_simulation")).successful);
  }
  rclcpp::shutdown();
}

TEST(VehicleState, LandStateFreshnessCoversTheOneSecondPublisherPeriod)
{
  rclcpp::init(0, nullptr);
  {
    const std::shared_ptr<VehicleControlNode> control = std::make_shared<VehicleControlNode>();
    const std::shared_ptr<rclcpp::Node> peer = std::make_shared<rclcpp::Node>("land_freshness_test");
    const rclcpp::QoS qos = rclcpp::QoS(1).best_effort().transient_local();
    const rclcpp::Publisher<px4_msgs::msg::VehicleLocalPosition>::SharedPtr position_publisher =
      peer->create_publisher<px4_msgs::msg::VehicleLocalPosition>("/fmu/out/vehicle_local_position_v1", qos);
    const rclcpp::Publisher<px4_msgs::msg::VehicleStatus>::SharedPtr status_publisher =
      peer->create_publisher<px4_msgs::msg::VehicleStatus>("/fmu/out/vehicle_status_v1", qos);
    const rclcpp::Publisher<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_publisher =
      peer->create_publisher<px4_msgs::msg::VehicleLandDetected>("/fmu/out/vehicle_land_detected", qos);
    std::optional<swarm_interfaces::msg::VehicleState> latest;
    const rclcpp::Subscription<swarm_interfaces::msg::VehicleState>::SharedPtr state_subscription =
      peer->create_subscription<swarm_interfaces::msg::VehicleState>("/vehicle_state", 10,
      [&latest](const swarm_interfaces::msg::VehicleState & message) {latest = message;});
    const rclcpp::TimerBase::SharedPtr timer = peer->create_wall_timer(std::chrono::milliseconds(20),
      [position_publisher, status_publisher]() {
        const rclcpp::Clock clock(RCL_SYSTEM_TIME);
        const std::uint64_t timestamp_us = static_cast<std::uint64_t>(
          clock.now().nanoseconds() / 1000);
        px4_msgs::msg::VehicleLocalPosition position;
        position.timestamp = timestamp_us;
        position.timestamp_sample = timestamp_us;
        position.xy_valid = true;
        position.z_valid = true;
        position_publisher->publish(position);
        px4_msgs::msg::VehicleStatus status;
        status.timestamp = timestamp_us;
        status.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
        status_publisher->publish(status);
      });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(control);
    executor.add_node(peer);
    const std::chrono::steady_clock::time_point discovery_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (land_publisher->get_subscription_count() == 0U &&
      std::chrono::steady_clock::now() < discovery_deadline)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    px4_msgs::msg::VehicleLandDetected landed;
    landed.landed = true;
    const rclcpp::Clock clock(RCL_SYSTEM_TIME);
    landed.timestamp = static_cast<std::uint64_t>(clock.now().nanoseconds() / 1000);
    land_publisher->publish(landed);
    const std::chrono::steady_clock::time_point sent = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - sent < std::chrono::seconds(1)) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    landed.timestamp = static_cast<std::uint64_t>(clock.now().nanoseconds() / 1000);
    land_publisher->publish(landed);
    const std::chrono::steady_clock::time_point last_sent = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - last_sent < std::chrono::milliseconds(1300)) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(latest.has_value());
    if (latest) {
      EXPECT_TRUE(latest->position_valid);
      EXPECT_TRUE(latest->status_valid);
      EXPECT_TRUE(latest->land_state_valid);
      EXPECT_TRUE(latest->landed);
    }
    while (std::chrono::steady_clock::now() - last_sent < std::chrono::milliseconds(2300)) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (latest) {
      EXPECT_TRUE(latest->position_valid);
      EXPECT_TRUE(latest->status_valid);
      EXPECT_FALSE(latest->land_state_valid);
      EXPECT_FALSE(latest->landed);
    }
    executor.remove_node(control);
    executor.remove_node(peer);
  }
  rclcpp::shutdown();
}

}  // namespace vehicle_control
