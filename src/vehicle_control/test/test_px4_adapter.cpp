// Copyright 2026 DroneSwarming maintainers.
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <functional>
#include <optional>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <rclcpp/rclcpp.hpp>

#include "vehicle_control/px4_adapter.hpp"

namespace vehicle_control
{

TEST(Px4Adapter, PublishesCompleteOrbitCommandParameters)
{
  rclcpp::init(0, nullptr);
  {
    const std::shared_ptr<rclcpp::Node> node = std::make_shared<rclcpp::Node>(
      "px4_orbit_command_test");
    Px4Adapter adapter(*node, "/fmu", 7);
    std::vector<px4_msgs::msg::VehicleCommand> published_commands;
    const rclcpp::QoS command_qos =
      rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().transient_local();
    const rclcpp::Subscription<px4_msgs::msg::VehicleCommand>::SharedPtr command_subscription =
      node->create_subscription<px4_msgs::msg::VehicleCommand>(
      "/fmu/in/vehicle_command", command_qos,
      [&published_commands](const px4_msgs::msg::VehicleCommand & message) {
        published_commands.push_back(message);
      });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    const std::chrono::steady_clock::time_point connection_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (command_subscription->get_publisher_count() == 0U &&
      std::chrono::steady_clock::now() < connection_deadline)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_EQ(1U, command_subscription->get_publisher_count());

    const GlobalPosition center{42.1, -71.2, 125.5};
    const std::uint64_t generation = adapter.publish_orbit_command(-6.0, 1.25F, 0, center, 9876);
    static_cast<void>(generation);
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
    executor.remove_node(node);
  }
  rclcpp::shutdown();
}

TEST(Px4Adapter, AcceptsAcknowledgementWithoutExternalFlagForMatchingClient)
{
  rclcpp::init(0, nullptr);
  {
    const std::shared_ptr<rclcpp::Node> node = std::make_shared<rclcpp::Node>("px4_adapter_test");
    Px4Adapter adapter(*node, "/fmu", 1);
    const rclcpp::QoS acknowledgement_qos =
      rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().transient_local();
    const rclcpp::Publisher<px4_msgs::msg::VehicleCommandAck>::SharedPtr acknowledgement_publisher =
      node->create_publisher<px4_msgs::msg::VehicleCommandAck>(
      "/fmu/out/vehicle_command_ack", acknowledgement_qos);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    const std::uint32_t command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE;
    const std::uint64_t generation = adapter.publish_vehicle_command(command, 1.0F, 6.0F, 1);
    const std::chrono::steady_clock::time_point connection_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (acknowledgement_publisher->get_subscription_count() == 0U &&
      std::chrono::steady_clock::now() < connection_deadline)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_EQ(1U, acknowledgement_publisher->get_subscription_count());

    px4_msgs::msg::VehicleCommandAck acknowledgement{};
    acknowledgement.timestamp = 10U;
    acknowledgement.command = command;
    acknowledgement.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
    acknowledgement.result_param1 = 3U;
    acknowledgement.result_param2 = -17;
    acknowledgement.target_system = 1U;
    acknowledgement.target_component = 1U;
    acknowledgement.from_external = false;
    acknowledgement_publisher->publish(acknowledgement);

    const std::chrono::steady_clock::time_point ignored_ack_deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
    while (std::chrono::steady_clock::now() < ignored_ack_deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_FALSE(adapter.acknowledgement_after(command, generation).has_value());

    acknowledgement.target_system = 255U;
    acknowledgement.target_component = 1U;
    acknowledgement_publisher->publish(acknowledgement);

    std::optional<CommandAcknowledgement> received_acknowledgement;
    const std::chrono::steady_clock::time_point acknowledgement_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!received_acknowledgement.has_value() &&
      std::chrono::steady_clock::now() < acknowledgement_deadline)
    {
      executor.spin_some();
      received_acknowledgement = adapter.acknowledgement_after(command, generation);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    ASSERT_TRUE(received_acknowledgement.has_value());
    EXPECT_EQ(command, received_acknowledgement->command);
    EXPECT_EQ(px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED,
      received_acknowledgement->result);
    EXPECT_EQ(3U, received_acknowledgement->result_parameter_1);
    EXPECT_EQ(-17, received_acknowledgement->result_parameter_2);

    acknowledgement_publisher->publish(acknowledgement);
    const std::chrono::steady_clock::time_point replay_deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (std::chrono::steady_clock::now() < replay_deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_FALSE(adapter.acknowledgement_after(command, received_acknowledgement->generation));
    executor.remove_node(node);
  }
  rclcpp::shutdown();
}

TEST(Px4Adapter, ConvertsOptionalEnuYawToNedSetpointYaw)
{
  rclcpp::init(0, nullptr);
  {
    const std::shared_ptr<rclcpp::Node> node = std::make_shared<rclcpp::Node>(
      "px4_yaw_setpoint_test");
    Px4Adapter adapter(*node, "/fmu", 1);
    std::vector<px4_msgs::msg::TrajectorySetpoint> published_setpoints;
    const rclcpp::QoS setpoint_qos =
      rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().transient_local();
    const rclcpp::Subscription<px4_msgs::msg::TrajectorySetpoint>::SharedPtr setpoint_subscription =
      node->create_subscription<px4_msgs::msg::TrajectorySetpoint>(
      "/fmu/in/trajectory_setpoint", setpoint_qos,
      [&published_setpoints](const px4_msgs::msg::TrajectorySetpoint & message) {
        published_setpoints.push_back(message);
      });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    const std::chrono::steady_clock::time_point connection_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (setpoint_subscription->get_publisher_count() == 0U &&
      std::chrono::steady_clock::now() < connection_deadline)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_EQ(1U, setpoint_subscription->get_publisher_count());

    adapter.publish_position_setpoint({2.0, 3.0, 4.0}, 1000, 0.0);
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

    adapter.publish_position_setpoint({2.0, 3.0, 4.0}, 2000, std::nullopt);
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
    const std::function<void(float)> publish_and_wait = [&](const float north_m) {
        position.x = north_m;
        position.timestamp += 10000U;
        position.timestamp_sample = position.timestamp;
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
    EXPECT_GT(initial_revision, 0U);
    publish_and_wait(2.0F);
    EXPECT_EQ(adapter.telemetry().local_frame_revision, initial_revision);
    position.ref_lon += 0.001;
    position.ref_timestamp = 2;
    publish_and_wait(3.0F);
    EXPECT_EQ(adapter.telemetry().local_frame_revision, initial_revision + 1U);
    ++position.xy_reset_counter;
    publish_and_wait(4.0F);
    EXPECT_EQ(adapter.telemetry().local_frame_revision, initial_revision + 2U);
    EXPECT_DOUBLE_EQ(adapter.telemetry().reference_longitude_deg, position.ref_lon);

    const VehicleTelemetry last = adapter.telemetry();
    position.x = 50.0F;
    ++position.timestamp;
    publisher->publish(position);
    const std::chrono::steady_clock::time_point replay_deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (std::chrono::steady_clock::now() < replay_deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_EQ(adapter.telemetry().source_sample_time_usec, last.source_sample_time_usec);
    EXPECT_EQ(adapter.telemetry().position_received, last.position_received);
    EXPECT_DOUBLE_EQ(adapter.telemetry().position_enu[1], 4.0);
    EXPECT_TRUE(geographic_position(last).has_value());
    executor.remove_node(node);
  }
  rclcpp::shutdown();
}

TEST(Px4Adapter, ConfirmsMatchingStatusAndFencesAStaleSourceEpoch)
{
  using Status = px4_msgs::msg::VehicleStatus;
  using Clock = std::chrono::steady_clock;

  rclcpp::init(0, nullptr);
  {
    const std::shared_ptr<rclcpp::Node> node = std::make_shared<rclcpp::Node>("status_epoch_test");
    Px4Adapter adapter(*node, "/epoch/fmu", 7, std::chrono::milliseconds(300));
    const rclcpp::Publisher<Status>::SharedPtr publisher = node->create_publisher<Status>(
      "/epoch/fmu/out/vehicle_status_v1",
      rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().transient_local());
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    const std::function<void(std::chrono::milliseconds)> poll =
      [&executor](const std::chrono::milliseconds period) {
        const Clock::time_point deadline = Clock::now() + period;
        while (Clock::now() < deadline) {
          executor.spin_some();
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
      };
    const Clock::time_point connection_deadline = Clock::now() + std::chrono::seconds(2);
    while (publisher->get_subscription_count() == 0U && Clock::now() < connection_deadline) {
      poll(std::chrono::milliseconds(20));
    }

    ASSERT_EQ(publisher->get_subscription_count(), 1U);
    Status status{};
    status.pre_flight_checks_pass = true;
    status.arming_state = Status::ARMING_STATE_DISARMED;
    status.nav_state = Status::NAVIGATION_STATE_MANUAL;
    status.system_id = 1U;
    status.component_id = 1U;
    status.timestamp = 100000U;
    publisher->publish(status);
    poll(std::chrono::milliseconds(40));
    EXPECT_FALSE(adapter.telemetry().has_status);

    status.system_id = 7U;
    publisher->publish(status);
    poll(std::chrono::milliseconds(40));
    EXPECT_FALSE(adapter.telemetry().has_status);

    status.timestamp += 40000U;
    publisher->publish(status);
    poll(std::chrono::milliseconds(40));
    const VehicleTelemetry established = adapter.telemetry();
    ASSERT_TRUE(established.has_status);
    EXPECT_TRUE(established.preflight_checks_pass);
    EXPECT_NE(established.source_epoch, 0U);

    poll(std::chrono::milliseconds(350));
    status.timestamp = 40000U;
    publisher->publish(status);
    poll(std::chrono::milliseconds(40));
    EXPECT_EQ(adapter.telemetry().source_epoch, established.source_epoch);

    status.timestamp += 40000U;
    publisher->publish(status);
    poll(std::chrono::milliseconds(40));
    EXPECT_GT(adapter.telemetry().source_epoch, established.source_epoch);
    EXPECT_FALSE(adapter.telemetry().has_land_state);
    EXPECT_FALSE(adapter.telemetry().has_position);
    executor.remove_node(node);
  }
  rclcpp::shutdown();
}

}  // namespace vehicle_control
