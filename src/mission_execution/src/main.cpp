// Copyright 2026 DroneSwarming maintainers.
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <exception>
#include <memory>
#include <stdexcept>
#include <thread>

#include "mission_execution/mission_execution_node.hpp"

namespace
{

constexpr std::chrono::milliseconds stop_poll_interval(50);
std::atomic<bool> stop_requested{false};
static_assert(std::atomic<bool>::is_always_lock_free);

/// Records a process stop request without touching the ROS context.
void request_stop(int) noexcept
{
  stop_requested.store(true, std::memory_order_relaxed);
}

}  // namespace

/// Starts the mission-execution node and its ROS executor.
int main(int argc, char ** argv)
{
  try {
    if (std::signal(SIGINT, request_stop) == SIG_ERR ||
      std::signal(SIGTERM, request_stop) == SIG_ERR)
    {
      throw std::runtime_error("Could not install executor shutdown signal handlers");
    }
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    if (!stop_requested.load()) {
      std::shared_ptr<mission_execution::MissionExecutionNode> node =
        std::make_shared<mission_execution::MissionExecutionNode>();
      rclcpp::executors::MultiThreadedExecutor executor(
        rclcpp::ExecutorOptions(), 3, false, stop_poll_interval);
      executor.add_node(node);
      std::atomic<bool> spin_finished{false};
      std::exception_ptr spin_failure;
      std::thread spin_thread([&executor, &spin_finished, &spin_failure]() {
        try {
          if (!stop_requested.load()) {
            executor.spin();
          }
        } catch (...) {
          spin_failure = std::current_exception();
        }
        spin_finished.store(true);
      });
      std::exception_ptr stop_failure;
      try {
        while (!stop_requested.load() && !spin_finished.load()) {
          std::this_thread::sleep_for(stop_poll_interval);
        }
        node->stop();
      } catch (...) {
        stop_failure = std::current_exception();
      }
      while (!executor.is_spinning() && !spin_finished.load()) {
        std::this_thread::sleep_for(stop_poll_interval);
      }
      try {
        executor.cancel();
      } catch (...) {
        if (!stop_failure) {
          stop_failure = std::current_exception();
        }
      }
      spin_thread.join();
      if (spin_failure || stop_failure) {
        std::rethrow_exception(spin_failure ? spin_failure : stop_failure);
      }
      executor.remove_node(node);
    }
    rclcpp::shutdown();
    return EXIT_SUCCESS;
  } catch (const std::exception & exception) {
    RCLCPP_ERROR(rclcpp::get_logger("mission_execution"), "%s", exception.what());
  } catch (...) {
    RCLCPP_ERROR(rclcpp::get_logger("mission_execution"), "Unexpected executor exception");
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return EXIT_FAILURE;
}
