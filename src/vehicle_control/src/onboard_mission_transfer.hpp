// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

#include <mavsdk/plugins/mission_raw/mission_raw.hpp>

namespace vehicle_control
{

inline constexpr std::chrono::milliseconds mission_protocol_poll_interval(50);
inline constexpr std::chrono::seconds mission_protocol_timeout(10);
inline constexpr std::chrono::seconds mission_transfer_drain_timeout(3);

/// Couples one SDK callback to its own result across cancellation and drain.
template<typename Result>
struct MissionTransfer
{
  std::function<void(Result)> complete;
  std::shared_future<Result> response;
};

/// Gives each operation a distinct completion source that survives late callbacks.
template<typename Result>
MissionTransfer<Result> make_mission_transfer()
{
  const std::shared_ptr<std::promise<Result>> result = std::make_shared<std::promise<Result>>();
  return {[result](Result outcome) {result->set_value(std::move(outcome));},
    result->get_future().share()};
}

/// Waits for exactly one SDK transaction and blocks replacement until late completion.
template<typename Result>
Result wait_for_transfer(
  const std::shared_future<Result> & response, const std::function<bool()> & is_cancelled,
  const std::function<mavsdk::MissionRaw::Result()> & cancel_transfer,
  std::function<bool()> & has_pending_transfer, const std::string & operation,
  const std::chrono::steady_clock::duration drain_timeout = mission_transfer_drain_timeout)
{
  using Clock = std::chrono::steady_clock;
  has_pending_transfer = [response]() {
      return response.wait_for(std::chrono::seconds::zero()) != std::future_status::ready;
    };
  const Clock::time_point deadline = Clock::now() + mission_protocol_timeout;
  while (has_pending_transfer() && !is_cancelled() && Clock::now() < deadline) {
    response.wait_for(mission_protocol_poll_interval);
  }
  if (has_pending_transfer() || is_cancelled()) {
    std::ostringstream diagnostic;
    diagnostic << operation << " interrupted or timed out";
    if (has_pending_transfer() && cancel_transfer) {
      diagnostic << ", cancellation result " << cancel_transfer();
    }
    if (response.wait_for(drain_timeout) == std::future_status::ready) {
      has_pending_transfer = {};
    } else {
      diagnostic << ", transfer outcome unconfirmed";
    }
    throw std::runtime_error(diagnostic.str());
  }
  has_pending_transfer = {};
  return response.get();
}

}  // namespace vehicle_control
