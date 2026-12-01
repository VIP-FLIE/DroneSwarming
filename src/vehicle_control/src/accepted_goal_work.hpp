// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <exception>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

namespace vehicle_control
{

/// Runs an accepted goal, withdraws authority on failure, and releases its reservation.
/// Terminal publication can fail after the goal has already entered a terminal state.
template<
  typename Result, typename GoalHandle, typename IsStopping, typename IsContextAvailable,
  typename Withdraw, typename ReportFailure, typename Finish>
void run_accepted_goal(
  GoalHandle & handle, const std::function<void()> & job,
  const IsStopping & is_stopping, const IsContextAvailable & is_context_available,
  const Withdraw & withdraw, const ReportFailure & report_failure, const Finish & finish)
{
  const char * fallback_failure = "Vehicle worker returned without completing the goal";
  std::string failure;
  bool worker_failed = false;
  try {
    if (is_stopping()) {
      throw std::runtime_error("Vehicle controller is stopping");
    }
    job();
  } catch (const std::exception & exception) {
    worker_failed = true;
    failure = exception.what();
  } catch (...) {
    worker_failed = true;
    fallback_failure = "Vehicle worker threw a nonstandard exception";
  }
  try {
    const bool unfinished = handle.is_active();
    if (unfinished || worker_failed) {
      withdraw();
    }
    if (unfinished && is_context_available()) {
      std::shared_ptr<Result> result = std::make_shared<Result>();
      result->success = false;
      result->message = failure.empty() ? fallback_failure : std::move(failure);
      handle.abort(result);
    }
  } catch (const std::exception & exception) {
    report_failure(exception.what());
  } catch (...) {
    report_failure(nullptr);
  }
  finish();
}

}  // namespace vehicle_control
