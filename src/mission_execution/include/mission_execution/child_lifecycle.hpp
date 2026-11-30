// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <optional>

#include <rclcpp_action/types.hpp>

namespace mission_execution
{

enum class ChildPhase {AwaitingAcceptance, Active, CancelRequested, Draining, Terminal, Unknown};

enum class ChildEvent
{
  Accept,
  Reject,
  RequestCancel,
  SendCancel,
  LoseContact,
  ReportTerminal,
  ReportUnknown,
};

struct ChildLifecycle
{
  rclcpp_action::GoalUUID parent_id{};
  std::optional<rclcpp_action::GoalUUID> child_id;
  ChildPhase phase{ChildPhase::AwaitingAcceptance};
};

/// Returns the next reservation state for a correlated event.
inline std::optional<ChildLifecycle> advance_child(
  ChildLifecycle state, const ChildEvent event,
  const std::optional<rclcpp_action::GoalUUID> & child_id = std::nullopt)
{
  if (state.phase == ChildPhase::Terminal) {
    return std::nullopt;
  }
  switch (event) {
    case ChildEvent::Accept:
      if (state.child_id || !child_id) {
        return std::nullopt;
      }
      state.child_id = child_id;
      state.phase = state.phase == ChildPhase::Unknown ? ChildPhase::CancelRequested :
        ChildPhase::Active;
      break;
    case ChildEvent::Reject:
      if (state.child_id) {
        return std::nullopt;
      }
      state.phase = ChildPhase::Terminal;
      break;
    case ChildEvent::RequestCancel:
      if (state.phase != ChildPhase::Active) {
        return std::nullopt;
      }
      state.phase = ChildPhase::CancelRequested;
      break;
    case ChildEvent::SendCancel:
      if (state.phase != ChildPhase::CancelRequested) {
        return std::nullopt;
      }
      state.phase = ChildPhase::Draining;
      break;
    case ChildEvent::LoseContact:
      state.phase = ChildPhase::Unknown;
      break;
    case ChildEvent::ReportTerminal:
    case ChildEvent::ReportUnknown:
      if (!child_id || state.child_id != child_id) {
        return std::nullopt;
      }
      state.phase = event == ChildEvent::ReportTerminal ? ChildPhase::Terminal :
        ChildPhase::Unknown;
      break;
  }
  return state;
}

}  // namespace mission_execution
