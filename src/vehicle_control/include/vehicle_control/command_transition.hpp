// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include "vehicle_control/px4_adapter.hpp"

namespace vehicle_control
{

enum class CommandOutcomeKind : std::uint8_t
{
  Unavailable,
  AlreadySatisfied,
  Rejected,
  Confirmed,
  AcceptedUnconfirmed,
  InProgressUnconfirmed,
  Unknown
};

enum class CommandInterruption : std::uint8_t
{
  None,
  Canceled,
  AuthorityLost,
  ConnectionChanged,
  TelemetryUnavailable,
  Takeover,
  Failsafe
};

/// A reported command result and any independent effect or interruption evidence.
struct CommandOutcome
{
  CommandOutcomeKind kind;
  CommandInterruption interruption{CommandInterruption::None};
  std::optional<CommandAcknowledgement> acknowledgement{};

  /// Indicates an observed postcondition and uninterrupted operation ownership.
  bool succeeded() const;
  /// Indicates a sent command whose physical effect remains unknown.
  bool has_uncertain_effect() const;
};

/// Current state and ownership evidence from one controller poll.
struct CommandObservation
{
  std::chrono::steady_clock::time_point now;
  const VehicleTelemetry & telemetry;
  bool has_postcondition;
  bool has_authority;
  bool is_canceled;
};

/// Decides whether to continue waiting or finish an already-published exchange.
std::optional<CommandOutcome> evaluate_command_transition(
  const CommandExchange & exchange, const CommandObservation & observation,
  const std::optional<CommandAcknowledgement> & acknowledgement);

}  // namespace vehicle_control
