// Copyright 2026 DroneSwarming maintainers.
#include "vehicle_control/command_transition.hpp"

namespace vehicle_control
{
namespace
{
constexpr std::uint64_t unix_year_2000_us = 946684800000000ULL;

/// Requires PX4 status produced and received across the command send boundary.
bool has_new_status(const CommandExchange & exchange, const VehicleTelemetry & telemetry)
{
  const TelemetryObservation & status = telemetry.status_observation;
  const bool has_synchronized_source = status.source_timestamp_us >= unix_year_2000_us;
  const bool has_dds_timestamp = status.dds_timestamp_ns > 0;
  if (!telemetry.status_valid || status.received <= exchange.sent_at ||
    status.received >= exchange.transition_deadline ||
    status.source_timestamp_us <= exchange.preceding_status_timestamp_us ||
    (has_dds_timestamp && status.dds_timestamp_ns <= exchange.send_wall_time_ns))
  {
    return false;
  }
  if (has_synchronized_source && exchange.send_wall_time_ns > 0) {
    return status.source_timestamp_us > static_cast<std::uint64_t>(exchange.send_wall_time_ns / 1000);
  }
  return has_dds_timestamp;
}

/// Retains acknowledgment evidence when no independent effect is confirmed.
CommandOutcomeKind unconfirmed_outcome(
  const std::optional<CommandAcknowledgement> & acknowledgement)
{
  if (acknowledgement && acknowledgement->kind == CommandAcknowledgementKind::Accepted) {
    return CommandOutcomeKind::AcceptedUnconfirmed;
  }
  if (acknowledgement && acknowledgement->kind == CommandAcknowledgementKind::InProgress) {
    return CommandOutcomeKind::InProgressUnconfirmed;
  }
  if (acknowledgement && acknowledgement->kind == CommandAcknowledgementKind::Rejected &&
    !acknowledgement->is_ambiguous)
  {
    return CommandOutcomeKind::Rejected;
  }
  return CommandOutcomeKind::Unknown;
}

}  // namespace

bool CommandOutcome::succeeded() const
{
  return interruption == CommandInterruption::None &&
         (kind == CommandOutcomeKind::Confirmed || kind == CommandOutcomeKind::AlreadySatisfied);
}

bool CommandOutcome::has_uncertain_effect() const
{
  return kind == CommandOutcomeKind::AcceptedUnconfirmed ||
         kind == CommandOutcomeKind::InProgressUnconfirmed || kind == CommandOutcomeKind::Unknown;
}

std::optional<CommandOutcome> evaluate_command_transition(
  const CommandExchange & exchange, const CommandObservation & observation,
  const std::optional<CommandAcknowledgement> & acknowledgement)
{
  const VehicleTelemetry & telemetry = observation.telemetry;
  const bool is_same_connection = telemetry.connection_epoch == exchange.connection_epoch;
  const bool is_before_deadline = observation.now < exchange.transition_deadline;
  const bool has_fresh_status = is_same_connection && is_before_deadline &&
    has_new_status(exchange, telemetry);
  const bool has_confirmed_effect = has_fresh_status && observation.has_postcondition &&
    telemetry.position_valid && !telemetry.failsafe;
  CommandInterruption interruption = CommandInterruption::None;
  if (!is_same_connection) {
    interruption = CommandInterruption::ConnectionChanged;
  } else if (telemetry.failsafe) {
    interruption = CommandInterruption::Failsafe;
  } else if (observation.is_canceled) {
    interruption = CommandInterruption::Canceled;
  } else if (!telemetry.status_valid || !telemetry.position_valid || !telemetry.land_state_valid) {
    interruption = CommandInterruption::TelemetryUnavailable;
  } else if (has_fresh_status && !observation.has_postcondition &&
    telemetry.navigation_state != exchange.initial_navigation_state)
  {
    interruption = CommandInterruption::Takeover;
  } else if (!observation.has_authority || telemetry.in_transition_mode) {
    interruption = CommandInterruption::AuthorityLost;
  }
  const CommandOutcomeKind outcome = has_confirmed_effect ?
    CommandOutcomeKind::Confirmed : unconfirmed_outcome(acknowledgement);
  if (interruption != CommandInterruption::None || !is_before_deadline ||
    outcome == CommandOutcomeKind::Confirmed || outcome == CommandOutcomeKind::Rejected)
  {
    return CommandOutcome{outcome, interruption, acknowledgement};
  }
  return std::nullopt;
}

}  // namespace vehicle_control
