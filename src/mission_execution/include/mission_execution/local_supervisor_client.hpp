// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

#include <swarm_interfaces/local_supervision.hpp>

namespace mission_execution
{

enum class SupervisorClaim {Pending, Owned, Failed};

/// Owns one authenticated local supervision connection and its observed lease deadline.
class LocalSupervisorClient
{
public:
  /// Records the controller endpoint. Preparation opens the connection.
  explicit LocalSupervisorClient(std::string socket_path);
  /// Withdraws supervision before releasing the socket.
  ~LocalSupervisorClient();

  /// Connects before the ROS child request can reserve an unclaimed operation.
  bool prepare();
  /// Requests permission for the exact accepted child in the observed controller epoch.
  SupervisorClaim claim(
    const swarm_interfaces::local_supervision::GoalId & goal, std::uint64_t controller_epoch);
  /// Renews the bound goal once. Loss of a valid acknowledgement closes the connection.
  bool renew(std::uint64_t observed_controller_epoch);
  /// Checks whether a matching grant is still current on the executor's steady clock.
  bool owns(
    const swarm_interfaces::local_supervision::GoalId & goal,
    std::uint64_t controller_epoch) const;
  /// Releases the existing claim, closing the connection if the response is unconfirmed.
  void release();
  /// Drops the connection and clears all local grant observations.
  void close();

private:
  /// Opens and authenticates the local socket with the client mutex held.
  bool connect_locked();
  /// Exchanges exactly one correlated packet with the client mutex held.
  std::optional<swarm_interfaces::local_supervision::Response> exchange_locked(
    swarm_interfaces::local_supervision::Operation operation,
    const swarm_interfaces::local_supervision::GoalId & goal, std::uint64_t controller_epoch);
  /// Closes the descriptor and invalidates its grant with the client mutex held.
  void close_locked() noexcept;

  const std::string socket_path_;
  mutable std::mutex mutex_;
  int descriptor_{-1};
  std::uint64_t connection_id_{0};
  std::uint64_t sequence_{0};
  std::optional<swarm_interfaces::local_supervision::Lease> lease_;
};

}  // namespace mission_execution
