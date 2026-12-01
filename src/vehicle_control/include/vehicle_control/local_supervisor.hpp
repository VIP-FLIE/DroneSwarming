// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include <swarm_interfaces/local_supervision.hpp>

namespace vehicle_control
{

/// Owns the private, nonblocking Linux socket for one authenticated local supervisor.
class LocalSupervisor
{
public:
  /// Binds a socket within an existing actor-owned directory with mode 0700.
  explicit LocalSupervisor(const std::string & path);
  /// Closes both descriptors and removes this instance's socket pathname.
  ~LocalSupervisor();

  /// Accepts an eligible peer if needed and receives at most one complete packet.
  std::optional<swarm_interfaces::local_supervision::Request> receive();
  /// Replies to the current peer or closes its connection on a send failure.
  bool respond(const swarm_interfaces::local_supervision::Response & response);
  /// Returns the current authenticated socket identity, or zero when disconnected.
  std::uint64_t connection_id() const noexcept;
  /// Closes the current peer and clears its identity.
  void disconnect() noexcept;

private:
  struct Socket;
  std::unique_ptr<Socket> socket_;
};

}  // namespace vehicle_control
