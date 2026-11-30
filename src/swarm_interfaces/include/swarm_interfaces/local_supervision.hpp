// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace swarm_interfaces::local_supervision
{

inline constexpr char socket_parameter[] = "local_supervisor_socket";
inline constexpr std::uint8_t protocol_version = 1;
inline constexpr std::size_t version_offset = 0;
inline constexpr std::size_t kind_offset = 1;
inline constexpr std::size_t sequence_offset = 2;
inline constexpr std::size_t payload_offset = sequence_offset + sizeof(std::uint64_t);
inline constexpr std::size_t goal_id_size = 16;
inline constexpr std::chrono::milliseconds lease_duration(500);
inline constexpr std::chrono::milliseconds renewal_period(100);

using Clock = std::chrono::steady_clock;
using GoalId = std::array<std::uint8_t, goal_id_size>;
using RequestFrame = std::array<std::uint8_t, payload_offset + goal_id_size>;
using ResponseFrame = std::array<std::uint8_t, payload_offset + sizeof(std::uint64_t)>;

enum class Operation : std::uint8_t {Claim = 1, Renew, Release};
enum class Phase : std::uint8_t {Denied = 1, Pending, Owned, Retained, Released};

struct Request
{
  Operation operation;
  std::uint64_t sequence;
  GoalId goal;
};

struct Response
{
  Phase phase;
  std::uint64_t sequence;
  std::uint64_t controller_epoch;
};

/// Writes an unsigned field in network byte order.
template<std::size_t Size>
inline void encode_word(
  std::array<std::uint8_t, Size> & frame, const std::size_t offset, std::uint64_t value)
{
  for (std::size_t index = offset + sizeof(value); index > offset; --index) {
    frame.at(index - 1U) = static_cast<std::uint8_t>(value & 0xffU);
    value >>= 8U;
  }
}

/// Reads an unsigned field in network byte order.
template<std::size_t Size>
inline std::uint64_t decode_word(
  const std::array<std::uint8_t, Size> & frame, const std::size_t offset)
{
  std::uint64_t value = 0;
  for (std::size_t index = offset; index < offset + sizeof(value); ++index) {
    value = (value << 8U) | frame.at(index);
  }
  return value;
}

/// Encodes one complete request packet.
inline RequestFrame encode(const Request & request)
{
  RequestFrame frame{};
  frame[version_offset] = protocol_version;
  frame[kind_offset] = static_cast<std::uint8_t>(request.operation);
  encode_word(frame, sequence_offset, request.sequence);
  std::copy(request.goal.begin(), request.goal.end(), frame.begin() + payload_offset);
  return frame;
}

/// Encodes one complete response packet.
inline ResponseFrame encode(const Response & response)
{
  ResponseFrame frame{};
  frame[version_offset] = protocol_version;
  frame[kind_offset] = static_cast<std::uint8_t>(response.phase);
  encode_word(frame, sequence_offset, response.sequence);
  encode_word(frame, payload_offset, response.controller_epoch);
  return frame;
}

/// Rejects malformed, stale-version, or wildcard goal packets before owner processing.
inline std::optional<Request> decode(const RequestFrame & frame, const std::size_t received_size)
{
  if (received_size != frame.size() || frame[version_offset] != protocol_version ||
    frame[kind_offset] < static_cast<std::uint8_t>(Operation::Claim) ||
    frame[kind_offset] > static_cast<std::uint8_t>(Operation::Release))
  {
    return std::nullopt;
  }
  Request request{static_cast<Operation>(frame[kind_offset]), decode_word(frame, sequence_offset), {}};
  std::copy(frame.begin() + payload_offset, frame.end(), request.goal.begin());
  if (request.sequence == 0U || request.goal == GoalId{}) {
    return std::nullopt;
  }
  return request;
}

/// Rejects malformed responses and responses claiming authority without a controller epoch.
inline std::optional<Response> decode(const ResponseFrame & frame, const std::size_t received_size)
{
  if (received_size != frame.size() || frame[version_offset] != protocol_version ||
    frame[kind_offset] < static_cast<std::uint8_t>(Phase::Denied) ||
    frame[kind_offset] > static_cast<std::uint8_t>(Phase::Released))
  {
    return std::nullopt;
  }
  const Response response{
    static_cast<Phase>(frame[kind_offset]), decode_word(frame, sequence_offset),
    decode_word(frame, payload_offset)};
  if (response.sequence == 0U ||
    (response.phase != Phase::Denied && response.controller_epoch == 0U))
  {
    return std::nullopt;
  }
  return response;
}

struct Lease
{
  std::uint64_t connection_id;
  GoalId goal;
  std::uint64_t controller_epoch;
  Clock::time_point expires_at;
};

struct SessionSnapshot
{
  std::uint64_t connection_id;
  std::uint64_t last_sequence;
  std::uint64_t controller_epoch;
  std::optional<GoalId> pending_goal;
  std::optional<Lease> lease;
  bool is_claim_ready;
  bool is_retained_hold;
};

struct LeaseDecision
{
  Response response;
  std::optional<Lease> lease;
  bool should_close;
};

/// Tests lease ownership and receiver-local expiry at a publication or renewal boundary.
inline bool is_lease_current(
  const Lease & lease, const std::uint64_t connection_id,
  const std::uint64_t controller_epoch, const Clock::time_point now)
{
  return connection_id != 0U && lease.connection_id == connection_id &&
         controller_epoch != 0U && lease.controller_epoch == controller_epoch &&
         now < lease.expires_at;
}

/// Proposes a lease update for one decoded request on an authenticated local connection.
/// The owner consumes a granted pending goal and revokes its operation when its socket closes.
inline LeaseDecision decide(
  const SessionSnapshot & snapshot, const Request & request, const Clock::time_point now)
{
  const bool owns_lease = snapshot.lease && snapshot.lease->connection_id == snapshot.connection_id;
  const LeaseDecision denied{
    {Phase::Denied, request.sequence, snapshot.controller_epoch},
    owns_lease ? std::nullopt : snapshot.lease, true};
  if (request.sequence <= snapshot.last_sequence || snapshot.controller_epoch == 0U ||
    snapshot.connection_id == 0U || now > Clock::time_point::max() - lease_duration ||
    (snapshot.lease && !is_lease_current(
      *snapshot.lease, snapshot.connection_id, snapshot.controller_epoch, now)))
  {
    return denied;
  }
  const Lease renewed{
    snapshot.connection_id, request.goal, snapshot.controller_epoch, now + lease_duration};
  if (request.operation == Operation::Claim) {
    if (snapshot.pending_goal != request.goal ||
      (snapshot.lease && (!snapshot.is_retained_hold || snapshot.lease->goal == request.goal)))
    {
      return denied;
    }
    if (!snapshot.is_claim_ready) {
      return {{Phase::Pending, request.sequence, snapshot.controller_epoch}, snapshot.lease, false};
    }
    return {{Phase::Owned, request.sequence, snapshot.controller_epoch}, renewed, false};
  }
  if (!snapshot.lease || snapshot.lease->goal != request.goal) {
    return denied;
  }
  if (request.operation == Operation::Release) {
    return {{Phase::Released, request.sequence, snapshot.controller_epoch}, std::nullopt, false};
  }
  if (request.operation == Operation::Renew) {
    const Phase phase = snapshot.is_retained_hold ? Phase::Retained : Phase::Owned;
    return {{phase, request.sequence, snapshot.controller_epoch}, renewed, false};
  }
  return denied;
}

}  // namespace swarm_interfaces::local_supervision
