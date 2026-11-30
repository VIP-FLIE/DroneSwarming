// Copyright 2026 DroneSwarming maintainers.
#include <gtest/gtest.h>

#include "swarm_interfaces/local_supervision.hpp"

namespace swarm_interfaces::local_supervision
{
namespace
{

constexpr GoalId goal{0x1a, 0x7b};
constexpr GoalId successor{0x34, 0x91};
constexpr std::uint64_t connection = 3;
constexpr std::uint64_t epoch = 7;
constexpr std::uint64_t encoded_sequence = 0x0102030405060708ULL;
const Clock::time_point start{std::chrono::seconds(2)};

TEST(LocalSupervision, PacketsUseExactSizeAndNetworkByteOrder)
{
  RequestFrame request = encode(Request{Operation::Claim, encoded_sequence, goal});
  EXPECT_EQ(request.size(), 26U);
  EXPECT_EQ(request[sequence_offset], 0x01U);
  EXPECT_EQ(request[payload_offset - 1U], 0x08U);
  EXPECT_EQ(request[payload_offset], goal[0]);
  const std::optional<Request> decoded = decode(request, request.size());
  ASSERT_TRUE(decoded);
  EXPECT_EQ(decoded->operation, Operation::Claim);
  EXPECT_EQ(decoded->sequence, encoded_sequence);
  EXPECT_EQ(decoded->goal, goal);
  EXPECT_FALSE(decode(request, request.size() - 1U));
  EXPECT_FALSE(decode(request, request.size() + 1U));
  request[version_offset] = 2;
  EXPECT_FALSE(decode(request, request.size()));
  request[version_offset] = protocol_version;
  request[kind_offset] = 0xff;
  EXPECT_FALSE(decode(request, request.size()));
  request = encode(Request{Operation::Claim, 1, GoalId{}});
  EXPECT_FALSE(decode(request, request.size()));

  const ResponseFrame response = encode(Response{Phase::Owned, encoded_sequence, epoch});
  EXPECT_EQ(response.size(), 18U);
  const std::optional<Response> response_decoded = decode(response, response.size());
  ASSERT_TRUE(response_decoded);
  EXPECT_EQ(response_decoded->phase, Phase::Owned);
  EXPECT_EQ(response_decoded->sequence, encoded_sequence);
  EXPECT_EQ(response_decoded->controller_epoch, epoch);
  EXPECT_FALSE(decode(response, response.size() - 1U));
  const ResponseFrame no_epoch = encode(Response{Phase::Owned, 1, 0});
  EXPECT_FALSE(decode(no_epoch, no_epoch.size()));
}

TEST(LocalSupervision, ClaimRequiresMatchingPendingGoalAndReadiness)
{
  SessionSnapshot snapshot{connection, 0, epoch, goal, std::nullopt, false, false};
  const LeaseDecision mismatch = decide(snapshot, {Operation::Claim, 1, successor}, start);
  EXPECT_EQ(mismatch.response.phase, Phase::Denied);
  EXPECT_TRUE(mismatch.should_close);
  EXPECT_FALSE(mismatch.lease);
  const LeaseDecision pending = decide(snapshot, {Operation::Claim, 1, goal}, start);
  EXPECT_EQ(pending.response.phase, Phase::Pending);
  EXPECT_FALSE(pending.lease);
  EXPECT_FALSE(pending.should_close);
  snapshot.last_sequence = pending.response.sequence;
  snapshot.is_claim_ready = true;
  const LeaseDecision granted = decide(snapshot, {Operation::Claim, 2, goal}, start);
  EXPECT_EQ(granted.response.phase, Phase::Owned);
  ASSERT_TRUE(granted.lease);
  EXPECT_EQ(granted.lease->goal, goal);
  EXPECT_EQ(granted.lease->expires_at, start + lease_duration);
}

TEST(LocalSupervision, ExpiredAndForeignConnectionsCannotRenewOrReclaim)
{
  const Lease lease{connection, goal, epoch, start + lease_duration};
  EXPECT_TRUE(is_lease_current(lease, connection, epoch, start));
  EXPECT_FALSE(is_lease_current(lease, connection, epoch, start + lease_duration));
  EXPECT_FALSE(is_lease_current(lease, connection, epoch + 1U, start));
  const SessionSnapshot original{connection, 1, epoch, goal, lease, true, true};
  const LeaseDecision expired = decide(
    original, {Operation::Renew, 2, goal}, start + lease_duration);
  EXPECT_TRUE(expired.should_close);
  EXPECT_FALSE(expired.lease);
  EXPECT_TRUE(decide(original, {Operation::Claim, 2, goal}, start + lease_duration).should_close);

  SessionSnapshot foreign = original;
  foreign.connection_id += 1U;
  const LeaseDecision denied = decide(foreign, {Operation::Renew, 2, goal}, start);
  EXPECT_TRUE(denied.should_close);
  ASSERT_TRUE(denied.lease);
  EXPECT_EQ(denied.lease->connection_id, connection);
  EXPECT_TRUE(decide(original, {Operation::Renew, 1, goal}, start).should_close);
}

TEST(LocalSupervision, RetainedHoldRenewsReleasesAndHandsOff)
{
  const Lease lease{connection, goal, epoch, start + lease_duration};
  const Clock::time_point renewal = start + renewal_period;
  const SessionSnapshot retained{connection, 3, epoch, successor, lease, true, true};
  const LeaseDecision renewed = decide(retained, {Operation::Renew, 4, goal}, renewal);
  ASSERT_TRUE(renewed.lease);
  EXPECT_EQ(renewed.response.phase, Phase::Retained);
  EXPECT_EQ(renewed.lease->expires_at, renewal + lease_duration);
  const LeaseDecision released = decide(retained, {Operation::Release, 4, goal}, renewal);
  EXPECT_EQ(released.response.phase, Phase::Released);
  EXPECT_FALSE(released.lease);
  EXPECT_TRUE(decide(retained, {Operation::Claim, 4, goal}, renewal).should_close);
  const LeaseDecision replaced = decide(retained, {Operation::Claim, 4, successor}, renewal);
  ASSERT_TRUE(replaced.lease);
  EXPECT_EQ(replaced.lease->goal, successor);
  EXPECT_EQ(replaced.response.phase, Phase::Owned);
}

}  // namespace
}  // namespace swarm_interfaces::local_supervision
