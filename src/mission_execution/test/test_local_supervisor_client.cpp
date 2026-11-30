// Copyright 2026 DroneSwarming maintainers.
#include <array>
#include <cstdlib>
#include <cstring>
#include <future>
#include <optional>
#include <string>

#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <gtest/gtest.h>

#include "mission_execution/local_supervisor_client.hpp"

namespace mission_execution
{
namespace
{

namespace supervision = swarm_interfaces::local_supervision;
constexpr supervision::GoalId goal{0x2e, 0x03};
constexpr supervision::GoalId other_goal{0xe2};
constexpr std::uint64_t epoch = 9;
constexpr int peer_timeout_ms = 1000;

/// Waits for a test packet or EOF with a watchdog independent of the client.
bool has_input(const int descriptor)
{
  struct pollfd status {descriptor, POLLIN, 0};
  return poll(&status, 1, peer_timeout_ms) == 1;
}

/// Receives the next client packet exactly as a controller would.
std::optional<supervision::Request> read_request(const int descriptor)
{
  supervision::RequestFrame request{};
  if (!has_input(descriptor)) {
    return std::nullopt;
  }
  const ssize_t received = recv(descriptor, request.data(), request.size(), MSG_TRUNC);
  return received > 0 ?
    supervision::decode(request, static_cast<std::size_t>(received)) : std::nullopt;
}

/// Responds with one controller acknowledgement.
bool send_response(const int descriptor, const supervision::Response & response)
{
  const supervision::ResponseFrame frame = supervision::encode(response);
  return send(descriptor, frame.data(), frame.size(), MSG_NOSIGNAL) ==
         static_cast<ssize_t>(frame.size());
}

class SupervisorPeer : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char directory_template[] = "/tmp/drone-supervisor-test-XXXXXX";
    const char * const directory = mkdtemp(directory_template);
    ASSERT_NE(directory, nullptr);
    directory_ = directory;
    path_ = directory_ + "/controller.sock";
    struct sockaddr_un address {};
    ASSERT_LT(path_.size(), sizeof(address.sun_path));
    address.sun_family = AF_UNIX;
    std::memcpy(address.sun_path, path_.c_str(), path_.size() + 1U);
    listener_ = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
    ASSERT_GE(listener_, 0);
    ASSERT_EQ(bind(
        listener_, reinterpret_cast<const struct sockaddr *>(&address), sizeof(address)), 0);
    ASSERT_EQ(listen(listener_, 1), 0);
  }

  void TearDown() override
  {
    if (listener_ >= 0) {
      close(listener_);
    }
    if (!path_.empty()) {
      unlink(path_.c_str());
      rmdir(directory_.c_str());
    }
  }

  /// Accepts a client with a bounded wait.
  int accept_client() const
  {
    return has_input(listener_) ? accept(listener_, nullptr, nullptr) : -1;
  }

  std::string directory_;
  std::string path_;
  int listener_{-1};
};

TEST_F(SupervisorPeer, ClaimRenewAndReleaseShareOneConnection)
{
  std::future<bool> peer = std::async(std::launch::async, [this]() {
      const int descriptor = accept_client();
      if (descriptor < 0) {
        return false;
      }
      constexpr std::array<supervision::Operation, 4> expected_operations{
        supervision::Operation::Claim, supervision::Operation::Claim,
        supervision::Operation::Renew, supervision::Operation::Release};
      constexpr std::array<supervision::Phase, 4> phases{
        supervision::Phase::Pending, supervision::Phase::Owned,
        supervision::Phase::Retained, supervision::Phase::Released};
      bool passed = true;
      for (std::size_t index = 0; index < phases.size() && passed; ++index) {
        const std::optional<supervision::Request> request = read_request(descriptor);
        passed = request && request->goal == goal && request->sequence == index + 1U &&
          request->operation == expected_operations[index] &&
          send_response(descriptor, {phases[index], request->sequence, epoch});
      }
      if (passed) {
        std::uint8_t unexpected = 0;
        passed = has_input(descriptor) && recv(descriptor, &unexpected, sizeof(unexpected), 0) == 0;
      }
      close(descriptor);
      return passed;
    });
  LocalSupervisorClient client(path_);
  ASSERT_TRUE(client.prepare());
  EXPECT_EQ(client.claim(goal, epoch), SupervisorClaim::Pending);
  EXPECT_FALSE(client.owns(goal, epoch));
  EXPECT_EQ(client.claim(goal, epoch), SupervisorClaim::Owned);
  EXPECT_TRUE(client.owns(goal, epoch));
  EXPECT_FALSE(client.owns(other_goal, epoch));
  EXPECT_FALSE(client.owns(goal, epoch + 1U));
  EXPECT_TRUE(client.renew(epoch));
  client.release();
  EXPECT_FALSE(client.owns(goal, epoch));
  client.close();
  EXPECT_TRUE(peer.get());
}

TEST_F(SupervisorPeer, MissingRenewalReplyDropsTheConnection)
{
  std::future<bool> peer = std::async(std::launch::async, [this]() {
      const int descriptor = accept_client();
      if (descriptor < 0) {
        return false;
      }
      const std::optional<supervision::Request> claim = read_request(descriptor);
      const bool granted = claim &&
        send_response(descriptor, {supervision::Phase::Owned, claim->sequence, epoch});
      const std::optional<supervision::Request> renewal = granted ?
        read_request(descriptor) : std::nullopt;
      std::uint8_t unexpected = 0;
      const bool closed = renewal && renewal->operation == supervision::Operation::Renew &&
        has_input(descriptor) && recv(descriptor, &unexpected, sizeof(unexpected), 0) == 0;
      close(descriptor);
      return closed;
    });
  LocalSupervisorClient client(path_);
  ASSERT_TRUE(client.prepare());
  EXPECT_EQ(client.claim(goal, epoch), SupervisorClaim::Owned);
  EXPECT_FALSE(client.renew(epoch));
  EXPECT_FALSE(client.owns(goal, epoch));
  EXPECT_TRUE(peer.get());
}

TEST_F(SupervisorPeer, MismatchedSequenceClosesWithoutGrantingAuthority)
{
  std::future<bool> peer = std::async(std::launch::async, [this]() {
      const int descriptor = accept_client();
      if (descriptor < 0) {
        return false;
      }
      const std::optional<supervision::Request> request = read_request(descriptor);
      const bool sent = request &&
        send_response(descriptor, {supervision::Phase::Owned, request->sequence + 1U, epoch});
      std::uint8_t unexpected = 0;
      const bool closed = sent && has_input(descriptor) &&
        recv(descriptor, &unexpected, sizeof(unexpected), 0) == 0;
      close(descriptor);
      return closed;
    });
  LocalSupervisorClient client(path_);
  ASSERT_TRUE(client.prepare());
  EXPECT_EQ(client.claim(goal, epoch), SupervisorClaim::Failed);
  EXPECT_FALSE(client.owns(goal, epoch));
  EXPECT_TRUE(peer.get());
}

TEST_F(SupervisorPeer, PublicDirectoryCannotProvideAuthority)
{
  ASSERT_EQ(chmod(directory_.c_str(), 0755), 0);
  LocalSupervisorClient client(path_);
  EXPECT_FALSE(client.prepare());
  EXPECT_EQ(client.claim(goal, epoch), SupervisorClaim::Failed);
  EXPECT_FALSE(client.owns(goal, epoch));
}

}  // namespace
}  // namespace mission_execution
