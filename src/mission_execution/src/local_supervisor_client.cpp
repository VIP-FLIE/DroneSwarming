// Copyright 2026 DroneSwarming maintainers.
#include "mission_execution/local_supervisor_client.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <limits>
#include <utility>

#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

namespace mission_execution
{
namespace
{

namespace supervision = swarm_interfaces::local_supervision;
constexpr std::chrono::milliseconds response_timeout(125);
constexpr mode_t directory_permissions = 0700;
constexpr mode_t permission_bits = 0777;

/// Checks the endpoint directory and socket against the local service UID.
bool is_private_socket(const std::string & path)
{
  const std::filesystem::path parent = std::filesystem::path(path).parent_path();
  struct stat directory_status {};
  struct stat socket_status {};
  return lstat(parent.c_str(), &directory_status) == 0 && S_ISDIR(directory_status.st_mode) &&
         directory_status.st_uid == geteuid() &&
         (directory_status.st_mode & permission_bits) == directory_permissions &&
         lstat(path.c_str(), &socket_status) == 0 && S_ISSOCK(socket_status.st_mode) &&
         socket_status.st_uid == geteuid();
}

/// Waits for one socket event before the local bounded response deadline.
bool wait_for_socket(
  const int descriptor, const short event, const supervision::Clock::time_point deadline)
{
  for (supervision::Clock::time_point now = supervision::Clock::now(); now < deadline;
    now = supervision::Clock::now())
  {
    struct pollfd descriptor_status {descriptor, event, 0};
    const std::chrono::milliseconds remaining =
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now);
    const int timeout_ms = static_cast<int>(std::clamp(
        remaining, std::chrono::milliseconds(1), response_timeout).count());
    const int ready = poll(&descriptor_status, 1, timeout_ms);
    if (ready < 0 && errno == EINTR) {
      continue;
    }
    return ready == 1 && (descriptor_status.revents & event) != 0 &&
           (descriptor_status.revents & (POLLERR | POLLHUP | POLLNVAL)) == 0;
  }
  return false;
}

}  // namespace

LocalSupervisorClient::LocalSupervisorClient(std::string socket_path)
: socket_path_(std::move(socket_path))
{
}

LocalSupervisorClient::~LocalSupervisorClient()
{
  close_locked();
}

bool LocalSupervisorClient::prepare()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (descriptor_ >= 0) {
    struct pollfd status {descriptor_, POLLIN, 0};
    if (poll(&status, 1, 0) == 0) {
      return true;
    }
    close_locked();
  }
  return connect_locked();
}

bool LocalSupervisorClient::connect_locked()
{
  struct sockaddr_un address {};
  if (socket_path_.empty() || socket_path_.front() != '/' ||
    socket_path_.size() >= sizeof(address.sun_path) ||
    socket_path_.find('\0') != std::string::npos || !is_private_socket(socket_path_) ||
    connection_id_ == std::numeric_limits<std::uint64_t>::max())
  {
    return false;
  }
  address.sun_family = AF_UNIX;
  std::memcpy(address.sun_path, socket_path_.c_str(), socket_path_.size() + 1U);
  descriptor_ = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (descriptor_ < 0) {
    return false;
  }
  // The socket API takes the common address type for a Unix address.
  if (connect(descriptor_, reinterpret_cast<const struct sockaddr *>(&address), sizeof(address)) != 0) {
    close_locked();
    return false;
  }
  struct ucred peer {};
  socklen_t peer_size = sizeof(peer);
  if (getsockopt(descriptor_, SOL_SOCKET, SO_PEERCRED, &peer, &peer_size) != 0 ||
    peer_size != sizeof(peer) || peer.uid != geteuid() || peer.pid <= 0)
  {
    close_locked();
    return false;
  }
  ++connection_id_;
  return true;
}

std::optional<supervision::Response> LocalSupervisorClient::exchange_locked(
  const supervision::Operation operation, const supervision::GoalId & goal,
  const std::uint64_t controller_epoch)
{
  if (sequence_ == std::numeric_limits<std::uint64_t>::max()) {
    close_locked();
    return std::nullopt;
  }
  ++sequence_;
  const supervision::RequestFrame request =
    supervision::encode(supervision::Request{operation, sequence_, goal});
  const supervision::Clock::time_point deadline = supervision::Clock::now() + response_timeout;
  if (!wait_for_socket(descriptor_, POLLOUT, deadline) || send(
      descriptor_, request.data(), request.size(), MSG_NOSIGNAL) !=
    static_cast<ssize_t>(request.size()) || !wait_for_socket(descriptor_, POLLIN, deadline))
  {
    close_locked();
    return std::nullopt;
  }
  supervision::ResponseFrame response_frame{};
  const ssize_t received = recv(descriptor_, response_frame.data(), response_frame.size(), MSG_TRUNC);
  const std::optional<supervision::Response> response = received > 0 ?
    supervision::decode(response_frame, static_cast<std::size_t>(received)) : std::nullopt;
  if (!response || response->sequence != sequence_ || response->controller_epoch != controller_epoch ||
    supervision::Clock::now() >= deadline)
  {
    close_locked();
    return std::nullopt;
  }
  return response;
}

SupervisorClaim LocalSupervisorClient::claim(
  const supervision::GoalId & goal, const std::uint64_t controller_epoch)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (controller_epoch == 0U || goal == supervision::GoalId{} || descriptor_ < 0)
  {
    return SupervisorClaim::Failed;
  }
  const supervision::Clock::time_point started_at = supervision::Clock::now();
  const std::optional<supervision::Response> response =
    exchange_locked(supervision::Operation::Claim, goal, controller_epoch);
  if (response && response->phase == supervision::Phase::Pending) {
    return SupervisorClaim::Pending;
  }
  if (!response || response->phase != supervision::Phase::Owned) {
    close_locked();
    return SupervisorClaim::Failed;
  }
  lease_ = supervision::Lease{
    connection_id_, goal, controller_epoch, started_at + supervision::lease_duration};
  return SupervisorClaim::Owned;
}

bool LocalSupervisorClient::renew(const std::uint64_t observed_controller_epoch)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!lease_) {
    return true;
  }
  const supervision::Lease old_lease = *lease_;
  const supervision::Clock::time_point started_at = supervision::Clock::now();
  if (!supervision::is_lease_current(
      old_lease, connection_id_, observed_controller_epoch, started_at))
  {
    close_locked();
    return false;
  }
  const std::optional<supervision::Response> response =
    exchange_locked(supervision::Operation::Renew, old_lease.goal, old_lease.controller_epoch);
  if (!response || (response->phase != supervision::Phase::Owned &&
    response->phase != supervision::Phase::Retained))
  {
    close_locked();
    return false;
  }
  lease_->expires_at = started_at + supervision::lease_duration;
  return true;
}

bool LocalSupervisorClient::owns(
  const supervision::GoalId & goal, const std::uint64_t controller_epoch) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return lease_ && lease_->goal == goal &&
         supervision::is_lease_current(*lease_, connection_id_, controller_epoch, supervision::Clock::now());
}

void LocalSupervisorClient::release()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!lease_) {
    return;
  }
  const supervision::Lease old_lease = *lease_;
  const std::optional<supervision::Response> response =
    exchange_locked(supervision::Operation::Release, old_lease.goal, old_lease.controller_epoch);
  if (!response || response->phase != supervision::Phase::Released) {
    close_locked();
  }
  lease_.reset();
}

void LocalSupervisorClient::close()
{
  std::lock_guard<std::mutex> lock(mutex_);
  close_locked();
}

void LocalSupervisorClient::close_locked() noexcept
{
  if (descriptor_ >= 0) {
    ::close(descriptor_);
    descriptor_ = -1;
  }
  sequence_ = 0;
  lease_.reset();
}

}  // namespace mission_execution
