// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <atomic>
#include <cstdlib>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <swarm_interfaces/local_supervision.hpp>

namespace mission_execution::testing
{

/// Owns a synthetic local supervision peer for executor action fixtures.
class SyntheticSupervisor
{
public:
  explicit SyntheticSupervisor(const std::uint64_t epoch)
  : epoch_(epoch)
  {
    char pattern[] = "/tmp/mission-supervisor-test-XXXXXX";
    const char * const directory = mkdtemp(pattern);
    if (!directory) {
      throw std::runtime_error("Could not create a private test supervisor directory");
    }
    directory_ = directory;
    path = directory_ + "/controller.sock";
    struct sockaddr_un address {};
    address.sun_family = AF_UNIX;
    std::memcpy(address.sun_path, path.c_str(), path.size() + 1U);
    listener_ = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (listener_ < 0 || bind(
        listener_, reinterpret_cast<const struct sockaddr *>(&address), sizeof(address)) != 0 ||
      listen(listener_, 1) != 0)
    {
      cleanup();
      throw std::runtime_error("Could not listen on the test supervisor socket");
    }
    worker_ = std::thread([this]() {serve();});
  }

  ~SyntheticSupervisor()
  {
    stopping_.store(true);
    worker_.join();
    cleanup();
  }

  std::string path;

private:
  void serve()
  {
    constexpr int poll_ms = 20;
    while (!stopping_.load()) {
      struct pollfd listening {listener_, POLLIN, 0};
      if (poll(&listening, 1, poll_ms) != 1) {
        continue;
      }
      const int descriptor = accept4(listener_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
      if (descriptor >= 0) {
        serve_connection(descriptor);
        close(descriptor);
      }
    }
  }

  void serve_connection(const int descriptor)
  {
    namespace supervision = swarm_interfaces::local_supervision;
    constexpr int poll_ms = 20;
    std::uint64_t last_sequence = 0;
    std::optional<supervision::GoalId> goal;
    while (!stopping_.load()) {
      struct pollfd state {descriptor, POLLIN, 0};
      if (poll(&state, 1, poll_ms) != 1) {
        continue;
      }
      supervision::RequestFrame frame{};
      const ssize_t size = recv(descriptor, frame.data(), frame.size(), MSG_TRUNC);
      const std::optional<supervision::Request> request = size > 0 ?
        supervision::decode(frame, static_cast<std::size_t>(size)) : std::nullopt;
      if (!request || request->sequence <= last_sequence) {
        return;
      }
      last_sequence = request->sequence;
      supervision::Phase phase = supervision::Phase::Denied;
      if (request->operation == supervision::Operation::Claim) {
        goal = request->goal;
        phase = supervision::Phase::Owned;
      } else if (goal && *goal == request->goal) {
        if (request->operation == supervision::Operation::Release) {
          goal.reset();
          phase = supervision::Phase::Released;
        } else {
          phase = supervision::Phase::Retained;
        }
      }
      const supervision::ResponseFrame response =
        supervision::encode(supervision::Response{phase, last_sequence, epoch_});
      if (send(descriptor, response.data(), response.size(), MSG_NOSIGNAL) !=
        static_cast<ssize_t>(response.size()))
      {
        return;
      }
    }
  }

  void cleanup()
  {
    if (listener_ >= 0) {
      close(listener_);
    }
    unlink(path.c_str());
    rmdir(directory_.c_str());
  }

  const std::uint64_t epoch_;
  std::string directory_;
  std::atomic<bool> stopping_{false};
  int listener_{-1};
  std::thread worker_;
};

}  // namespace mission_execution::testing
