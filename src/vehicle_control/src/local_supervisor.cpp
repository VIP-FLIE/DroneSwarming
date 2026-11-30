// Copyright 2026 DroneSwarming maintainers.
#include "vehicle_control/local_supervisor.hpp"

#include <cerrno>
#include <cstddef>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <system_error>

#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

namespace vehicle_control
{
namespace
{
namespace supervision = swarm_interfaces::local_supervision;
constexpr mode_t supervisor_directory_permissions = 0700;
constexpr mode_t supervisor_file_permissions = 0600;
constexpr mode_t permission_bits = 07777;
constexpr int unavailable_descriptor = -1;
constexpr int active_connection_backlog = 1;

/// Closes a descriptor when its owner leaves a scope.
class Descriptor
{
public:
  /// Starts with no owned descriptor.
  Descriptor() = default;
  /// Closes the descriptor if the owner still holds one.
  ~Descriptor() {reset(unavailable_descriptor);}
  Descriptor(const Descriptor &) = delete;
  Descriptor & operator=(const Descriptor &) = delete;

  /// Replaces the descriptor after releasing the previous one.
  void reset(const int next) noexcept
  {
    if (descriptor_ != unavailable_descriptor) {
      ::close(descriptor_);
    }
    descriptor_ = next;
  }

  /// Returns the current descriptor, or -1 when it owns none.
  int get() const noexcept {return descriptor_;}

private:
  int descriptor_{unavailable_descriptor};
};

/// Reports the Linux error with the operation that failed.
[[noreturn]] void throw_socket_error(const char * operation)
{
  throw std::system_error(errno, std::generic_category(), operation);
}

/// Constructs one bounded AF_UNIX address without truncation.
sockaddr_un make_address(const std::string & path)
{
  sockaddr_un address{};
  if (path.empty() || path.front() != '/' || path.find('\0') != std::string::npos ||
    path.size() >= sizeof(address.sun_path))
  {
    throw std::invalid_argument("local_supervisor_socket must be a bounded absolute pathname");
  }
  address.sun_family = AF_UNIX;
  std::memcpy(address.sun_path, path.c_str(), path.size() + 1U);
  return address;
}

}  // namespace

struct LocalSupervisor::Socket
{
  Descriptor directory;
  Descriptor instance_lock;
  Descriptor listener;
  Descriptor peer;
  std::string filename;
  bool owns_path{false};
  std::uint64_t latest_connection_id{0};
  std::uint64_t active_connection_id{0};

  /// Removes the bound path while the instance still holds the directory lock.
  ~Socket()
  {
    if (owns_path) {
      ::unlinkat(directory.get(), filename.c_str(), 0);
    }
  }
};

LocalSupervisor::LocalSupervisor(const std::string & path)
: socket_(std::make_unique<Socket>())
{
  const sockaddr_un configured_address = make_address(path);
  const std::size_t separator = path.find_last_of('/');
  socket_->filename = path.substr(separator + 1U);
  if (socket_->filename.empty() || socket_->filename == "." || socket_->filename == "..") {
    throw std::invalid_argument("local_supervisor_socket requires a socket filename");
  }
  const std::string parent = path.substr(0U, separator == 0U ? 1U : separator);
  socket_->directory.reset(::open(parent.c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC));
  if (socket_->directory.get() == unavailable_descriptor) {
    throw_socket_error("opening local supervision directory");
  }
  struct stat directory_status{};
  if (::fstat(socket_->directory.get(), &directory_status) != 0) {
    throw_socket_error("reading local supervision directory permissions");
  }
  if (directory_status.st_uid != ::geteuid() ||
    (directory_status.st_mode & permission_bits) != supervisor_directory_permissions)
  {
    throw std::invalid_argument("local supervision directory must be owned by the node UID and mode 0700");
  }
  const std::string lock_filename = socket_->filename + ".lock";
  socket_->instance_lock.reset(::openat(
      socket_->directory.get(), lock_filename.c_str(),
      O_RDWR | O_CREAT | O_NONBLOCK | O_NOFOLLOW | O_CLOEXEC, supervisor_file_permissions));
  if (socket_->instance_lock.get() == unavailable_descriptor) {
    throw_socket_error("opening local supervision instance lock");
  }
  struct stat lock_status{};
  if (::fstat(socket_->instance_lock.get(), &lock_status) != 0) {
    throw_socket_error("reading local supervision instance lock");
  }
  if (!S_ISREG(lock_status.st_mode) || lock_status.st_uid != ::geteuid() ||
    (lock_status.st_mode & permission_bits) != supervisor_file_permissions)
  {
    throw std::invalid_argument("local supervision lock must be an actor-owned regular file with mode 0600");
  }
  if (::flock(socket_->instance_lock.get(), LOCK_EX | LOCK_NB) != 0) {
    throw_socket_error("locking local supervision address");
  }
  struct stat prior_socket{};
  if (::fstatat(
      socket_->directory.get(), socket_->filename.c_str(), &prior_socket, AT_SYMLINK_NOFOLLOW) == 0)
  {
    if (!S_ISSOCK(prior_socket.st_mode) || prior_socket.st_uid != ::geteuid()) {
      throw std::invalid_argument("local supervision path is occupied by an unexpected file");
    }
    Descriptor probe;
    probe.reset(::socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC | SOCK_NONBLOCK, 0));
    if (probe.get() == unavailable_descriptor) {
      throw_socket_error("checking the prior local supervision socket");
    }
    if (::connect(probe.get(), reinterpret_cast<const sockaddr *>(&configured_address),
        sizeof(configured_address)) == 0 || errno != ECONNREFUSED)
    {
      throw std::runtime_error("local supervision pathname has an active or unverified listener");
    }
    if (::unlinkat(socket_->directory.get(), socket_->filename.c_str(), 0) != 0) {
      throw_socket_error("removing the stopped local supervision socket");
    }
  } else if (errno != ENOENT) {
    throw_socket_error("checking the local supervision pathname");
  }
  const sockaddr_un anchored_address = make_address(
    "/proc/self/fd/" + std::to_string(socket_->directory.get()) + "/" + socket_->filename);
  socket_->listener.reset(::socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC | SOCK_NONBLOCK, 0));
  if (socket_->listener.get() == unavailable_descriptor ||
    ::bind(socket_->listener.get(), reinterpret_cast<const sockaddr *>(&anchored_address),
      sizeof(anchored_address)) != 0)
  {
    throw_socket_error("binding the local supervision socket");
  }
  socket_->owns_path = true;
  if (::fchmodat(
      socket_->directory.get(), socket_->filename.c_str(), supervisor_file_permissions, 0) != 0 ||
    ::listen(socket_->listener.get(), active_connection_backlog) != 0)
  {
    throw_socket_error("starting the local supervision listener");
  }
}

LocalSupervisor::~LocalSupervisor() = default;

std::optional<supervision::Request> LocalSupervisor::receive()
{
  if (socket_->peer.get() == unavailable_descriptor) {
    const int accepted = ::accept4(
      socket_->listener.get(), nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
    if (accepted == unavailable_descriptor) {
      return std::nullopt;
    }
    socket_->peer.reset(accepted);
    struct ucred credentials{};
    socklen_t credential_size = sizeof(credentials);
    if (::getsockopt(accepted, SOL_SOCKET, SO_PEERCRED, &credentials, &credential_size) != 0 ||
      credential_size != sizeof(credentials) || credentials.uid != ::geteuid() ||
      credentials.pid <= 0 ||
      socket_->latest_connection_id == std::numeric_limits<std::uint64_t>::max())
    {
      disconnect();
      return std::nullopt;
    }
    socket_->active_connection_id = ++socket_->latest_connection_id;
  }
  pollfd readiness{socket_->peer.get(), POLLIN, 0};
  const int ready = ::poll(&readiness, 1U, 0);
  if (ready == 0 || (ready == -1 && errno == EINTR)) {
    return std::nullopt;
  }
  if (ready < 0 || (readiness.revents & (POLLHUP | POLLERR | POLLNVAL)) != 0) {
    disconnect();
    return std::nullopt;
  }
  supervision::RequestFrame frame{};
  const ssize_t length = ::recv(socket_->peer.get(), frame.data(), frame.size(), MSG_TRUNC);
  if (length < 0 && (errno == EAGAIN || errno == EINTR)) {
    return std::nullopt;
  }
  const std::optional<supervision::Request> request =
    length > 0 ? supervision::decode(frame, static_cast<std::size_t>(length)) : std::nullopt;
  if (!request) {
    disconnect();
  }
  return request;
}

bool LocalSupervisor::respond(const supervision::Response & response)
{
  const supervision::ResponseFrame frame = supervision::encode(response);
  const ssize_t sent = ::send(socket_->peer.get(), frame.data(), frame.size(), MSG_NOSIGNAL);
  if (sent != static_cast<ssize_t>(frame.size())) {
    disconnect();
    return false;
  }
  return true;
}

std::uint64_t LocalSupervisor::connection_id() const noexcept
{
  return socket_->active_connection_id;
}

void LocalSupervisor::disconnect() noexcept
{
  socket_->peer.reset(unavailable_descriptor);
  socket_->active_connection_id = 0;
}

}  // namespace vehicle_control
