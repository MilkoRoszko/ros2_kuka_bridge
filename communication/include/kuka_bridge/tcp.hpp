// Thin RAII wrappers around POSIX TCP sockets (Linux).
#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <string_view>

namespace kuka_bridge::tcp {

class Socket {
 public:
  Socket() = default;
  explicit Socket(int fd) : fd_(fd) {}
  ~Socket() { close(); }
  Socket(Socket&& other) noexcept : fd_(other.release()) {}
  Socket& operator=(Socket&& other) noexcept;
  Socket(const Socket&) = delete;
  Socket& operator=(const Socket&) = delete;

  bool valid() const { return fd_ >= 0; }
  int fd() const { return fd_; }
  int release() {
    const int fd = fd_;
    fd_ = -1;
    return fd;
  }
  void close();
  // Wakes up any thread blocked in poll()/recv() on this socket.
  void shutdown();

 private:
  int fd_ = -1;
};

// Connects with a timeout. Enables TCP_NODELAY and SO_KEEPALIVE.
// Returns an invalid socket and fills `error` on failure.
Socket connect(const std::string& host, std::uint16_t port, std::chrono::milliseconds timeout,
               std::string* error);

// Sends all bytes (handles partial writes, never raises SIGPIPE).
bool sendAll(int fd, std::string_view data, std::chrono::milliseconds timeout, std::string* error);

enum class WaitResult { Ready, Timeout, Error };
WaitResult waitReadable(int fd, std::chrono::milliseconds timeout);

// Listening socket used by the simulator / tests.
class Listener {
 public:
  // port 0 = pick a free ephemeral port (see port()).
  bool open(const std::string& bind_address, std::uint16_t port, std::string* error);
  // Waits up to `timeout` for a client. Returns an invalid socket on timeout.
  Socket accept(std::chrono::milliseconds timeout, std::string* peer = nullptr);
  std::uint16_t port() const { return port_; }
  void close() { socket_.close(); }
  bool valid() const { return socket_.valid(); }

 private:
  Socket socket_;
  std::uint16_t port_ = 0;
};

}  // namespace kuka_bridge::tcp
