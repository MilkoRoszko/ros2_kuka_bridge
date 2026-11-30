#include "kuka_bridge/tcp.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace kuka_bridge::tcp {
namespace {

std::string errnoString(const char* what) { return std::string(what) + ": " + std::strerror(errno); }

bool setNonBlocking(int fd, bool enable) {
  const int flags = ::fcntl(fd, F_GETFL, 0);
  if (flags < 0) return false;
  return ::fcntl(fd, F_SETFL, enable ? (flags | O_NONBLOCK) : (flags & ~O_NONBLOCK)) == 0;
}

int pollMs(std::chrono::milliseconds t) {
  if (t.count() < 0) return 0;
  if (t.count() > 0x7fffffff) return 0x7fffffff;
  return static_cast<int>(t.count());
}

}  // namespace

Socket& Socket::operator=(Socket&& other) noexcept {
  if (this != &other) {
    close();
    fd_ = other.release();
  }
  return *this;
}

void Socket::close() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

void Socket::shutdown() {
  if (fd_ >= 0) ::shutdown(fd_, SHUT_RDWR);
}

Socket connect(const std::string& host, std::uint16_t port, std::chrono::milliseconds timeout,
               std::string* error) {
  addrinfo hints{};
  hints.ai_family = AF_INET;
  hints.ai_socktype = SOCK_STREAM;
  addrinfo* result = nullptr;
  const std::string port_str = std::to_string(port);
  const int gai = ::getaddrinfo(host.c_str(), port_str.c_str(), &hints, &result);
  if (gai != 0 || result == nullptr) {
    if (error) *error = "cannot resolve '" + host + "': " + ::gai_strerror(gai);
    return {};
  }

  Socket sock(::socket(result->ai_family, result->ai_socktype, result->ai_protocol));
  if (!sock.valid()) {
    if (error) *error = errnoString("socket");
    ::freeaddrinfo(result);
    return {};
  }
  setNonBlocking(sock.fd(), true);
  const int rc = ::connect(sock.fd(), result->ai_addr, result->ai_addrlen);
  ::freeaddrinfo(result);

  if (rc != 0) {
    if (errno != EINPROGRESS) {
      if (error) *error = errnoString("connect");
      return {};
    }
    pollfd pfd{sock.fd(), POLLOUT, 0};
    const int pr = ::poll(&pfd, 1, pollMs(timeout));
    if (pr == 0) {
      if (error) *error = "connect timeout (" + std::to_string(timeout.count()) + " ms)";
      return {};
    }
    if (pr < 0) {
      if (error) *error = errnoString("poll");
      return {};
    }
    int so_error = 0;
    socklen_t len = sizeof(so_error);
    ::getsockopt(sock.fd(), SOL_SOCKET, SO_ERROR, &so_error, &len);
    if (so_error != 0) {
      if (error) *error = std::string("connect: ") + std::strerror(so_error);
      return {};
    }
  }

  const int one = 1;
  ::setsockopt(sock.fd(), IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  ::setsockopt(sock.fd(), SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
  return sock;  // stays non-blocking; callers use poll()
}

bool sendAll(int fd, std::string_view data, std::chrono::milliseconds timeout, std::string* error) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  std::size_t sent = 0;
  while (sent < data.size()) {
    const ssize_t n = ::send(fd, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
    if (n > 0) {
      sent += static_cast<std::size_t>(n);
      continue;
    }
    if (n < 0 && errno == EINTR) continue;
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
      if (left.count() <= 0) {
        if (error) *error = "send timeout";
        return false;
      }
      pollfd pfd{fd, POLLOUT, 0};
      ::poll(&pfd, 1, pollMs(left));
      continue;
    }
    if (error) *error = errnoString("send");
    return false;
  }
  return true;
}

WaitResult waitReadable(int fd, std::chrono::milliseconds timeout) {
  pollfd pfd{fd, POLLIN, 0};
  const int pr = ::poll(&pfd, 1, pollMs(timeout));
  if (pr == 0) return WaitResult::Timeout;
  if (pr < 0) return errno == EINTR ? WaitResult::Timeout : WaitResult::Error;
  // POLLHUP/POLLERR are reported as Ready so that recv() returns 0/-1.
  return WaitResult::Ready;
}

bool Listener::open(const std::string& bind_address, std::uint16_t port, std::string* error) {
  Socket sock(::socket(AF_INET, SOCK_STREAM, 0));
  if (!sock.valid()) {
    if (error) *error = errnoString("socket");
    return false;
  }
  const int one = 1;
  ::setsockopt(sock.fd(), SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  if (::inet_pton(AF_INET, bind_address.c_str(), &addr.sin_addr) != 1) {
    if (error) *error = "invalid bind address: " + bind_address;
    return false;
  }
  if (::bind(sock.fd(), reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
    if (error) *error = errnoString(("bind " + bind_address + ":" + std::to_string(port)).c_str());
    return false;
  }
  if (::listen(sock.fd(), 1) != 0) {
    if (error) *error = errnoString("listen");
    return false;
  }
  socklen_t len = sizeof(addr);
  ::getsockname(sock.fd(), reinterpret_cast<sockaddr*>(&addr), &len);
  port_ = ntohs(addr.sin_port);
  socket_ = std::move(sock);
  return true;
}

Socket Listener::accept(std::chrono::milliseconds timeout, std::string* peer) {
  if (!socket_.valid() || waitReadable(socket_.fd(), timeout) != WaitResult::Ready) return {};
  sockaddr_in addr{};
  socklen_t len = sizeof(addr);
  Socket client(::accept(socket_.fd(), reinterpret_cast<sockaddr*>(&addr), &len));
  if (!client.valid()) return {};
  setNonBlocking(client.fd(), true);
  const int one = 1;
  ::setsockopt(client.fd(), IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  if (peer) {
    char buf[INET_ADDRSTRLEN] = {};
    ::inet_ntop(AF_INET, &addr.sin_addr, buf, sizeof(buf));
    *peer = std::string(buf) + ":" + std::to_string(ntohs(addr.sin_port));
  }
  return client;
}

}  // namespace kuka_bridge::tcp
