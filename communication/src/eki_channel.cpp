#include "kuka_bridge/eki_channel.hpp"

#include <sys/socket.h>

#include <cerrno>
#include <cstring>

namespace kuka_bridge {

const char* toString(ChannelState state) {
  switch (state) {
    case ChannelState::Disconnected: return "disconnected";
    case ChannelState::Connecting: return "connecting";
    case ChannelState::Connected: return "connected";
  }
  return "?";
}

EkiChannel::EkiChannel(Options options, ElementHandler on_element, StateHandler on_state)
    : options_(std::move(options)), on_element_(std::move(on_element)), on_state_(std::move(on_state)) {}

EkiChannel::~EkiChannel() { stop(); }

void EkiChannel::start() {
  if (running_.exchange(true)) return;
  thread_ = std::thread(&EkiChannel::run, this);
}

void EkiChannel::stop() {
  if (!running_.exchange(false)) {
    if (thread_.joinable()) thread_.join();
    return;
  }
  {
    std::lock_guard<std::mutex> lock(socket_mutex_);
    socket_.shutdown();
  }
  sleep_cv_.notify_all();
  if (thread_.joinable()) thread_.join();
}

bool EkiChannel::send(std::string_view message, std::string* error) {
  std::lock_guard<std::mutex> lock(socket_mutex_);
  if (!socket_.valid() || state_ != ChannelState::Connected) {
    if (error) *error = options_.name + " not connected";
    return false;
  }
  std::string err;
  if (!tcp::sendAll(socket_.fd(), message, options_.send_timeout, &err)) {
    socket_.shutdown();  // let the reader thread notice and reconnect
    if (error) *error = options_.name + ": " + err;
    return false;
  }
  ++tx_messages_;
  return true;
}

EkiChannel::Stats EkiChannel::stats() const {
  Stats s;
  s.rx_elements = rx_elements_;
  s.tx_messages = tx_messages_;
  s.parse_errors = parse_errors_;
  s.connects = connects_;
  return s;
}

void EkiChannel::setState(ChannelState state, const std::string& detail) {
  state_ = state;
  if (on_state_) {
    try {
      on_state_(state, detail);
    } catch (...) {
      // never let a user callback kill the IO thread
    }
  }
}

void EkiChannel::sleepFor(std::chrono::milliseconds duration) {
  std::unique_lock<std::mutex> lock(sleep_mutex_);
  sleep_cv_.wait_for(lock, duration, [this] { return !running_; });
}

void EkiChannel::run() {
  while (running_) {
    setState(ChannelState::Connecting,
             "connecting to " + options_.host + ":" + std::to_string(options_.port));
    std::string error;
    tcp::Socket sock = tcp::connect(options_.host, options_.port, options_.connect_timeout, &error);
    if (!running_) break;
    if (!sock.valid()) {
      setState(ChannelState::Disconnected, error);
      sleepFor(options_.reconnect_interval);
      continue;
    }

    const int fd = sock.fd();
    {
      std::lock_guard<std::mutex> lock(socket_mutex_);
      socket_ = std::move(sock);
    }
    framer_.reset();
    ++connects_;
    setState(ChannelState::Connected, "connected to " + options_.host + ":" + std::to_string(options_.port));

    const std::string reason = readLoop(fd);
    {
      std::lock_guard<std::mutex> lock(socket_mutex_);
      socket_.close();
    }
    setState(ChannelState::Disconnected, reason);
    if (running_) sleepFor(options_.reconnect_interval);
  }
  state_ = ChannelState::Disconnected;
}

std::string EkiChannel::readLoop(int fd) {
  char buffer[4096];
  while (running_) {
    const auto wait = tcp::waitReadable(fd, std::chrono::milliseconds(100));
    if (wait == tcp::WaitResult::Timeout) continue;
    if (wait == tcp::WaitResult::Error) return "poll failed";

    const ssize_t n = ::recv(fd, buffer, sizeof(buffer), 0);
    if (n == 0) return "connection closed by peer";
    if (n < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue;
      return std::string("recv: ") + std::strerror(errno);
    }

    framer_.feed(buffer, static_cast<std::size_t>(n));
    if (framer_.overflowed()) return "receive buffer overflow (no complete XML element)";

    while (auto doc = framer_.next()) {
      try {
        const xml::Element element = xml::parse(*doc);
        ++rx_elements_;
        if (on_element_) on_element_(element);
      } catch (const xml::ParseError& e) {
        ++parse_errors_;
        if (on_state_) {
          try {
            on_state_(ChannelState::Connected, std::string("parse error: ") + e.what());
          } catch (...) {
          }
        }
      } catch (...) {
        // exception escaped a user callback - ignore, keep the link alive
      }
    }
  }
  return "stopped";
}

}  // namespace kuka_bridge
