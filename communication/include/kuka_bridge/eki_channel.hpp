// One EKI connection: TCP client + XML framing + automatic reconnect.
//
// The KRC is configured as TCP server (EXTERNAL/TYPE = Client in the EKI
// XML), so the PC always connects. Each channel owns one background thread
// that (re)connects, reads the stream and delivers complete XML elements.
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>

#include "kuka_bridge/tcp.hpp"
#include "kuka_bridge/xml.hpp"

namespace kuka_bridge {

enum class ChannelState { Disconnected, Connecting, Connected };
const char* toString(ChannelState state);

class EkiChannel {
 public:
  struct Options {
    std::string name;  // for log messages, e.g. "RosState"
    std::string host;
    std::uint16_t port = 0;
    std::chrono::milliseconds connect_timeout{2000};
    std::chrono::milliseconds reconnect_interval{1000};
    std::chrono::milliseconds send_timeout{200};
  };

  struct Stats {
    std::uint64_t rx_elements = 0;
    std::uint64_t tx_messages = 0;
    std::uint64_t parse_errors = 0;
    std::uint64_t connects = 0;
  };

  // Called from the channel thread for every complete top-level element.
  using ElementHandler = std::function<void(const xml::Element&)>;
  // Called from the channel thread on every state change; `detail` explains why.
  using StateHandler = std::function<void(ChannelState, const std::string& detail)>;

  EkiChannel(Options options, ElementHandler on_element, StateHandler on_state);
  ~EkiChannel();
  EkiChannel(const EkiChannel&) = delete;
  EkiChannel& operator=(const EkiChannel&) = delete;

  void start();
  void stop();  // blocks until the thread has finished (max ~connect_timeout)
  bool running() const { return running_; }

  // Thread-safe. Returns false if not connected or the write failed.
  bool send(std::string_view message, std::string* error = nullptr);

  ChannelState state() const { return state_; }
  Stats stats() const;
  const Options& options() const { return options_; }

 private:
  void run();
  std::string readLoop(int fd);
  void setState(ChannelState state, const std::string& detail);
  void sleepFor(std::chrono::milliseconds duration);

  Options options_;
  ElementHandler on_element_;
  StateHandler on_state_;

  std::thread thread_;
  std::atomic<bool> running_{false};
  std::atomic<ChannelState> state_{ChannelState::Disconnected};

  std::mutex socket_mutex_;  // guards socket_ for send()/close
  tcp::Socket socket_;

  std::mutex sleep_mutex_;
  std::condition_variable sleep_cv_;

  xml::StreamFramer framer_;
  std::atomic<std::uint64_t> rx_elements_{0};
  std::atomic<std::uint64_t> tx_messages_{0};
  std::atomic<std::uint64_t> parse_errors_{0};
  std::atomic<std::uint64_t> connects_{0};
};

}  // namespace kuka_bridge
