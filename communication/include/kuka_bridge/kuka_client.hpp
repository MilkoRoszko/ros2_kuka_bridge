// High-level client for the KUKA side of the bridge.
//
// Owns the two EKI channels, keeps the newest RobotState, assigns command
// ids and tracks every command until the robot reports a final status.
// No ROS and no GUI dependencies - both front-ends use this class.
//
// Threading: all public methods are thread-safe. Callbacks are invoked from
// the internal channel threads and must return quickly. Inside a callback
// only use the read-only getters (latestState(), recentCommands(), ...);
// do not call connect()/disconnect()/send()/abort() from a callback, queue
// the work to another thread instead.
#pragma once

#include <chrono>
#include <cstddef>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "kuka_bridge/config.hpp"
#include "kuka_bridge/eki_channel.hpp"
#include "kuka_bridge/messages.hpp"

namespace kuka_bridge {

enum class LogLevel { Debug, Info, Warn, Error };
const char* toString(LogLevel level);

enum class CommandStatus {
  Sent,      // written to the socket, no answer yet (queued on the robot)
  Accepted,  // robot started the motion
  Done,
  Rejected,  // robot refused it (limits, invalid data)
  Aborted,   // stopped by abort() or dropped from the queue
  Lost,      // connection lost before a final answer
};
const char* toString(CommandStatus status);
bool isFinal(CommandStatus status);

struct CommandRecord {
  RobotCommand command;
  CommandStatus status = CommandStatus::Sent;
  std::chrono::steady_clock::time_point sent_at;
  std::chrono::steady_clock::time_point updated_at;
  std::string detail;
};

struct SendResult {
  bool ok = false;
  int id = 0;
  std::string error;
  explicit operator bool() const { return ok; }
};

class KukaClient {
 public:
  using StateCallback = std::function<void(const RobotState&)>;
  using CommandCallback = std::function<void(const CommandRecord&)>;
  using LogCallback = std::function<void(LogLevel, const std::string&)>;
  using ConnectionCallback = std::function<void(bool state_connected, bool command_connected)>;

  explicit KukaClient(BridgeConfig config = {});
  ~KukaClient();
  KukaClient(const KukaClient&) = delete;
  KukaClient& operator=(const KukaClient&) = delete;

  // --- lifecycle ---------------------------------------------------------
  void connect();     // starts both channels (they reconnect automatically)
  void disconnect();  // stops both channels, pending commands become Lost
  bool running() const;

  BridgeConfig config() const;
  // Only allowed while disconnected. Returns false otherwise.
  bool setConfig(const BridgeConfig& config);

  // --- status ------------------------------------------------------------
  ChannelState stateChannelState() const;
  ChannelState commandChannelState() const;
  bool isConnected() const;   // both channels connected
  bool isStateFresh() const;  // a state arrived within state_timeout_ms
  std::optional<RobotState> latestState() const;
  std::chrono::milliseconds stateAge() const;  // max() if never received
  double stateRateHz() const;
  EkiChannel::Stats stateChannelStats() const;
  EkiChannel::Stats commandChannelStats() const;

  // --- commands ----------------------------------------------------------
  // tool/base default to config().default_tool / default_base.
  SendResult moveAxisPtp(const AxisArray& axes_deg, double velocity_percent,
                         std::optional<int> tool = std::nullopt, std::optional<int> base = std::nullopt);
  SendResult moveCartPtp(const Frame& pose, double velocity_percent,
                         std::optional<int> tool = std::nullopt, std::optional<int> base = std::nullopt);
  SendResult moveCartLin(const Frame& pose, double velocity_mm_s,
                         std::optional<int> tool = std::nullopt, std::optional<int> base = std::nullopt);
  // Generic entry point; command.id is assigned here.
  SendResult send(RobotCommand command);

  bool setOverride(int percent, std::string* error = nullptr);
  // Brakes the current motion and drops queued commands on the robot.
  // This is NOT a safety function - the E-stop is.
  bool abort(std::string* error = nullptr);

  std::vector<CommandRecord> recentCommands(std::size_t max_count = 100) const;
  std::size_t inflightCount() const;

  // --- callbacks (set before connect() for best results) -----------------
  void setStateCallback(StateCallback cb);
  void setCommandCallback(CommandCallback cb);
  void setLogCallback(LogCallback cb);
  void setConnectionCallback(ConnectionCallback cb);

 private:
  void onStateElement(const xml::Element& element);
  void onCommandElement(const xml::Element& element);
  void onChannelState(bool is_state_channel, ChannelState state, const std::string& detail);
  void log(LogLevel level, const std::string& message) const;
  void notifyCommand(const CommandRecord& record) const;
  void markInflight(CommandStatus status, const std::string& detail);

  mutable std::mutex config_mutex_;
  BridgeConfig config_;

  std::unique_ptr<EkiChannel> state_channel_;
  std::unique_ptr<EkiChannel> command_channel_;
  mutable std::mutex lifecycle_mutex_;

  mutable std::mutex state_mutex_;
  std::optional<RobotState> latest_state_;
  std::chrono::steady_clock::time_point last_state_time_{};
  double state_rate_hz_ = 0.0;
  ChannelState state_channel_state_ = ChannelState::Disconnected;
  ChannelState command_channel_state_ = ChannelState::Disconnected;

  mutable std::mutex command_mutex_;
  std::deque<CommandRecord> commands_;
  int next_command_id_ = 1;

  mutable std::mutex callback_mutex_;
  StateCallback state_cb_;
  CommandCallback command_cb_;
  LogCallback log_cb_;
  ConnectionCallback connection_cb_;
};

}  // namespace kuka_bridge
