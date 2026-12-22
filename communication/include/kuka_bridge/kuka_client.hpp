// High-level client for the KUKA side of the bridge.
//
// Owns the two EKI channels, keeps the newest RobotState, assigns command
// ids and tracks every command until the robot reports a final status.
// No ROS and no GUI dependencies - both front-ends use this class.
//
// Sequences (continuous motion): sendSequence() puts a list of commands into
// a PC-side queue. An internal thread streams them to the robot whenever
// fewer than max_inflight_commands are on the robot, so a sequence may be
// longer than the EKI memory (16 records). Every point except the last one
// is approximated (Apo > 0), the last one is always an exact stop.
//
// Threading: all public methods are thread-safe. Callbacks are invoked from
// internal threads (channel threads, the streaming thread or the caller of
// sendSequence()) and must return quickly. Inside a callback only use the
// read-only getters (latestState(), recentCommands(), ...); do not call
// connect()/disconnect()/send()/abort() from a callback, queue the work to
// another thread instead.
#pragma once

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "kuka_bridge/config.hpp"
#include "kuka_bridge/eki_channel.hpp"
#include "kuka_bridge/messages.hpp"

namespace kuka_bridge {

enum class LogLevel { Debug, Info, Warn, Error };
const char* toString(LogLevel level);

enum class CommandStatus {
  Queued,    // waiting in the PC-side sequence queue, not sent yet
  Sent,      // written to the socket, no answer yet (queued on the robot)
  Accepted,  // validated and planned by the robot (advance run)
  Done,
  Rejected,  // robot refused it (limits, invalid data)
  Aborted,   // stopped by abort() or dropped from the queue
  Lost,      // connection lost before a final answer
};
const char* toString(CommandStatus status);
bool isFinal(CommandStatus status);

struct CommandRecord {
  RobotCommand command;
  int sequence_id = 0;  // 0 = single command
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

struct SequenceResult {
  bool ok = false;
  int sequence_id = 0;
  std::vector<int> ids;  // command ids, in order
  std::string error;
  explicit operator bool() const { return ok; }
};

struct SequenceProgress {
  int sequence_id = 0;
  int total = 0;
  int queued = 0;  // still on the PC
  int done = 0;
  int failed = 0;  // rejected, aborted or lost
  bool finished() const { return done + failed >= total; }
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
  // tool/base default to config().default_tool / default_base. Single
  // commands are exact stops unless command.approx_mm > 0 is set via send().
  SendResult moveAxisPtp(const AxisArray& axes_deg, double velocity_percent,
                         std::optional<int> tool = std::nullopt, std::optional<int> base = std::nullopt);
  SendResult moveCartPtp(const Frame& pose, double velocity_percent,
                         std::optional<int> tool = std::nullopt, std::optional<int> base = std::nullopt);
  SendResult moveCartLin(const Frame& pose, double velocity_mm_s,
                         std::optional<int> tool = std::nullopt, std::optional<int> base = std::nullopt);
  // Generic entry point; command.id is assigned here. command.approx_mm > 0
  // means "the next command follows" - the robot blends into it and waits
  // at the start of the approximation arc until it arrives.
  // Fails while a sequence is still queued on the PC.
  SendResult send(RobotCommand command);

  // Continuous motion through all commands. Every command except the last
  // keeps its approx_mm (clamped to max_approx_mm; set it to 0 for an exact
  // stop), the last one is always sent with approx_mm = 0. ids are assigned
  // here. Fails if another sequence is still queued on the PC.
  SequenceResult sendSequence(std::vector<RobotCommand> commands);
  // Same, but every point except the last gets `approx_mm`.
  SequenceResult sendSequence(std::vector<RobotCommand> commands, double approx_mm);
  std::optional<SequenceProgress> sequenceProgress(int sequence_id) const;
  std::optional<SequenceProgress> lastSequence() const;

  bool setOverride(int percent, std::string* error = nullptr);
  // Brakes the current motion and drops queued commands on the robot.
  // This is NOT a safety function - the E-stop is.
  bool abort(std::string* error = nullptr);

  std::vector<CommandRecord> recentCommands(std::size_t max_count = 100) const;
  std::size_t inflightCount() const;  // not final yet (queued on the PC, sent or accepted)
  std::size_t queuedCount() const;    // still in the PC-side queue
  std::size_t onRobotCount() const;   // sent or accepted (counts against max_inflight_commands)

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
  // Marks every queued (not yet sent) command; returns the changed records.
  std::vector<CommandRecord> dropQueuedLocked(CommandStatus status, const std::string& detail);
  // Common validation of send() / sendSequence(). Clamps velocity and
  // approximation, returns an error text or an empty string.
  std::string prepare(RobotCommand& command, const BridgeConfig& cfg);
  // Status change of a record + sequence bookkeeping (command_mutex_ held).
  void setStatusLocked(CommandRecord& record, CommandStatus status, const std::string& detail);
  void trimHistoryLocked();
  void pumpLoop();
  void requestPump();
  void pumpQueued();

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
  int next_sequence_id_ = 1;
  std::deque<SequenceProgress> sequences_;  // newest at the back

  // streaming thread for queued sequence commands
  std::thread pump_thread_;
  std::mutex pump_mutex_;
  std::condition_variable pump_cv_;
  bool pump_stop_ = false;
  bool pump_requested_ = false;

  mutable std::mutex callback_mutex_;
  StateCallback state_cb_;
  CommandCallback command_cb_;
  LogCallback log_cb_;
  ConnectionCallback connection_cb_;
};

}  // namespace kuka_bridge
