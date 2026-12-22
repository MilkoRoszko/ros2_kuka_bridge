#include "kuka_bridge/kuka_client.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <utility>

namespace kuka_bridge {

namespace {

constexpr std::size_t kMaxHistory = 200;
constexpr std::size_t kMaxSequenceHistory = 20;
constexpr auto kPumpPeriod = std::chrono::milliseconds(50);
constexpr const char* kStateChannelName = "RosState";
constexpr const char* kCommandChannelName = "RosCmd";

bool allFinite(const AxisArray& a) {
  return std::all_of(a.begin(), a.end(), [](double v) { return std::isfinite(v); });
}

bool allFinite(const Frame& f) {
  return std::isfinite(f.x) && std::isfinite(f.y) && std::isfinite(f.z) && std::isfinite(f.a) &&
         std::isfinite(f.b) && std::isfinite(f.c);
}

CommandStatus fromAck(AckStatus s) {
  switch (s) {
    case AckStatus::Accepted: return CommandStatus::Accepted;
    case AckStatus::Done: return CommandStatus::Done;
    case AckStatus::Rejected: return CommandStatus::Rejected;
    case AckStatus::Aborted: return CommandStatus::Aborted;
  }
  return CommandStatus::Lost;
}

}  // namespace

const char* toString(LogLevel level) {
  switch (level) {
    case LogLevel::Debug: return "DEBUG";
    case LogLevel::Info: return "INFO";
    case LogLevel::Warn: return "WARN";
    case LogLevel::Error: return "ERROR";
  }
  return "?";
}

const char* toString(CommandStatus status) {
  switch (status) {
    case CommandStatus::Queued: return "QUEUED";
    case CommandStatus::Sent: return "SENT";
    case CommandStatus::Accepted: return "ACCEPTED";
    case CommandStatus::Done: return "DONE";
    case CommandStatus::Rejected: return "REJECTED";
    case CommandStatus::Aborted: return "ABORTED";
    case CommandStatus::Lost: return "LOST";
  }
  return "?";
}

bool isFinal(CommandStatus status) {
  return status == CommandStatus::Done || status == CommandStatus::Rejected ||
         status == CommandStatus::Aborted || status == CommandStatus::Lost;
}

KukaClient::KukaClient(BridgeConfig config) : config_(std::move(config)) {
  pump_thread_ = std::thread(&KukaClient::pumpLoop, this);
}

KukaClient::~KukaClient() {
  disconnect();
  {
    std::lock_guard<std::mutex> lock(pump_mutex_);
    pump_stop_ = true;
  }
  pump_cv_.notify_all();
  if (pump_thread_.joinable()) pump_thread_.join();
}

// ------------------------------------------------------------------ lifecycle

void KukaClient::connect() {
  std::lock_guard<std::mutex> lock(lifecycle_mutex_);
  if (state_channel_) return;
  const BridgeConfig cfg = config();

  EkiChannel::Options base;
  base.host = cfg.robot_ip;
  base.connect_timeout = std::chrono::milliseconds(cfg.connect_timeout_ms);
  base.reconnect_interval = std::chrono::milliseconds(cfg.reconnect_interval_ms);

  EkiChannel::Options state_opts = base;
  state_opts.name = kStateChannelName;
  state_opts.port = static_cast<std::uint16_t>(cfg.state_port);

  EkiChannel::Options cmd_opts = base;
  cmd_opts.name = kCommandChannelName;
  cmd_opts.port = static_cast<std::uint16_t>(cfg.command_port);

  state_channel_ = std::make_unique<EkiChannel>(
      state_opts, [this](const xml::Element& e) { onStateElement(e); },
      [this](ChannelState s, const std::string& d) { onChannelState(true, s, d); });
  command_channel_ = std::make_unique<EkiChannel>(
      cmd_opts, [this](const xml::Element& e) { onCommandElement(e); },
      [this](ChannelState s, const std::string& d) { onChannelState(false, s, d); });

  log(LogLevel::Info, "connecting to KRC " + cfg.robot_ip + " (state :" + std::to_string(cfg.state_port) +
                          ", commands :" + std::to_string(cfg.command_port) + ")");
  state_channel_->start();
  command_channel_->start();
}

void KukaClient::disconnect() {
  std::lock_guard<std::mutex> lock(lifecycle_mutex_);
  if (!state_channel_) return;
  state_channel_->stop();
  command_channel_->stop();
  state_channel_.reset();
  command_channel_.reset();
  {
    std::lock_guard<std::mutex> s(state_mutex_);
    state_channel_state_ = ChannelState::Disconnected;
    command_channel_state_ = ChannelState::Disconnected;
    state_rate_hz_ = 0.0;
  }
  markInflight(CommandStatus::Lost, "disconnected by user");
  log(LogLevel::Info, "disconnected");
  ConnectionCallback cb;
  {
    std::lock_guard<std::mutex> c(callback_mutex_);
    cb = connection_cb_;
  }
  if (cb) cb(false, false);
}

bool KukaClient::running() const {
  std::lock_guard<std::mutex> lock(lifecycle_mutex_);
  return state_channel_ != nullptr;
}

BridgeConfig KukaClient::config() const {
  std::lock_guard<std::mutex> lock(config_mutex_);
  return config_;
}

bool KukaClient::setConfig(const BridgeConfig& config) {
  std::lock_guard<std::mutex> lock(lifecycle_mutex_);
  if (state_channel_) return false;
  std::lock_guard<std::mutex> c(config_mutex_);
  config_ = config;
  return true;
}

// --------------------------------------------------------------------- status

ChannelState KukaClient::stateChannelState() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return state_channel_state_;
}

ChannelState KukaClient::commandChannelState() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return command_channel_state_;
}

bool KukaClient::isConnected() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return state_channel_state_ == ChannelState::Connected && command_channel_state_ == ChannelState::Connected;
}

bool KukaClient::isStateFresh() const {
  const auto timeout = std::chrono::milliseconds(config().state_timeout_ms);
  return stateChannelState() == ChannelState::Connected && stateAge() <= timeout;
}

std::optional<RobotState> KukaClient::latestState() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return latest_state_;
}

std::chrono::milliseconds KukaClient::stateAge() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!latest_state_) return std::chrono::milliseconds::max();
  return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - last_state_time_);
}

double KukaClient::stateRateHz() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return state_rate_hz_;
}

EkiChannel::Stats KukaClient::stateChannelStats() const {
  std::lock_guard<std::mutex> lock(lifecycle_mutex_);
  return state_channel_ ? state_channel_->stats() : EkiChannel::Stats{};
}

EkiChannel::Stats KukaClient::commandChannelStats() const {
  std::lock_guard<std::mutex> lock(lifecycle_mutex_);
  return command_channel_ ? command_channel_->stats() : EkiChannel::Stats{};
}

// ------------------------------------------------------------------- commands

SendResult KukaClient::moveAxisPtp(const AxisArray& axes_deg, double velocity_percent, std::optional<int> tool,
                                   std::optional<int> base) {
  const BridgeConfig cfg = config();
  RobotCommand c;
  c.type = CommandType::PtpAxis;
  c.velocity = velocity_percent;
  c.tool = tool.value_or(cfg.default_tool);
  c.base = base.value_or(cfg.default_base);
  c.axes = axes_deg;
  return send(c);
}

SendResult KukaClient::moveCartPtp(const Frame& pose, double velocity_percent, std::optional<int> tool,
                                   std::optional<int> base) {
  const BridgeConfig cfg = config();
  RobotCommand c;
  c.type = CommandType::PtpCart;
  c.velocity = velocity_percent;
  c.tool = tool.value_or(cfg.default_tool);
  c.base = base.value_or(cfg.default_base);
  c.pose = pose;
  return send(c);
}

SendResult KukaClient::moveCartLin(const Frame& pose, double velocity_mm_s, std::optional<int> tool,
                                   std::optional<int> base) {
  const BridgeConfig cfg = config();
  RobotCommand c;
  c.type = CommandType::LinCart;
  c.velocity = velocity_mm_s;
  c.tool = tool.value_or(cfg.default_tool);
  c.base = base.value_or(cfg.default_base);
  c.pose = pose;
  return send(c);
}

std::string KukaClient::prepare(RobotCommand& command, const BridgeConfig& cfg) {
  // --- validation (the robot validates again) ---
  if (command.type != CommandType::PtpAxis && command.type != CommandType::PtpCart &&
      command.type != CommandType::LinCart) {
    return "unknown command type";
  }
  if (!std::isfinite(command.velocity) || command.velocity <= 0.0) return "velocity must be > 0";
  if (!allFinite(command.axes) || !allFinite(command.pose)) return "target contains NaN/Inf";
  if (command.tool < 0 || command.tool > 16) return "tool must be 0..16";
  if (command.base < 0 || command.base > 32) return "base must be 0..32";
  if (!std::isfinite(command.approx_mm) || command.approx_mm < 0.0) return "approximation must be >= 0";

  const double vmax =
      command.type == CommandType::LinCart ? cfg.max_lin_velocity_mm_s : cfg.max_ptp_velocity_percent;
  if (command.velocity > vmax) {
    log(LogLevel::Warn, "velocity " + protocol::formatReal(command.velocity) + " clamped to " +
                            protocol::formatReal(vmax));
    command.velocity = vmax;
  }
  if (command.approx_mm > cfg.max_approx_mm) command.approx_mm = cfg.max_approx_mm;
  // An approximated motion is only finished once its successor is planned on
  // the robot. With one command in flight that successor is never sent.
  if (command.approx_mm > 0.0 && cfg.max_inflight_commands < 2) command.approx_mm = 0.0;
  return {};
}

void KukaClient::trimHistoryLocked() {
  while (commands_.size() > kMaxHistory && isFinal(commands_.front().status)) commands_.pop_front();
}

void KukaClient::setStatusLocked(CommandRecord& r, CommandStatus status, const std::string& detail) {
  const CommandStatus old = r.status;
  r.status = status;
  r.updated_at = std::chrono::steady_clock::now();
  if (!detail.empty()) r.detail = detail;
  if (r.sequence_id == 0 || old == status) return;
  for (auto it = sequences_.rbegin(); it != sequences_.rend(); ++it) {
    if (it->sequence_id != r.sequence_id) continue;
    if (old == CommandStatus::Queued) --it->queued;
    if (old == CommandStatus::Done) --it->done;
    else if (isFinal(old)) --it->failed;
    if (status == CommandStatus::Queued) ++it->queued;
    if (status == CommandStatus::Done) ++it->done;
    else if (isFinal(status)) ++it->failed;
    break;
  }
}

SendResult KukaClient::send(RobotCommand command) {
  const BridgeConfig cfg = config();
  SendResult result;
  const bool approx_requested = command.approx_mm > 0.0;
  result.error = prepare(command, cfg);
  if (!result.error.empty()) return result;
  if (approx_requested && command.approx_mm <= 0.0) {
    log(LogLevel::Warn, "approximation disabled: needs max_inflight_commands >= 2");
  }

  std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
  if (!command_channel_ || command_channel_->state() != ChannelState::Connected) {
    result.error = "command channel not connected";
    return result;
  }

  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    int on_robot = 0;
    for (const auto& r : commands_) {
      if (r.status == CommandStatus::Queued) {
        result.error = "a sequence is still being sent - wait or abort";
        return result;
      }
      if (!isFinal(r.status)) ++on_robot;
    }
    if (on_robot >= cfg.max_inflight_commands) {
      result.error = "too many commands in flight (" + std::to_string(on_robot) + ")";
      return result;
    }
    command.id = next_command_id_++;
    if (next_command_id_ >= 1000000000) next_command_id_ = 1;

    CommandRecord rec;
    rec.command = command;
    rec.sent_at = rec.updated_at = std::chrono::steady_clock::now();
    commands_.push_back(rec);
    trimHistoryLocked();
  }

  std::string error;
  if (!command_channel_->send(protocol::serialize(command), &error)) {
    CommandRecord copy;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      for (auto it = commands_.rbegin(); it != commands_.rend(); ++it) {
        if (it->command.id == command.id) {
          setStatusLocked(*it, CommandStatus::Lost, "send failed: " + error);
          copy = *it;
          break;
        }
      }
    }
    notifyCommand(copy);
    result.error = error;
    return result;
  }

  log(LogLevel::Debug, std::string("sent #") + std::to_string(command.id) + " " + toString(command.type) +
                           (command.approx_mm > 0.0 ? " C_DIS " + protocol::formatReal(command.approx_mm) : ""));
  result.ok = true;
  result.id = command.id;
  return result;
}

SequenceResult KukaClient::sendSequence(std::vector<RobotCommand> commands, double approx_mm) {
  for (auto& c : commands) c.approx_mm = approx_mm;
  return sendSequence(std::move(commands));
}

SequenceResult KukaClient::sendSequence(std::vector<RobotCommand> commands) {
  const BridgeConfig cfg = config();
  SequenceResult result;
  if (commands.empty()) {
    result.error = "empty sequence";
    return result;
  }
  if (static_cast<int>(commands.size()) > cfg.max_sequence_length) {
    result.error = "sequence too long (" + std::to_string(commands.size()) + " > max_sequence_length " +
                   std::to_string(cfg.max_sequence_length) + ")";
    return result;
  }
  commands.back().approx_mm = 0.0;  // the robot must stop at the last point
  bool approx_dropped = false;
  for (std::size_t i = 0; i < commands.size(); ++i) {
    const bool requested = commands[i].approx_mm > 0.0;
    const std::string err = prepare(commands[i], cfg);
    if (!err.empty()) {
      result.error = "point " + std::to_string(i + 1) + ": " + err;
      return result;
    }
    if (requested && commands[i].approx_mm <= 0.0) approx_dropped = true;
  }
  if (approx_dropped) log(LogLevel::Warn, "approximation disabled: needs max_inflight_commands >= 2");

  {
    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    if (!command_channel_ || command_channel_->state() != ChannelState::Connected) {
      result.error = "command channel not connected";
      return result;
    }
    std::lock_guard<std::mutex> lock(command_mutex_);
    for (const auto& r : commands_) {
      if (r.status == CommandStatus::Queued) {
        result.error = "a sequence is still being sent - wait or abort";
        return result;
      }
    }
    result.sequence_id = next_sequence_id_++;
    SequenceProgress progress;
    progress.sequence_id = result.sequence_id;
    progress.total = static_cast<int>(commands.size());
    progress.queued = progress.total;
    sequences_.push_back(progress);
    while (sequences_.size() > kMaxSequenceHistory) sequences_.pop_front();

    const auto now = std::chrono::steady_clock::now();
    for (auto& c : commands) {
      c.id = next_command_id_++;
      if (next_command_id_ >= 1000000000) next_command_id_ = 1;
      CommandRecord rec;
      rec.command = c;
      rec.sequence_id = result.sequence_id;
      rec.status = CommandStatus::Queued;
      rec.sent_at = rec.updated_at = now;
      commands_.push_back(rec);
      result.ids.push_back(c.id);
    }
    trimHistoryLocked();
  }

  log(LogLevel::Info, "sequence " + std::to_string(result.sequence_id) + ": " + std::to_string(commands.size()) +
                          " points queued (#" + std::to_string(result.ids.front()) + "..#" +
                          std::to_string(result.ids.back()) + ")");
  pumpQueued();  // send what fits right away, the streaming thread does the rest
  result.ok = true;
  return result;
}

std::optional<SequenceProgress> KukaClient::sequenceProgress(int sequence_id) const {
  std::lock_guard<std::mutex> lock(command_mutex_);
  for (const auto& p : sequences_) {
    if (p.sequence_id == sequence_id) return p;
  }
  return std::nullopt;
}

std::optional<SequenceProgress> KukaClient::lastSequence() const {
  std::lock_guard<std::mutex> lock(command_mutex_);
  if (sequences_.empty()) return std::nullopt;
  return sequences_.back();
}

std::vector<CommandRecord> KukaClient::dropQueuedLocked(CommandStatus status, const std::string& detail) {
  std::vector<CommandRecord> changed;
  for (auto& r : commands_) {
    if (r.status == CommandStatus::Queued) {
      setStatusLocked(r, status, detail);
      changed.push_back(r);
    }
  }
  return changed;
}

void KukaClient::requestPump() {
  {
    std::lock_guard<std::mutex> lock(pump_mutex_);
    pump_requested_ = true;
  }
  pump_cv_.notify_one();
}

void KukaClient::pumpLoop() {
  std::unique_lock<std::mutex> lock(pump_mutex_);
  while (!pump_stop_) {
    pump_cv_.wait_for(lock, kPumpPeriod, [this] { return pump_stop_ || pump_requested_; });
    if (pump_stop_) break;
    pump_requested_ = false;
    lock.unlock();
    pumpQueued();
    lock.lock();
  }
}

void KukaClient::pumpQueued() {
  const int limit = config().max_inflight_commands;
  std::vector<CommandRecord> failed;
  {
    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    if (!command_channel_ || command_channel_->state() != ChannelState::Connected) return;

    while (true) {
      RobotCommand next;
      {
        std::lock_guard<std::mutex> lock(command_mutex_);
        int on_robot = 0;
        CommandRecord* first_queued = nullptr;
        for (auto& r : commands_) {
          if (r.status == CommandStatus::Sent || r.status == CommandStatus::Accepted) ++on_robot;
          if (r.status == CommandStatus::Queued && first_queued == nullptr) first_queued = &r;
        }
        if (first_queued == nullptr || on_robot >= limit) break;
        setStatusLocked(*first_queued, CommandStatus::Sent, "");
        first_queued->sent_at = first_queued->updated_at;
        next = first_queued->command;
      }

      std::string error;
      if (!command_channel_->send(protocol::serialize(next), &error)) {
        // the link is broken: the rest of the sequence cannot follow
        std::lock_guard<std::mutex> lock(command_mutex_);
        for (auto& r : commands_) {
          if (r.command.id == next.id) {
            setStatusLocked(r, CommandStatus::Lost, "send failed: " + error);
            failed.push_back(r);
          }
        }
        for (auto& r : dropQueuedLocked(CommandStatus::Lost, "not sent: " + error)) failed.push_back(r);
        break;
      }
      log(LogLevel::Debug, std::string("sent #") + std::to_string(next.id) + " " + toString(next.type) +
                               (next.approx_mm > 0.0 ? " C_DIS " + protocol::formatReal(next.approx_mm) : ""));
    }
  }
  for (const auto& r : failed) notifyCommand(r);
}

bool KukaClient::setOverride(int percent, std::string* error) {
  if (percent < 0 || percent > 100) {
    if (error) *error = "override must be 0..100";
    return false;
  }
  RobotControl ctl;
  ctl.override_percent = percent;
  std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
  if (!state_channel_) {
    if (error) *error = "not connected";
    return false;
  }
  return state_channel_->send(protocol::serialize(ctl), error);
}

bool KukaClient::abort(std::string* error) {
  RobotControl ctl;
  ctl.abort = true;
  std::vector<CommandRecord> changed;
  {
    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    if (!state_channel_) {
      if (error) *error = "not connected";
      return false;
    }
    // Stop streaming first (the streaming thread needs lifecycle_mutex_, so
    // nothing new is sent after this point).
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      changed = dropQueuedLocked(CommandStatus::Aborted, "dropped from PC queue by abort");
    }
    if (!state_channel_->send(protocol::serialize(ctl), error)) {
      for (const auto& r : changed) notifyCommand(r);
      return false;
    }
  }
  log(LogLevel::Warn, "ABORT sent");

  // Commands still in the EKI memory are answered with ABORTED by the robot
  // (it reads and drops them); they are marked here already so that the GUI
  // reacts at once. Planned/running ones are answered by the robot.
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    for (auto& r : commands_) {
      if (r.status == CommandStatus::Sent) {
        setStatusLocked(r, CommandStatus::Aborted, "dropped from robot queue by abort");
        changed.push_back(r);
      }
    }
  }
  for (const auto& r : changed) notifyCommand(r);
  return true;
}

std::vector<CommandRecord> KukaClient::recentCommands(std::size_t max_count) const {
  std::lock_guard<std::mutex> lock(command_mutex_);
  const std::size_t n = std::min(max_count, commands_.size());
  return std::vector<CommandRecord>(commands_.end() - static_cast<std::ptrdiff_t>(n), commands_.end());
}

std::size_t KukaClient::inflightCount() const {
  std::lock_guard<std::mutex> lock(command_mutex_);
  return static_cast<std::size_t>(
      std::count_if(commands_.begin(), commands_.end(), [](const CommandRecord& r) { return !isFinal(r.status); }));
}

std::size_t KukaClient::queuedCount() const {
  std::lock_guard<std::mutex> lock(command_mutex_);
  return static_cast<std::size_t>(std::count_if(commands_.begin(), commands_.end(), [](const CommandRecord& r) {
    return r.status == CommandStatus::Queued;
  }));
}

std::size_t KukaClient::onRobotCount() const {
  std::lock_guard<std::mutex> lock(command_mutex_);
  return static_cast<std::size_t>(std::count_if(commands_.begin(), commands_.end(), [](const CommandRecord& r) {
    return r.status == CommandStatus::Sent || r.status == CommandStatus::Accepted;
  }));
}

// ------------------------------------------------------------------ callbacks

void KukaClient::setStateCallback(StateCallback cb) {
  std::lock_guard<std::mutex> lock(callback_mutex_);
  state_cb_ = std::move(cb);
}

void KukaClient::setCommandCallback(CommandCallback cb) {
  std::lock_guard<std::mutex> lock(callback_mutex_);
  command_cb_ = std::move(cb);
}

void KukaClient::setLogCallback(LogCallback cb) {
  std::lock_guard<std::mutex> lock(callback_mutex_);
  log_cb_ = std::move(cb);
}

void KukaClient::setConnectionCallback(ConnectionCallback cb) {
  std::lock_guard<std::mutex> lock(callback_mutex_);
  connection_cb_ = std::move(cb);
}

// ------------------------------------------------------------------ internals

void KukaClient::onStateElement(const xml::Element& element) {
  static std::atomic<unsigned> bad_messages{0};
  const auto state = protocol::parseRobotState(element);
  if (!state) {
    const unsigned n = bad_messages++;
    if (n % 100 == 0) {
      log(LogLevel::Warn, std::string("RosState: unexpected or incomplete message <") + element.name +
                              "> (check kuka/EthernetKRL/RosState.xml)");
    }
    return;
  }

  const auto now = std::chrono::steady_clock::now();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (latest_state_) {
      const double dt = std::chrono::duration<double>(now - last_state_time_).count();
      if (dt > 1e-6) {
        const double inst = 1.0 / dt;
        state_rate_hz_ = state_rate_hz_ <= 0.0 ? inst : 0.9 * state_rate_hz_ + 0.1 * inst;
      }
    }
    latest_state_ = state;
    last_state_time_ = now;
  }

  StateCallback cb;
  {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    cb = state_cb_;
  }
  if (cb) cb(*state);
}

void KukaClient::onCommandElement(const xml::Element& element) {
  const auto ack = protocol::parseRobotAck(element);
  if (!ack) {
    log(LogLevel::Warn, std::string("RosCmd: unexpected message <") + element.name + ">");
    return;
  }

  CommandRecord copy;
  std::vector<CommandRecord> dropped;
  bool found = false;
  bool changed = false;
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    for (auto it = commands_.rbegin(); it != commands_.rend(); ++it) {
      if (it->command.id != ack->id) continue;
      found = true;
      const CommandStatus next = fromAck(ack->status);
      // A late ACCEPTED must not resurrect a command we already consider final,
      // and a repeated final answer (e.g. ABORTED after a local abort) changes nothing.
      const bool late_accept = ack->status == AckStatus::Accepted && isFinal(it->status);
      if (!late_accept && next != it->status) {
        std::string detail;
        if (ack->status == AckStatus::Rejected) detail = "rejected by robot (limits or invalid data)";
        else if (ack->status == AckStatus::Aborted) detail = "aborted on robot";
        setStatusLocked(*it, next, detail);
        changed = true;
      }
      copy = *it;
      break;
    }
    // The robot drops the rest of its queue after a rejection, so the points
    // still waiting on the PC are not sent either.
    if (found && changed && ack->status == AckStatus::Rejected) {
      dropped = dropQueuedLocked(CommandStatus::Aborted, "dropped: #" + std::to_string(ack->id) + " was rejected");
    }
  }

  if (!found) {
    log(LogLevel::Warn, "ack for unknown command #" + std::to_string(ack->id));
    return;
  }
  if (changed) {
    const LogLevel lvl = (ack->status == AckStatus::Rejected || ack->status == AckStatus::Aborted)
                             ? LogLevel::Warn
                             : (copy.command.quiet ? LogLevel::Debug : LogLevel::Info);
    log(lvl, "#" + std::to_string(ack->id) + " " + toString(copy.command.type) + " -> " + toString(copy.status));
    notifyCommand(copy);
  }
  if (!dropped.empty()) {
    log(LogLevel::Warn, std::to_string(dropped.size()) + " queued point(s) dropped after rejection of #" +
                            std::to_string(ack->id));
    for (const auto& r : dropped) notifyCommand(r);
  }
  if (isFinal(copy.status)) {
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      trimHistoryLocked();
    }
    requestPump();  // a slot on the robot became free
  }
}

void KukaClient::onChannelState(bool is_state_channel, ChannelState state, const std::string& detail) {
  static thread_local std::string last_failure;  // one thread per channel
  const char* name = is_state_channel ? kStateChannelName : kCommandChannelName;

  ChannelState previous;
  bool state_connected = false;
  bool command_connected = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    ChannelState& ref = is_state_channel ? state_channel_state_ : command_channel_state_;
    previous = ref;
    ref = state;
    state_connected = state_channel_state_ == ChannelState::Connected;
    command_connected = command_channel_state_ == ChannelState::Connected;
    if (is_state_channel && state != ChannelState::Connected) state_rate_hz_ = 0.0;
  }

  if (previous == state) {
    if (!detail.empty() && state == ChannelState::Connected) log(LogLevel::Warn, std::string(name) + ": " + detail);
    return;
  }

  switch (state) {
    case ChannelState::Connecting:
      log(LogLevel::Debug, std::string(name) + ": " + detail);
      break;
    case ChannelState::Connected:
      last_failure.clear();
      log(LogLevel::Info, std::string(name) + ": " + detail);
      break;
    case ChannelState::Disconnected:
      if (previous == ChannelState::Connected && detail == "stopped") {
        log(LogLevel::Info, std::string(name) + ": closed");
      } else if (previous == ChannelState::Connected) {
        log(LogLevel::Warn, std::string(name) + ": link lost (" + detail + ")");
      } else if (detail != last_failure) {
        log(LogLevel::Info, std::string(name) + ": " + detail + " - retrying");
      }
      last_failure = detail;
      break;
  }

  if (!is_state_channel && state == ChannelState::Disconnected && previous == ChannelState::Connected) {
    markInflight(CommandStatus::Lost, "command channel lost");
  }

  if (previous == ChannelState::Connected || state == ChannelState::Connected) {
    ConnectionCallback cb;
    {
      std::lock_guard<std::mutex> lock(callback_mutex_);
      cb = connection_cb_;
    }
    if (cb) cb(state_connected, command_connected);
  }
}

void KukaClient::markInflight(CommandStatus status, const std::string& detail) {
  std::vector<CommandRecord> changed;
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    for (auto& r : commands_) {
      if (!isFinal(r.status)) {
        setStatusLocked(r, status, detail);
        changed.push_back(r);
      }
    }
  }
  for (const auto& r : changed) notifyCommand(r);
}

void KukaClient::log(LogLevel level, const std::string& message) const {
  LogCallback cb;
  {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    cb = log_cb_;
  }
  if (cb) cb(level, message);
}

void KukaClient::notifyCommand(const CommandRecord& record) const {
  if (record.command.id == 0) return;
  CommandCallback cb;
  {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    cb = command_cb_;
  }
  if (cb) cb(record);
}

}  // namespace kuka_bridge
