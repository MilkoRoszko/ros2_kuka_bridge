#include "kuka_bridge/kuka_client.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>

namespace kuka_bridge {

namespace {

constexpr std::size_t kMaxHistory = 200;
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

KukaClient::KukaClient(BridgeConfig config) : config_(std::move(config)) {}

KukaClient::~KukaClient() { disconnect(); }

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

SendResult KukaClient::send(RobotCommand command) {
  const BridgeConfig cfg = config();
  SendResult result;

  // --- validation (the robot validates again) ---
  if (command.type != CommandType::PtpAxis && command.type != CommandType::PtpCart &&
      command.type != CommandType::LinCart) {
    result.error = "unknown command type";
    return result;
  }
  if (!std::isfinite(command.velocity) || command.velocity <= 0.0) {
    result.error = "velocity must be > 0";
    return result;
  }
  if (!allFinite(command.axes) || !allFinite(command.pose)) {
    result.error = "target contains NaN/Inf";
    return result;
  }
  if (command.tool < 0 || command.tool > 16) {
    result.error = "tool must be 0..16";
    return result;
  }
  if (command.base < 0 || command.base > 32) {
    result.error = "base must be 0..32";
    return result;
  }
  const double vmax =
      command.type == CommandType::LinCart ? cfg.max_lin_velocity_mm_s : cfg.max_ptp_velocity_percent;
  if (command.velocity > vmax) {
    log(LogLevel::Warn, "velocity " + protocol::formatReal(command.velocity) + " clamped to " +
                            protocol::formatReal(vmax));
    command.velocity = vmax;
  }

  std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
  if (!command_channel_ || command_channel_->state() != ChannelState::Connected) {
    result.error = "command channel not connected";
    return result;
  }

  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    const auto inflight = static_cast<int>(std::count_if(
        commands_.begin(), commands_.end(), [](const CommandRecord& r) { return !isFinal(r.status); }));
    if (inflight >= cfg.max_inflight_commands) {
      result.error = "too many commands in flight (" + std::to_string(inflight) + ")";
      return result;
    }
    command.id = next_command_id_++;
    if (next_command_id_ >= 1000000000) next_command_id_ = 1;

    CommandRecord rec;
    rec.command = command;
    rec.sent_at = rec.updated_at = std::chrono::steady_clock::now();
    commands_.push_back(rec);
    while (commands_.size() > kMaxHistory && isFinal(commands_.front().status)) commands_.pop_front();
  }

  std::string error;
  if (!command_channel_->send(protocol::serialize(command), &error)) {
    CommandRecord copy;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      for (auto it = commands_.rbegin(); it != commands_.rend(); ++it) {
        if (it->command.id == command.id) {
          it->status = CommandStatus::Lost;
          it->detail = "send failed: " + error;
          it->updated_at = std::chrono::steady_clock::now();
          copy = *it;
          break;
        }
      }
    }
    notifyCommand(copy);
    result.error = error;
    return result;
  }

  log(LogLevel::Debug, std::string("sent #") + std::to_string(command.id) + " " + toString(command.type));
  result.ok = true;
  result.id = command.id;
  return result;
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
  {
    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    if (!state_channel_) {
      if (error) *error = "not connected";
      return false;
    }
    if (!state_channel_->send(protocol::serialize(ctl), error)) return false;
  }
  log(LogLevel::Warn, "ABORT sent");

  // Queued (not yet accepted) commands are dropped by the robot without an
  // answer. The running one is answered with ABORTED by the robot itself.
  std::vector<CommandRecord> changed;
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    for (auto& r : commands_) {
      if (r.status == CommandStatus::Sent) {
        r.status = CommandStatus::Aborted;
        r.detail = "dropped from robot queue by abort";
        r.updated_at = std::chrono::steady_clock::now();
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
  bool found = false;
  bool changed = false;
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    for (auto it = commands_.rbegin(); it != commands_.rend(); ++it) {
      if (it->command.id != ack->id) continue;
      found = true;
      // A late ACCEPTED must not resurrect a command we already consider final.
      if (!(ack->status == AckStatus::Accepted && isFinal(it->status))) {
        it->status = fromAck(ack->status);
        it->updated_at = std::chrono::steady_clock::now();
        if (ack->status == AckStatus::Rejected) it->detail = "rejected by robot (limits or invalid data)";
        else if (ack->status == AckStatus::Aborted) it->detail = "aborted on robot";
        changed = true;
      }
      copy = *it;
      break;
    }
  }

  if (!found) {
    log(LogLevel::Warn, "ack for unknown command #" + std::to_string(ack->id));
    return;
  }
  if (changed) {
    const LogLevel lvl = (ack->status == AckStatus::Rejected || ack->status == AckStatus::Aborted)
                             ? LogLevel::Warn
                             : LogLevel::Info;
    log(lvl, "#" + std::to_string(ack->id) + " " + toString(copy.command.type) + " -> " + toString(copy.status));
    notifyCommand(copy);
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
        r.status = status;
        r.detail = detail;
        r.updated_at = std::chrono::steady_clock::now();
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
