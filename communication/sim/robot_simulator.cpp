#include "robot_simulator.hpp"

#include <sys/socket.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <vector>

#include "kuka_bridge/xml.hpp"

namespace kuka_bridge::sim {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

RobotSimulator::RobotSimulator(Options options, LogFn log) : options_(std::move(options)), log_(std::move(log)) {
  state_.axes = options_.home;
  state_.tcp = forwardKinematics(options_.model, state_.axes);
  state_.mode = OperationMode::T1;
  state_.override_percent = 100;
  state_.tool = 0;  // the simulator always reports the flange in the robot base
  state_.base = 0;
  state_.drives_ready = true;
}

RobotSimulator::~RobotSimulator() { stop(); }

bool RobotSimulator::start(std::string* error) {
  if (running_) return true;
  if (!state_listener_.open(options_.bind_address, options_.state_port, error)) return false;
  if (!command_listener_.open(options_.bind_address, options_.command_port, error)) {
    state_listener_.close();
    return false;
  }
  running_ = true;
  state_thread_ = std::thread(&RobotSimulator::stateServerLoop, this);
  command_thread_ = std::thread(&RobotSimulator::commandServerLoop, this);
  motion_thread_ = std::thread(&RobotSimulator::motionLoop, this);
  log("simulator listening on " + options_.bind_address + " (state :" + std::to_string(statePort()) +
      ", commands :" + std::to_string(commandPort()) + ")");
  return true;
}

void RobotSimulator::stop() {
  if (!running_.exchange(false)) return;
  for (auto* t : {&state_thread_, &command_thread_, &motion_thread_}) {
    if (t->joinable()) t->join();
  }
  state_listener_.close();
  command_listener_.close();
}

RobotState RobotSimulator::state() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

void RobotSimulator::setOperationMode(OperationMode mode) {
  std::lock_guard<std::mutex> lock(mutex_);
  state_.mode = mode;
}

void RobotSimulator::setDrivesReady(bool ready) {
  std::lock_guard<std::mutex> lock(mutex_);
  state_.drives_ready = ready;
}

void RobotSimulator::log(const std::string& msg) const {
  if (log_) log_(msg);
}

// ------------------------------------------------------------ state server

void RobotSimulator::stateServerLoop() {
  while (running_) {
    std::string peer;
    tcp::Socket client = state_listener_.accept(200ms, &peer);
    if (!client.valid()) continue;
    log("RosState: client " + peer + " connected");

    xml::StreamFramer framer;
    auto next_send = Clock::now();
    char buf[2048];
    bool connected = true;
    while (running_ && connected) {
      const auto now = Clock::now();
      if (now >= next_send) {
        std::string msg;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          state_.sequence = (state_.sequence + 1) % 1000000;
          msg = protocol::serialize(state_);
        }
        if (!tcp::sendAll(client.fd(), msg, 200ms, nullptr)) break;
        next_send += std::chrono::milliseconds(options_.state_period_ms);
        if (next_send < now) next_send = now + std::chrono::milliseconds(options_.state_period_ms);
      }

      const auto wait = std::chrono::duration_cast<std::chrono::milliseconds>(next_send - Clock::now());
      if (tcp::waitReadable(client.fd(), std::clamp(wait, 0ms, 10ms)) != tcp::WaitResult::Ready) continue;
      const ssize_t n = ::recv(client.fd(), buf, sizeof(buf), 0);
      if (n == 0) break;
      if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue;
        break;
      }
      framer.feed(buf, static_cast<std::size_t>(n));
      while (auto doc = framer.next()) {
        try {
          const auto ctl = protocol::parseRobotControl(xml::parse(*doc));
          if (!ctl) continue;
          std::lock_guard<std::mutex> lock(mutex_);
          if (ctl->override_percent && *ctl->override_percent >= 0 && *ctl->override_percent <= 100) {
            state_.override_percent = *ctl->override_percent;
          }
          if (ctl->abort) abort_requested_ = true;
        } catch (const xml::ParseError& e) {
          log(std::string("RosState: ") + e.what() + " -> closing (EKI behaviour)");
          connected = false;
          break;
        }
      }
    }
    log("RosState: client disconnected");
  }
}

// ---------------------------------------------------------- command server

void RobotSimulator::commandServerLoop() {
  while (running_) {
    std::string peer;
    tcp::Socket client = command_listener_.accept(200ms, &peer);
    if (!client.valid()) continue;
    log("RosCmd: client " + peer + " connected");
    {
      std::lock_guard<std::mutex> lock(command_socket_mutex_);
      command_fd_ = client.fd();
    }

    xml::StreamFramer framer;
    char buf[4096];
    bool connected = true;
    while (running_ && connected) {
      if (tcp::waitReadable(client.fd(), 50ms) != tcp::WaitResult::Ready) continue;
      const ssize_t n = ::recv(client.fd(), buf, sizeof(buf), 0);
      if (n == 0) break;
      if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue;
        break;
      }
      framer.feed(buf, static_cast<std::size_t>(n));
      while (auto doc = framer.next()) {
        try {
          const auto cmd = protocol::parseRobotCommand(xml::parse(*doc));
          if (!cmd) {
            log("RosCmd: unexpected message ignored");
            continue;
          }
          std::lock_guard<std::mutex> lock(mutex_);
          queue_.push_back(*cmd);
          if (queue_.size() > options_.queue_limit) {
            log("RosCmd: EKI memory limit exceeded -> connection closed (EKI behaviour)");
            connected = false;
            break;
          }
        } catch (const xml::ParseError& e) {
          log(std::string("RosCmd: ") + e.what() + " -> closing (EKI behaviour)");
          connected = false;
          break;
        }
      }
    }

    {
      std::lock_guard<std::mutex> lock(command_socket_mutex_);
      command_fd_ = -1;
    }
    {
      // ros_bridge.src brakes (interrupt 92) and clears the EKI memory
      std::lock_guard<std::mutex> lock(mutex_);
      queue_.clear();
      planned_.clear();
      active_.reset();
      state_.busy = false;
    }
    log("RosCmd: client disconnected, robot stopped, queue cleared");
  }
}

void RobotSimulator::sendAck(int id, AckStatus status) {
  std::lock_guard<std::mutex> lock(command_socket_mutex_);
  if (command_fd_ < 0) return;
  tcp::sendAll(command_fd_, protocol::serialize(RobotAck{id, status}), 200ms, nullptr);
}

std::optional<std::string> RobotSimulator::validate(const RobotCommand& cmd) const {
  const int type = static_cast<int>(cmd.type);
  if (type < 1 || type > 3) return "unknown type";
  if (cmd.velocity <= 0.0) return "velocity <= 0";
  if (cmd.tool < 0 || cmd.tool > 16) return "tool out of range";
  if (cmd.base < 0 || cmd.base > 32) return "base out of range";
  if (cmd.approx_mm < 0.0) return "approximation < 0";
  if (cmd.type == CommandType::PtpAxis) {
    const auto& j = options_.model.joints;
    for (std::size_t i = 0; i < kNumAxes; ++i) {
      if (cmd.axes[i] < j[i].lower_deg || cmd.axes[i] > j[i].upper_deg) {
        return "A" + std::to_string(i + 1) + " outside software limits";
      }
    }
  }
  return std::nullopt;
}

Frame RobotSimulator::linearPose(const ActiveMotion& m, double s) const {
  const Frame& a = m.start_pose;
  const Frame& b = m.command.pose;
  Pose p;
  p.q = slerp(m.start_q, m.end_q, s);
  Frame f = poseToFrame(p);  // orientation only
  f.x = a.x + (b.x - a.x) * s;
  f.y = a.y + (b.y - a.y) * s;
  f.z = a.z + (b.z - a.z) * s;
  return f;
}

std::optional<std::string> RobotSimulator::plan(const RobotCommand& cmd, const AxisArray& start,
                                                ActiveMotion& m) const {
  m.command = cmd;
  m.start_axes = start;
  const double vel_pct = std::min(cmd.velocity, 100.0);

  if (cmd.type == CommandType::PtpAxis || cmd.type == CommandType::PtpCart) {
    if (cmd.type == CommandType::PtpAxis) {
      m.target_axes = cmd.axes;
    } else {
      const auto ik = inverseKinematicsNearest(options_.model, cmd.pose, start);
      if (!ik) return "Cartesian target not reachable";
      m.target_axes = *ik;
    }
    double max_delta = 0.0;
    for (std::size_t i = 0; i < kNumAxes; ++i) max_delta = std::max(max_delta, std::abs(m.target_axes[i] - m.start_axes[i]));
    m.duration_s = max_delta / (options_.max_axis_speed_deg_s * vel_pct / 100.0);
  } else {
    // LIN: check the whole straight-line path before accepting the command
    m.linear = true;
    m.start_pose = forwardKinematics(options_.model, start);
    m.start_q = abcToQuaternion(m.start_pose.a, m.start_pose.b, m.start_pose.c);
    m.end_q = abcToQuaternion(cmd.pose.a, cmd.pose.b, cmd.pose.c);
    const double dx = cmd.pose.x - m.start_pose.x;
    const double dy = cmd.pose.y - m.start_pose.y;
    const double dz = cmd.pose.z - m.start_pose.z;
    const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
    const double angle = angularDistanceDeg(m.start_q, m.end_q);

    const int samples = std::clamp(static_cast<int>(std::max(dist / 2.0, angle)), 2, 2000);
    AxisArray seed = start;
    for (int k = 1; k <= samples; ++k) {
      const auto ik = inverseKinematicsNearest(options_.model, linearPose(m, double(k) / samples), seed);
      if (!ik) return "LIN path leaves the workspace";
      for (std::size_t i = 0; i < kNumAxes; ++i) {
        if (std::abs((*ik)[i] - seed[i]) > 15.0) return "LIN path passes a singularity (A" + std::to_string(i + 1) + " jumps)";
      }
      seed = *ik;
    }
    m.target_axes = seed;
    m.duration_s = std::max(dist / cmd.velocity, angle / options_.max_orientation_speed_deg_s);
  }
  m.duration_s = std::max(m.duration_s, 0.05);
  return std::nullopt;
}

// ------------------------------------------------------------ motion loop

void RobotSimulator::stopAll(std::vector<RobotAck>& acks) {
  if (active_) acks.push_back({active_->command.id, AckStatus::Aborted});
  for (const auto& m : planned_) acks.push_back({m.command.id, AckStatus::Aborted});
  active_.reset();
  planned_.clear();
  state_.busy = false;
}

void RobotSimulator::drainQueue(std::vector<RobotAck>& acks) {
  for (const auto& c : queue_) acks.push_back({c.id, AckStatus::Aborted});
  queue_.clear();
}

void RobotSimulator::planAhead(std::vector<RobotAck>& acks) {
  while (!queue_.empty() && planned_.size() < options_.advance) {
    const RobotCommand cmd = queue_.front();
    queue_.pop_front();
    const AxisArray& start =
        !planned_.empty() ? planned_.back().target_axes : (active_ ? active_->target_axes : state_.axes);
    ActiveMotion m;
    std::optional<std::string> why = validate(cmd);
    if (!why) why = plan(cmd, start, m);
    if (why) {
      log("command #" + std::to_string(cmd.id) + " rejected: " + *why);
      acks.push_back({cmd.id, AckStatus::Rejected});
      // same as ros_reject(): inside an approximated sequence the robot brakes,
      // planned exact motions finish; the queue is always dropped
      const bool open = !planned_.empty() ? planned_.back().command.approx_mm > 0.0
                                          : (active_ && active_->command.approx_mm > 0.0);
      if (open) stopAll(acks);
      drainQueue(acks);
      return;
    }
    if ((cmd.tool != 0 || cmd.base != 0) && !warned_tool_base_) {
      warned_tool_base_ = true;
      log("note: the simulator ignores TOOL_DATA/BASE_DATA - poses are flange in robot base");
    }
    planned_.push_back(m);
    state_.busy = true;
    acks.push_back({cmd.id, AckStatus::Accepted});
  }
}

bool RobotSimulator::activateNext(std::vector<RobotAck>& acks) {
  if (planned_.empty()) return false;
  ActiveMotion next = planned_.front();
  planned_.pop_front();
  // after an approximation the motion starts where the previous one was left
  ActiveMotion m;
  if (const auto why = plan(next.command, state_.axes, m)) {
    log("command #" + std::to_string(next.command.id) + " cannot start from the blend point: " + *why);
    acks.push_back({next.command.id, AckStatus::Aborted});
    stopAll(acks);
    drainQueue(acks);
    return false;
  }
  active_ = m;
  state_.busy = true;
  state_.active_command_id = m.command.id;
  return true;
}

double RobotSimulator::remainingDistanceMm(const ActiveMotion& m) const {
  const Frame now = forwardKinematics(options_.model, state_.axes);
  const Frame end = m.linear ? m.command.pose : forwardKinematics(options_.model, m.target_axes);
  const double dx = end.x - now.x, dy = end.y - now.y, dz = end.z - now.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

void RobotSimulator::motionLoop() {
  constexpr auto kTick = 5ms;
  auto last = Clock::now();
  while (running_) {
    std::this_thread::sleep_for(kTick);
    const auto now = Clock::now();
    const double dt = std::chrono::duration<double>(now - last).count();
    last = now;

    // Acks are collected under the lock and sent afterwards.
    std::vector<RobotAck> acks;
    {
      std::lock_guard<std::mutex> lock(mutex_);

      if (abort_requested_) {
        abort_requested_ = false;
        stopAll(acks);
        drainQueue(acks);
      }

      planAhead(acks);
      if (!active_) activateNext(acks);

      if (active_ && state_.drives_ready) {
        auto& m = *active_;
        if (!m.waiting) {
          m.progress = std::min(1.0, m.progress + dt * (state_.override_percent / 100.0) / m.duration_s);
        }
        const double s = m.progress;
        if (m.linear) {
          const Frame pose = linearPose(m, s);
          if (const auto ik = inverseKinematicsNearest(options_.model, pose, state_.axes)) state_.axes = *ik;
        } else {
          for (std::size_t i = 0; i < kNumAxes; ++i) {
            state_.axes[i] = m.start_axes[i] + (m.target_axes[i] - m.start_axes[i]) * s;
          }
        }
        state_.tcp = forwardKinematics(options_.model, state_.axes);

        const bool approximated = m.command.approx_mm > 0.0;
        const bool in_blend_zone =
            approximated && (m.progress >= 1.0 || (m.progress >= 0.5 && remainingDistanceMm(m) <= m.command.approx_mm));
        if (in_blend_zone) {
          if (!planned_.empty()) {
            acks.push_back({m.command.id, AckStatus::Done});
            active_.reset();
            activateNext(acks);
          } else {
            m.waiting = true;  // like the KRC: wait at the start of the approximation arc
          }
        } else if (!approximated && m.progress >= 1.0) {
          acks.push_back({m.command.id, AckStatus::Done});
          active_.reset();
          activateNext(acks);
        }
        state_.busy = active_.has_value() || !planned_.empty();
      }
    }
    for (const auto& ack : acks) sendAck(ack.id, ack.status);
  }
}

}  // namespace kuka_bridge::sim
