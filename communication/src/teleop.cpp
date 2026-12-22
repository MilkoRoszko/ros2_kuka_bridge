#include "kuka_bridge/teleop.hpp"

#include <algorithm>
#include <cmath>

#include "kuka_bridge/kuka_math.hpp"

namespace kuka_bridge {

using namespace std::chrono_literals;

namespace {

constexpr auto kPeriod = 10ms;
constexpr auto kHoldAfterStop = 500ms;    // ros_after_stop() drops everything that arrives too early
constexpr double kStubFraction = 0.25;    // closing segment, relative to the last segment
constexpr double kLimitMarginDeg = 1.0;   // distance kept from the software limits
constexpr double kRampPerSecond = 3.0;    // full stick is reached after 1/3 s
constexpr double kMinSegmentMm = 1.0;     // slower motion uses longer (not shorter) segments
constexpr double kMinSegmentDeg = 0.2;
constexpr double kMaxSegmentS = 0.5;
constexpr double kStillDeg = 0.02;
// Data sheet KR 6 R900 sixx, deg/s at 100 %.
constexpr AxisArray kMaxAxisSpeed{360.0, 300.0, 360.0, 381.0, 388.0, 615.0};
// Cartesian motion that needs more than this is too close to a singularity.
constexpr double kMaxCartesianAxisFraction = 0.25;

double norm3(double a, double b, double c) { return std::sqrt(a * a + b * b + c * c); }

}  // namespace

double shapeStick(double value, double dead_zone) {
  if (!std::isfinite(value)) return 0.0;
  const double mag = std::min(std::abs(value), 1.0);
  if (mag <= dead_zone) return 0.0;
  const double t = (mag - dead_zone) / (1.0 - dead_zone);
  return std::copysign(t * t, value);
}

TeleopSettings TeleopSettings::fromConfig(const BridgeConfig& c) {
  TeleopSettings s;
  s.max_lin_mm_s = std::min(c.teleop_max_lin_mm_s, c.max_lin_velocity_mm_s);
  s.max_rot_deg_s = c.teleop_max_rot_deg_s;
  s.max_axis_deg_s = c.teleop_max_axis_deg_s;
  s.segment_ms = c.teleop_segment_ms;
  s.lookahead = c.teleop_lookahead;
  return s;
}

// -------------------------------------------------------------- transforms

Teleop::Transform Teleop::toTransform(const Frame& f) { return {abcToMatrix(f.a, f.b, f.c), {f.x, f.y, f.z}}; }

Frame Teleop::toFrame(const Transform& t) {
  Frame f;
  f.x = t.p.x;
  f.y = t.p.y;
  f.z = t.p.z;
  matrixToAbc(t.r, f.a, f.b, f.c);
  return f;
}

Teleop::Transform Teleop::mul(const Transform& a, const Transform& b) {
  const Vec3 v = a.r * b.p;
  return {a.r * b.r, {a.p.x + v.x, a.p.y + v.y, a.p.z + v.z}};
}

Teleop::Transform Teleop::inverse(const Transform& t) {
  const Mat3 r = transpose(t.r);
  const Vec3 v = r * t.p;
  return {r, {-v.x, -v.y, -v.z}};
}

// --------------------------------------------------------------- interface

Teleop::Teleop(std::shared_ptr<KukaClient> client, LogFn log)
    : client_(std::move(client)), log_(std::move(log)), settings_(TeleopSettings::fromConfig(client_->config())) {
  thread_ = std::thread(&Teleop::run, this);
}

Teleop::~Teleop() {
  running_ = false;
  if (thread_.joinable()) thread_.join();
}

void Teleop::setInput(const TeleopInput& input) {
  std::lock_guard<std::mutex> lock(mutex_);
  input_ = input;
  input_time_ = Clock::now();
}

void Teleop::setSettings(const TeleopSettings& settings) {
  std::lock_guard<std::mutex> lock(mutex_);
  settings_ = settings;
}

TeleopSettings Teleop::settings() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return settings_;
}

TeleopStatus Teleop::status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return status_;
}

void Teleop::setStatus(TeleopPhase phase, std::string text) {
  std::lock_guard<std::mutex> lock(mutex_);
  status_.phase = phase;
  status_.text = std::move(text);
}

// ------------------------------------------------------------------ thread

void Teleop::run() {
  auto last = Clock::now();
  while (running_) {
    const auto now = Clock::now();
    step(now, std::chrono::duration<double>(now - last).count());
    last = now;
    moving_ = stream_open_ || !own_.empty();
    std::this_thread::sleep_for(kPeriod);
  }
  if (stream_open_ || !own_.empty()) stop("teleop closed", true, true);
  moving_ = false;
}

void Teleop::stop(const std::string& reason, bool send_abort, bool latch) {
  if (send_abort) {
    std::string err;
    if (!client_->abort(&err) && log_) log_(LogLevel::Error, "teleop: abort failed: " + err);
  }
  if (log_) log_(latch ? LogLevel::Warn : LogLevel::Info, "teleop stopped: " + reason);
  own_.clear();
  stream_open_ = false;
  target_valid_ = false;
  armed_ = false;
  still_count_ = 0;
  hold_until_ = Clock::now() + kHoldAfterStop;
  if (latch) {
    need_release_ = true;
    latch_reason_ = reason;
  }
}

void Teleop::step(Clock::time_point now, double dt) {
  TeleopInput in;
  TeleopSettings s;
  Clock::time_point input_time;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    in = input_;
    s = settings_;
    input_time = input_time_;
  }
  const BridgeConfig cfg = client_->config();
  const auto state = client_->latestState();

  // --- robot standing still? (needed before the target is taken from the state)
  if (state && state->sequence != last_seq_) {
    bool same = !state->busy;
    for (std::size_t i = 0; i < kNumAxes; ++i) same = same && std::abs(state->axes[i] - last_axes_[i]) < kStillDeg;
    still_count_ = same ? still_count_ + 1 : 0;
    last_seq_ = state->sequence;
    last_axes_ = state->axes;
  }

  // --- what happened to our commands? ---
  bool foreign = false;
  std::string failure;
  for (const auto& r : client_->recentCommands(64)) {
    const auto it = std::find(own_.begin(), own_.end(), r.command.id);
    if (it == own_.end()) {
      foreign = foreign || !isFinal(r.status);
    } else if (isFinal(r.status)) {
      if (r.status != CommandStatus::Done) failure = std::string(toString(r.status)) + " (" + r.detail + ")";
      own_.erase(it);
    }
  }
  const bool on_robot = stream_open_ || !own_.empty();
  if (!on_robot) target_valid_ = false;
  if (on_robot) still_count_ = 0;

  // --- conditions for any motion ---
  const char* blocked = nullptr;
  if (!s.enabled) blocked = "off";
  else if (!in.connected) blocked = "no gamepad";
  else if (now - input_time > kInputTimeout) blocked = "gamepad input timed out";
  else if (!client_->isConnected()) blocked = "robot not connected";
  else if (!state || !client_->isStateFresh()) blocked = "robot state is stale";
  else if (!state->drives_ready) blocked = "drives not ready";
  if (blocked != nullptr) {
    if (on_robot) stop(blocked, true, true);
    armed_ = false;
    need_release_ = true;
    if (!s.enabled) latch_reason_.clear();
    setStatus(s.enabled ? TeleopPhase::Blocked : TeleopPhase::Off, blocked);
    return;
  }
  // The robot (or whoever pressed ABORT) has already stopped the rest.
  if (!failure.empty()) stop("segment " + failure, false, true);
  else if (on_robot && foreign) stop("another source sent a motion command", true, true);

  if (!in.deadman) {
    if (stream_open_ || !own_.empty()) stop("deadman released", true, false);
    armed_ = false;
    need_release_ = false;
    latch_reason_.clear();
    setStatus(TeleopPhase::Ready, "hold the deadman button to move");
    return;
  }
  if (need_release_) {
    setStatus(TeleopPhase::Blocked, latch_reason_.empty() ? "release the deadman button first"
                                                          : latch_reason_ + " - release the deadman button");
    return;
  }

  // --- requested motion ---
  Vec6 want = in.axes;
  for (double& v : want) v = std::isfinite(v) ? std::clamp(v, -1.0, 1.0) : 0.0;
  const auto isZero = [](const Vec6& v) { return std::all_of(v.begin(), v.end(), [](double x) { return x == 0.0; }); };
  if (!armed_) {
    if (!isZero(want)) {
      setStatus(TeleopPhase::Blocked, "centre the sticks first");
      return;
    }
    armed_ = true;
  }
  if (s.mode != mode_ || s.frame != frame_) {
    if (on_robot) {
      want.fill(0.0);  // finish the current motion first
    } else {
      mode_ = s.mode;
      frame_ = s.frame;
      armed_ = false;
      return;
    }
  }

  Kind kind = Kind::None;
  if (!isZero(want)) {
    if (mode_ == TeleopMode::Axis) {
      kind = Kind::Axis;
    } else {
      kind = (want[3] != 0.0 || want[4] != 0.0 || want[5] != 0.0) ? Kind::Rotation : Kind::Translation;
      for (std::size_t k : {std::size_t{0}, std::size_t{3}}) {  // diagonal is not faster
        const double n = norm3(want[k], want[k + 1], want[k + 2]);
        if (n > 1.0) for (std::size_t i = k; i < k + 3; ++i) want[i] /= n;
      }
    }
  }

  const int lookahead = std::clamp(s.lookahead, 1, cfg.max_inflight_commands);
  const bool slot_free = static_cast<int>(own_.size()) < lookahead;
  const double seg_nominal = std::clamp(s.segment_ms, 50, 500) / 1000.0;

  // Ends the open stream with an exact stop a little further along the path.
  const auto closeStream = [&] {
    if (static_cast<int>(own_.size()) >= cfg.max_inflight_commands) return;  // retry in the next step
    const SendResult r = sendTarget(kind_, last_.stub_axes, last_.stub_tcp, last_.velocity, 0.0);
    if (!r.ok) {
      stop(r.error, true, true);
      return;
    }
    own_.push_back(r.id);
    last_.axes = last_.stub_axes;
    last_.tcp = last_.stub_tcp;
    stream_open_ = false;
  };

  if (kind == Kind::None || (stream_open_ && kind != kind_)) {
    if (stream_open_) closeStream();
    if (kind == Kind::None) {
      if (stream_open_ || !own_.empty()) setStatus(TeleopPhase::Moving, "MOVING - stopping");
      else if (armed_) setStatus(TeleopPhase::Ready, "ready");
    }
    return;
  }

  if (!target_valid_) {
    std::string why;
    if (foreign) why = "waiting for the running command";
    else if (now < hold_until_ || still_count_ < 2) why = "waiting for the robot to stand still";
    else if (seed(why)) target_valid_ = true;
    if (!target_valid_) {
      setStatus(TeleopPhase::Blocked, why);
      return;
    }
  }
  if (!stream_open_) {
    u_.fill(0.0);
    budget_s_ = std::max(budget_s_, std::min(2, lookahead) * seg_nominal);
  }
  // The robot must not get segments faster than they are meant to be driven,
  // otherwise a quick robot (e.g. PTP at min. 1 %) would exceed the set speed.
  budget_s_ = std::min(budget_s_ + dt, lookahead * kMaxSegmentS);
  if (!slot_free) return;

  // --- next segment ---
  Vec6 u = u_;
  for (std::size_t i = 0; i < 6; ++i) {
    const double max_step = kRampPerSecond * seg_nominal;
    // reducing the speed or changing direction is applied at once
    if (std::abs(want[i]) <= std::abs(u[i]) || want[i] * u[i] < 0.0) u[i] = want[i] * u[i] < 0.0 ? 0.0 : want[i];
    u[i] += std::clamp(want[i] - u[i], -max_step, max_step);
  }
  const double scale = std::clamp(s.speed_scale, 0.0, 1.0);
  const double lin = norm3(u[0], u[1], u[2]) * s.max_lin_mm_s * scale;
  const double rot = norm3(u[3], u[4], u[5]) * s.max_rot_deg_s * scale;
  double axis = 0.0;
  for (double v : u) axis = std::max(axis, std::abs(v) * s.max_axis_deg_s * scale);
  double seg_s = kMaxSegmentS;
  if (kind == Kind::Axis) {
    if (axis > 0.0) seg_s = std::min(seg_s, kMinSegmentDeg / axis);
  } else {
    if (lin > 0.0) seg_s = std::min(seg_s, kMinSegmentMm / lin);
    if (rot > 0.0) seg_s = std::min(seg_s, kMinSegmentDeg / rot);
  }
  seg_s = std::max(seg_s, seg_nominal);
  if (budget_s_ < seg_s) return;

  std::string why;
  const auto seg = plan(kind, s, u, seg_s, why);
  if (!seg) {
    if (stream_open_) closeStream();
    setStatus(TeleopPhase::Blocked, why);
    return;
  }
  const double approx = cfg.max_inflight_commands >= 2 && lookahead >= 2 ? std::min(seg->approx_mm, cfg.max_approx_mm) : 0.0;
  const SendResult r = sendTarget(kind, seg->axes, seg->tcp, seg->velocity, approx);
  if (!r.ok) {
    stop(r.error, stream_open_ || !own_.empty(), true);
    return;
  }
  own_.push_back(r.id);
  last_ = *seg;
  u_ = u;
  kind_ = kind;
  budget_s_ -= seg_s;
  stream_open_ = approx > 0.0;
  setStatus(TeleopPhase::Moving, why.empty() ? "MOVING" : "MOVING - " + why);
}

// ---------------------------------------------------------------- planning

bool Teleop::seed(std::string& why) {
  const auto state = client_->latestState();
  if (!state) {
    why = "no robot state";
    return false;
  }
  last_ = Segment{};
  last_.axes = state->axes;
  tool_ = std::max(state->tool, 0);
  base_ = std::max(state->base, 0);
  if (mode_ == TeleopMode::Axis) return true;

  if (state->tool < 0 || state->base < 0) {
    why = "no tool/base active on the robot - select them on the smartPAD";
    return false;
  }
  if (state->tool != 0 && state->base != 0) {
    // one of them must be the null frame, otherwise the flange pose (and so
    // the reachability) cannot be derived from the reported TCP
    why = "Cartesian teleop needs tool 0 or base 0";
    return false;
  }
  last_.tcp = toTransform(state->tcp);
  const Transform flange = toTransform(forwardKinematics(model_, state->axes));
  if (state->tool == 0) {
    to_flange_left_ = mul(flange, inverse(last_.tcp));
    to_flange_right_ = Transform{};
  } else {
    to_flange_left_ = Transform{};
    to_flange_right_ = mul(inverse(last_.tcp), flange);
  }
  return true;
}

bool Teleop::axisAllowed(std::size_t i, double from, double to) const {
  const double lo = model_.joints[i].lower_deg + kLimitMarginDeg;
  const double hi = model_.joints[i].upper_deg - kLimitMarginDeg;
  // moving back into the range is always allowed
  return (to >= lo || to >= from) && (to <= hi || to <= from);
}

std::optional<Teleop::Segment> Teleop::plan(Kind kind, const TeleopSettings& s, const Vec6& u, double seg_s,
                                            std::string& why) const {
  const double scale = std::clamp(s.speed_scale, 0.0, 1.0);
  Segment seg;
  seg.tcp = seg.stub_tcp = last_.tcp;

  if (kind == Kind::Axis) {
    seg.axes = seg.stub_axes = last_.axes;
    bool any = false;
    for (std::size_t i = 0; i < kNumAxes; ++i) {
      const double d = u[i] * s.max_axis_deg_s * scale * seg_s;
      if (d == 0.0) continue;
      if (!axisAllowed(i, last_.axes[i], last_.axes[i] + d * (1.0 + kStubFraction))) {
        why = "A" + std::to_string(i + 1) + " at its limit";  // the other axes keep moving
        continue;
      }
      seg.axes[i] += d;
      seg.stub_axes[i] += d * (1.0 + kStubFraction);
      any = true;
    }
    if (!any) return std::nullopt;
  } else {
    // --- Cartesian step in base or tool directions ---
    const auto advance = [&](double t) {
      const Vec3 v{u[0] * s.max_lin_mm_s * scale * t, u[1] * s.max_lin_mm_s * scale * t,
                   u[2] * s.max_lin_mm_s * scale * t};
      const Vec3 w{u[5], u[4], u[3]};  // C about X, B about Y, A about Z
      const double wn = norm3(w.x, w.y, w.z);
      Mat3 dr;
      if (wn > 0.0) {
        dr = axisAngle({w.x / wn, w.y / wn, w.z / wn}, deg2rad(wn * s.max_rot_deg_s * scale * t));
      }
      Transform out = last_.tcp;
      const bool tool = frame_ == TeleopFrame::Tool;
      const Vec3 dp = tool ? last_.tcp.r * v : v;
      out.p = {out.p.x + dp.x, out.p.y + dp.y, out.p.z + dp.z};
      if (wn > 0.0) out.r = tool ? last_.tcp.r * dr : dr * last_.tcp.r;
      return out;
    };
    seg.tcp = advance(seg_s);
    seg.stub_tcp = advance(seg_s * (1.0 + kStubFraction));

    // --- reachable, inside the limits, not singular? ---
    const auto solve = [&](const Transform& tcp, const AxisArray& from, double t, AxisArray& out) {
      const auto ik = inverseKinematicsNearest(model_, toFrame(mul(mul(to_flange_left_, tcp), to_flange_right_)), from);
      if (!ik) {
        why = "edge of the workspace";
        return false;
      }
      for (std::size_t i = 0; i < kNumAxes; ++i) {
        if (!axisAllowed(i, from[i], (*ik)[i])) {
          why = "A" + std::to_string(i + 1) + " at its limit";
          return false;
        }
        if (std::abs((*ik)[i] - from[i]) > kMaxAxisSpeed[i] * kMaxCartesianAxisFraction * t) {
          why = "too close to a singularity (A" + std::to_string(i + 1) + ") - use axis mode";
          return false;
        }
      }
      out = *ik;
      return true;
    };
    if (!solve(seg.tcp, last_.axes, seg_s, seg.axes)) return std::nullopt;
    if (!solve(seg.stub_tcp, seg.axes, seg_s * kStubFraction, seg.stub_axes)) return std::nullopt;
  }

  // --- velocity and approximation ---
  const Vec3 a = kind == Kind::Axis ? Vec3{} : last_.tcp.p;
  const double length = norm3(seg.tcp.p.x - a.x, seg.tcp.p.y - a.y, seg.tcp.p.z - a.z);
  if (kind == Kind::Translation) {
    seg.velocity = length / seg_s;
    seg.approx_mm = std::max(0.3 * length, 0.3);
  } else {
    double percent = 0.0;
    for (std::size_t i = 0; i < kNumAxes; ++i) {
      percent = std::max(percent, 100.0 * std::abs(seg.axes[i] - last_.axes[i]) / (seg_s * kMaxAxisSpeed[i]));
    }
    // $VEL_AXIS is an integer. Rounding down: a slightly slower robot keeps
    // the stream continuous, a faster one would have to wait for the next segment.
    seg.velocity = std::clamp(std::floor(percent), 1.0, std::max(1.0, client_->config().max_ptp_velocity_percent));
    const Frame f0 = forwardKinematics(model_, last_.axes);
    const Frame f1 = forwardKinematics(model_, seg.axes);
    seg.approx_mm = std::max(0.3 * norm3(f1.x - f0.x, f1.y - f0.y, f1.z - f0.z), 1.0);
  }
  return seg;
}

SendResult Teleop::sendTarget(Kind kind, const AxisArray& axes, const Transform& tcp, double velocity,
                              double approx_mm) {
  RobotCommand c;
  c.type = kind == Kind::Translation ? CommandType::LinCart : CommandType::PtpAxis;
  c.velocity = velocity;
  c.tool = tool_;
  c.base = base_;
  c.axes = axes;
  if (c.type == CommandType::LinCart) c.pose = toFrame(tcp);
  c.approx_mm = approx_mm;
  c.quiet = true;
  return client_->send(c);
}

}  // namespace kuka_bridge
