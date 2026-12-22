// Gamepad teleoperation: turns stick deflections into short motion segments.
//
// EKI is not real-time, so there is no velocity interface. Instead a stream
// of short segments is sent, each one approximated (approx_mm > 0) into the
// next, and never more than `lookahead` of them are on the robot at once.
// If the PC stops sending, the robot stops by itself after those segments.
//
//   sticks centred       -> one short closing segment with an exact stop
//   deadman released, gamepad unplugged, input older than kInputTimeout,
//   stale robot state... -> KukaClient::abort() (brakes immediately)
//
// Translations are sent as LIN. Rotations and axis jogging are sent as PTP to
// axis targets, because their speed can be controlled that way ($VEL.CP has
// no effect on a pure rotation). Cartesian targets are checked with the PC
// kinematics first: an unreachable LIN would stop the KRL program.
//
// This is NOT a safety function - the enabling switch and E-stop are.
//
// No GLFW/ImGui here: the GUI feeds TeleopInput, tests can do the same.
// All public methods are thread-safe; motion is generated in an own thread.
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "kuka_bridge/kinematics.hpp"
#include "kuka_bridge/kuka_client.hpp"

namespace kuka_bridge {

enum class TeleopMode { Axis, Cartesian };
enum class TeleopFrame { Base, Tool };  // Cartesian mode: directions of the active base or tool

struct TeleopInput {
  bool connected = false;
  bool deadman = false;
  // -1..1, dead zone and response curve already applied.
  //   Axis mode      A1..A6
  //   Cartesian mode X, Y, Z, then rotation about Z (A), Y (B), X (C)
  std::array<double, 6> axes{};
};

struct TeleopSettings {
  bool enabled = false;
  TeleopMode mode = TeleopMode::Axis;
  TeleopFrame frame = TeleopFrame::Base;
  double speed_scale = 0.5;  // 0..1, multiplies the limits below
  // from BridgeConfig
  double max_lin_mm_s = 50.0;
  double max_rot_deg_s = 15.0;
  double max_axis_deg_s = 15.0;
  int segment_ms = 150;
  int lookahead = 3;

  static TeleopSettings fromConfig(const BridgeConfig& config);
};

enum class TeleopPhase { Off, Blocked, Ready, Moving };

struct TeleopStatus {
  TeleopPhase phase = TeleopPhase::Off;
  std::string text;
};

// Dead zone (rescaled, so motion starts at 0) + quadratic response.
double shapeStick(double value, double dead_zone = 0.15);

class Teleop {
 public:
  using LogFn = std::function<void(LogLevel, const std::string&)>;
  static constexpr std::chrono::milliseconds kInputTimeout{200};

  explicit Teleop(std::shared_ptr<KukaClient> client, LogFn log = {});
  ~Teleop();  // brakes if a teleop motion is running
  Teleop(const Teleop&) = delete;
  Teleop& operator=(const Teleop&) = delete;

  // Must be called continuously (every GUI frame), also without a change.
  void setInput(const TeleopInput& input);
  void setSettings(const TeleopSettings& settings);
  TeleopSettings settings() const;
  TeleopStatus status() const;
  bool moving() const { return moving_; }  // teleop segments are on the robot

 private:
  using Clock = std::chrono::steady_clock;
  using Vec6 = std::array<double, 6>;
  enum class Kind { None, Axis, Translation, Rotation };

  struct Transform {
    Mat3 r;
    Vec3 p;  // mm
  };
  static Transform toTransform(const Frame& f);
  static Frame toFrame(const Transform& t);
  static Transform mul(const Transform& a, const Transform& b);
  static Transform inverse(const Transform& t);

  struct Segment {
    AxisArray axes{};      // target
    Transform tcp;
    AxisArray stub_axes{};  // where the closing segment would end
    Transform stub_tcp;
    double velocity = 0.0;  // LIN: mm/s, PTP: %
    double approx_mm = 0.0;
  };

  void run();
  void step(Clock::time_point now, double dt);
  void setStatus(TeleopPhase phase, std::string text);
  // Forgets the running stream. send_abort: brake the robot as well.
  // latch: the deadman must be released before the next motion.
  void stop(const std::string& reason, bool send_abort, bool latch);
  bool seed(std::string& why);  // takes the reported position as the start of a stream
  std::optional<Segment> plan(Kind kind, const TeleopSettings& s, const Vec6& u, double seg_s, std::string& why) const;
  bool axisAllowed(std::size_t i, double from, double to) const;
  SendResult sendTarget(Kind kind, const AxisArray& axes, const Transform& tcp, double velocity, double approx_mm);

  std::shared_ptr<KukaClient> client_;
  LogFn log_;
  const KinematicModel model_ = KinematicModel::kr6R900Sixx();

  mutable std::mutex mutex_;  // guards the four members below
  TeleopInput input_;
  Clock::time_point input_time_{};
  TeleopSettings settings_;
  TeleopStatus status_;

  std::atomic<bool> running_{true};
  std::atomic<bool> moving_{false};

  // --- only used by the teleop thread ---
  bool armed_ = false;          // deadman held and sticks were centred once
  bool need_release_ = true;    // deadman must be released first
  std::string latch_reason_;
  Clock::time_point hold_until_{};  // no new motion after an abort until the robot has cleaned up
  std::vector<int> own_;        // teleop commands without a final answer
  bool stream_open_ = false;    // the last segment was approximated: a successor must follow
  Kind kind_ = Kind::None;      // of the open stream
  TeleopMode mode_ = TeleopMode::Axis;
  TeleopFrame frame_ = TeleopFrame::Base;
  Vec6 u_{};                    // ramped input
  double budget_s_ = 0.0;       // motion time that may be sent now (limits the average speed)
  Segment last_;                // last_.axes / last_.tcp = current end of the stream
  bool target_valid_ = false;
  int tool_ = 0;
  int base_ = 0;
  Transform to_flange_left_;    // flange = left * tcp * right
  Transform to_flange_right_;
  // standstill detection
  int last_seq_ = -1;
  AxisArray last_axes_{};
  int still_count_ = 0;

  std::thread thread_;  // last member: starts when everything else is ready
};

}  // namespace kuka_bridge
