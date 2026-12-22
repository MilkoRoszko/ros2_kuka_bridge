// Software stand-in for the KRC side of the bridge.
//
// Emulates what kuka/Program/ros_bridge.src + ros_state.src do on the real
// controller: two TCP servers (state + commands), a FIFO command queue with
// the EKI memory limit, acknowledgements, override and abort.
//
// Continuous motion like the KRL program: up to `advance` commands are read,
// validated and planned ahead of the running motion (ACCEPTED is sent then).
// A command with Apo > 0 is left when the TCP is closer than Apo to its end
// point (and past half of the motion) - DONE is sent and the next planned
// motion starts from there, which cuts the corner. Without a planned
// successor the robot waits at that point, like the KRC at the start of the
// approximation arc. A rejected command drops the queue (ABORTED for each
// record) and, inside an approximated sequence, also stops the robot.
//
// Motion uses the KR 6 R900 sixx kinematics (same chain as the URDF):
//   PTP_AXIS  joint interpolation
//   PTP_CART  inverse kinematics (solution closest to the current axes),
//             then joint interpolation
//   LIN_CART  straight line + slerp, inverse kinematics in every step
// Not simulated: dynamics, acceleration ramps, TOOL_DATA / BASE_DATA (the
// reported TCP is always the flange in the robot base, tool = base = 0).
#pragma once

#include <atomic>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "kuka_bridge/kinematics.hpp"
#include "kuka_bridge/kuka_math.hpp"
#include "kuka_bridge/messages.hpp"
#include "kuka_bridge/tcp.hpp"

namespace kuka_bridge::sim {

class RobotSimulator {
 public:
  struct Options {
    std::string bind_address = "127.0.0.1";
    std::uint16_t state_port = 54600;    // 0 = pick a free port
    std::uint16_t command_port = 54601;  // 0 = pick a free port
    int state_period_ms = 20;
    double max_axis_speed_deg_s = 300.0;        // all axes, at 100 %
    double max_orientation_speed_deg_s = 180.0; // LIN orientation change
    std::size_t queue_limit = 16;               // EKI BUFFERING Limit
    std::size_t advance = 3;                    // $ADVANCE
    KinematicModel model = KinematicModel::kr6R900Sixx();  // limits = software limit switches
    AxisArray home{0.0, -90.0, 90.0, 0.0, 0.0, 0.0};
  };

  using LogFn = std::function<void(const std::string&)>;

  explicit RobotSimulator(Options options, LogFn log = {});
  ~RobotSimulator();
  RobotSimulator(const RobotSimulator&) = delete;
  RobotSimulator& operator=(const RobotSimulator&) = delete;

  bool start(std::string* error);
  void stop();

  std::uint16_t statePort() const { return state_listener_.port(); }
  std::uint16_t commandPort() const { return command_listener_.port(); }

  RobotState state() const;
  void setOperationMode(OperationMode mode);
  void setDrivesReady(bool ready);

 private:
  struct ActiveMotion {
    RobotCommand command;
    bool linear = false;       // true: Cartesian straight line (LIN)
    AxisArray start_axes{};
    AxisArray target_axes{};   // joint-interpolated motions
    Frame start_pose;          // LIN
    Quaternion start_q, end_q; // LIN
    double duration_s = 0.0;   // at 100 % override
    double progress = 0.0;     // 0..1
    bool waiting = false;      // approximated, no successor planned yet
  };

  void stateServerLoop();
  void commandServerLoop();
  void motionLoop();
  void sendAck(int id, AckStatus status);
  std::optional<std::string> validate(const RobotCommand& cmd) const;
  // Plans the motion from `start` (IK, path check). Returns an error text if impossible.
  std::optional<std::string> plan(const RobotCommand& cmd, const AxisArray& start, ActiveMotion& motion) const;
  Frame linearPose(const ActiveMotion& m, double s) const;
  // The following run with mutex_ held and collect acknowledgements.
  void planAhead(std::vector<RobotAck>& acks);
  void stopAll(std::vector<RobotAck>& acks);   // brake: everything planned is aborted
  void drainQueue(std::vector<RobotAck>& acks);
  bool activateNext(std::vector<RobotAck>& acks);
  double remainingDistanceMm(const ActiveMotion& m) const;
  void log(const std::string& msg) const;

  Options options_;
  LogFn log_;

  tcp::Listener state_listener_;
  tcp::Listener command_listener_;
  std::thread state_thread_;
  std::thread command_thread_;
  std::thread motion_thread_;
  std::atomic<bool> running_{false};

  mutable std::mutex mutex_;  // guards everything below
  RobotState state_;
  std::deque<RobotCommand> queue_;        // EKI memory (not read yet)
  std::deque<ActiveMotion> planned_;      // advance run (accepted, not started)
  std::optional<ActiveMotion> active_;    // main run
  bool abort_requested_ = false;
  bool warned_tool_base_ = false;

  std::mutex command_socket_mutex_;
  int command_fd_ = -1;  // valid while a command client is connected
};

}  // namespace kuka_bridge::sim
