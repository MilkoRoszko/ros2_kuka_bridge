// ImGui control panel for the KUKA bridge.
//
// GuiApp only draws; all robot communication goes through KukaClient (and,
// when built with ROS 2, the same client is shared with KukaBridgeNode).
#pragma once

#include <chrono>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "gamepad.hpp"
#include "kuka_bridge/config.hpp"
#include "kuka_bridge/kuka_client.hpp"
#include "kuka_bridge/teleop.hpp"

#ifdef KUKA_GUI_WITH_SIM
#include "robot_simulator.hpp"
#endif

namespace kuka_bridge {

#ifdef KUKA_BRIDGE_WITH_ROS2
class KukaBridgeNode;
#endif

class GuiApp {
 public:
  GuiApp(BridgeConfig config, std::string config_path);
  ~GuiApp();

  // Call once per frame between ImGui::NewFrame() and ImGui::Render().
  void draw();
  bool quitRequested() const { return quit_requested_; }

  std::shared_ptr<KukaClient> client() const { return client_; }
  void connect();
  void shutdown();  // disconnects and stops the simulator
  // Starts the built-in simulator on 127.0.0.1 (false if not compiled in or failed).
  bool startBuiltInSimulator();

#ifdef KUKA_BRIDGE_WITH_ROS2
  void attachRos(std::shared_ptr<KukaBridgeNode> node) { ros_node_ = std::move(node); }
  void detachRos() { ros_node_.reset(); }
#endif

 private:
  struct LogLine {
    std::chrono::system_clock::time_point time;
    LogLevel level;
    std::string text;
  };

  // One point of the sequence panel (continuous motion).
  struct Waypoint {
    CommandType type = CommandType::PtpAxis;
    AxisArray axes{};  // PtpAxis
    Frame pose;        // PtpCart / LinCart
    double velocity = 10.0;
    int tool = 0;
    int base = 0;
  };

  void drawMenuBar();
  void drawConnectionWindow();
  void drawStateWindow();
  void drawMotionWindow();
  void drawManualTab(const std::optional<RobotState>& state, bool can_move, bool can_jog);
  void drawGamepadTab();
  void updateTeleop();  // gamepad buttons + input for the teleop thread, every frame
  void drawCommandsWindow();
  void drawSequenceWindow();
  void runSequence();
  void drawLogWindow();
  void drawAbortButton();
  void handleShortcuts();

  void addLog(LogLevel level, const std::string& text);
  void reportSend(const SendResult& result, const char* what);
  bool motionAllowed() const;
  // Single command from the motion panel (uses approx_mm_).
  SendResult sendSingle(CommandType type, const AxisArray& axes, const Frame& pose, double velocity);

  BridgeConfig config_;
  std::string config_path_;
  std::shared_ptr<KukaClient> client_;

  // connection panel buffers
  char ip_buffer_[64] = {};
  int state_port_ = 0;
  int command_port_ = 0;

  // motion panel
  bool motion_armed_ = false;
  int override_ui_ = 10;
  double axis_target_[6] = {0, -90, 90, 0, 0, 0};
  double cart_target_[6] = {0, 0, 0, 0, 0, 0};
  float ptp_velocity_ = 10.0f;
  float lin_velocity_ = 100.0f;
  int tool_ = 1;
  int base_ = 0;
  float jog_step_deg_ = 5.0f;
  float jog_step_mm_ = 10.0f;
  float approx_mm_ = 0.0f;  // single commands: 0 = exact stop

  // sequence panel
  std::vector<Waypoint> waypoints_;
  float seq_approx_mm_ = 10.0f;
  int seq_repeat_ = 1;
  int last_sequence_id_ = 0;

  // log panel
  mutable std::mutex log_mutex_;
  std::deque<LogLine> log_;
  int log_min_level_ = 1;  // Info
  bool log_autoscroll_ = true;

  // gamepad teleoperation
  Gamepad gamepad_;
  std::unique_ptr<Teleop> teleop_;
  TeleopSettings teleop_settings_;
  bool teleop_on_ = false;

  bool quit_requested_ = false;
  bool show_demo_ = false;

#ifdef KUKA_GUI_WITH_SIM
  std::unique_ptr<sim::RobotSimulator> simulator_;
  void startSimulator();
  void stopSimulator();
#endif

#ifdef KUKA_BRIDGE_WITH_ROS2
  std::shared_ptr<KukaBridgeNode> ros_node_;
  void drawRosWindow();
#endif
};

}  // namespace kuka_bridge
