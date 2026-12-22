// Gamepad access through GLFW (Xbox, PlayStation, Switch Pro and everything
// else in the SDL mapping database built into GLFW).
#pragma once

#include <array>
#include <string>

#include "kuka_bridge/teleop.hpp"

namespace kuka_bridge {

class Gamepad {
 public:
  // Named after the Xbox layout. PlayStation: A = cross, B = circle, X = square, Y = triangle, LB = L1.
  enum Button { A, B, X, Y, LB, DpadUp, DpadDown, DpadLeft, DpadRight, kButtonCount };

  // Reads the first usable gamepad. Main thread only (GLFW).
  void poll();

  bool connected() const { return connected_; }
  const std::string& name() const { return name_; }
  // A joystick is plugged in, but GLFW has no gamepad mapping for it.
  const std::string& unmappedName() const { return unmapped_; }

  bool held(Button b) const { return now_[b]; }
  bool pressed(Button b) const { return now_[b] && !before_[b]; }  // edge, this frame

  // Stick assignment (dead zone and response curve applied), see the table in the GUI.
  TeleopInput teleopInput(TeleopMode mode) const;

 private:
  bool connected_ = false;
  std::string name_;
  std::string unmapped_;
  std::array<bool, kButtonCount> now_{};
  std::array<bool, kButtonCount> before_{};
  // up / right positive, triggers 0..1
  double left_x_ = 0.0, left_y_ = 0.0, right_x_ = 0.0, right_y_ = 0.0;
  double left_trigger_ = 0.0, right_trigger_ = 0.0;
};

}  // namespace kuka_bridge
