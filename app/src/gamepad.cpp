#include "gamepad.hpp"

#include <GLFW/glfw3.h>

namespace kuka_bridge {

void Gamepad::poll() {
  before_ = now_;
  const bool was_connected = connected_;
  connected_ = false;
  now_.fill(false);
  left_x_ = left_y_ = right_x_ = right_y_ = left_trigger_ = right_trigger_ = 0.0;
  unmapped_.clear();

  for (int id = GLFW_JOYSTICK_1; id <= GLFW_JOYSTICK_LAST; ++id) {
    if (glfwJoystickPresent(id) == GLFW_FALSE) continue;
    GLFWgamepadstate s;
    if (glfwJoystickIsGamepad(id) == GLFW_FALSE || glfwGetGamepadState(id, &s) == GLFW_FALSE) {
      const char* n = glfwGetJoystickName(id);
      if (unmapped_.empty()) unmapped_ = n != nullptr ? n : "unknown device";
      continue;
    }
    const char* n = glfwGetGamepadName(id);
    name_ = n != nullptr ? n : "gamepad";
    connected_ = true;

    const auto button = [&](int b) { return s.buttons[b] == GLFW_PRESS; };
    now_[A] = button(GLFW_GAMEPAD_BUTTON_A);
    now_[B] = button(GLFW_GAMEPAD_BUTTON_B);
    now_[X] = button(GLFW_GAMEPAD_BUTTON_X);
    now_[Y] = button(GLFW_GAMEPAD_BUTTON_Y);
    now_[LB] = button(GLFW_GAMEPAD_BUTTON_LEFT_BUMPER);
    now_[DpadUp] = button(GLFW_GAMEPAD_BUTTON_DPAD_UP);
    now_[DpadDown] = button(GLFW_GAMEPAD_BUTTON_DPAD_DOWN);
    now_[DpadLeft] = button(GLFW_GAMEPAD_BUTTON_DPAD_LEFT);
    now_[DpadRight] = button(GLFW_GAMEPAD_BUTTON_DPAD_RIGHT);

    const auto axis = [&](int a) { return static_cast<double>(s.axes[a]); };
    left_x_ = axis(GLFW_GAMEPAD_AXIS_LEFT_X);
    left_y_ = -axis(GLFW_GAMEPAD_AXIS_LEFT_Y);  // GLFW: down is positive
    right_x_ = axis(GLFW_GAMEPAD_AXIS_RIGHT_X);
    right_y_ = -axis(GLFW_GAMEPAD_AXIS_RIGHT_Y);
    left_trigger_ = (axis(GLFW_GAMEPAD_AXIS_LEFT_TRIGGER) + 1.0) / 2.0;  // GLFW: released = -1
    right_trigger_ = (axis(GLFW_GAMEPAD_AXIS_RIGHT_TRIGGER) + 1.0) / 2.0;
    break;
  }
  if (!was_connected) before_ = now_;  // no button edges on the first frame after plugging in
}

TeleopInput Gamepad::teleopInput(TeleopMode mode) const {
  TeleopInput in;
  in.connected = connected_;
  in.deadman = connected_ && held(LB);
  const double triggers = shapeStick(right_trigger_) - shapeStick(left_trigger_);
  const double dpad_x = (held(DpadRight) ? 1.0 : 0.0) - (held(DpadLeft) ? 1.0 : 0.0);
  if (mode == TeleopMode::Axis) {
    in.axes = {shapeStick(left_x_),   shapeStick(left_y_), -shapeStick(right_y_),  // forearm up = A3 negative
               shapeStick(right_x_), triggers,            dpad_x};
  } else {
    // seen from behind the robot: forward = +X, left = +Y, up = +Z
    in.axes = {shapeStick(left_y_),    -shapeStick(left_x_), shapeStick(right_y_),
               -shapeStick(right_x_), triggers,             dpad_x};
  }
  return in;
}

}  // namespace kuka_bridge
