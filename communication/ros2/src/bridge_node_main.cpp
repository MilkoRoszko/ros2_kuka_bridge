// Headless ROS 2 bridge: ros2 run kuka_agilus_bridge kuka_bridge_node --ros-args --params-file <yaml>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "kuka_bridge/kuka_bridge_node.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    auto node = std::make_shared<kuka_bridge::KukaBridgeNode>();
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("kuka_bridge"), "%s", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
