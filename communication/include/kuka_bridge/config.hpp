// Bridge configuration shared by the GUI, the ROS 2 node and the simulator.
//
// The same file (config/kuka_bridge.yaml) is a valid ROS 2 parameter file and
// can be read without ROS by loadConfigFile(), which understands the flat
// "key: value" subset used there (nesting is ignored, keys must be unique).
#pragma once

#include <string>
#include <vector>

namespace kuka_bridge {

struct BridgeConfig {
  // --- connection (must match kuka/EthernetKRL/*.xml) ---
  std::string robot_ip = "172.31.1.147";
  int state_port = 54600;
  int command_port = 54601;
  int connect_timeout_ms = 2000;
  int reconnect_interval_ms = 1000;
  int state_timeout_ms = 500;  // state older than this = stale

  // --- command handling ---
  int max_inflight_commands = 8;  // EKI memory holds 16 records per element
  double max_ptp_velocity_percent = 50.0;
  double max_lin_velocity_mm_s = 250.0;
  double default_ptp_velocity_percent = 10.0;
  double default_lin_velocity_mm_s = 100.0;
  int default_tool = 1;
  int default_base = 0;

  // --- ROS 2 ---
  std::vector<std::string> joint_names{"joint_a1", "joint_a2", "joint_a3",
                                       "joint_a4", "joint_a5", "joint_a6"};
  std::string base_frame_id = "base_link";
  bool accept_motion_commands = false;  // ROS topics may move the robot only if true
};

// Reads the file and overwrites the fields it contains. Unknown keys are
// reported in `warnings` (may be null). Returns false and fills `error` if
// the file cannot be read or a value has the wrong type.
bool loadConfigFile(const std::string& path, BridgeConfig& config, std::string* error,
                    std::vector<std::string>* warnings = nullptr);

// Basic sanity checks (ports, limits). Returns an empty string if valid.
std::string validate(const BridgeConfig& config);

}  // namespace kuka_bridge
