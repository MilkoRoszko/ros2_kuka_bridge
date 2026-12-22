// ROS 2 interface of the bridge.
//
// Topics (relative names, node name "kuka_bridge" by default):
//   pub  joint_states              sensor_msgs/JointState      [rad]
//   pub  ~/tcp_pose                geometry_msgs/PoseStamped   [m, quaternion] active tool, frame
//                                                              base_frame_id if $ACT_BASE = 0,
//                                                              else "kuka_base_<n>" (not in TF)
//   pub  ~/connected               std_msgs/Bool               (transient local)
//   pub  ~/status                  diagnostic_msgs/DiagnosticStatus (2 Hz)
//   pub  ~/command_events          std_msgs/String             "id=12 type=PTP_AXIS status=DONE"
//   sub  ~/joint_command           sensor_msgs/JointState      -> PTP axis  (positions in rad)
//   sub  ~/pose_command            geometry_msgs/PoseStamped   -> LIN
//   sub  ~/pose_command_ptp        geometry_msgs/PoseStamped   -> PTP Cartesian
//   sub  ~/joint_trajectory        trajectory_msgs/JointTrajectory -> continuous PTP sequence
//                                  (positions only; velocity = default_ptp_velocity_percent)
//   sub  ~/pose_path               geometry_msgs/PoseArray     -> continuous LIN sequence
//                                  (velocity = default_lin_velocity_mm_s)
//   sub  ~/override                std_msgs/Int32              0..100 %
//   srv  ~/abort                   std_srvs/Trigger
//   srv  ~/enable_motion           std_srvs/SetBool            same as param accept_motion_commands
//
// Motion topics are ignored unless the parameter accept_motion_commands is true.
// Single commands (joint_command, pose_command*) always stop exactly at the
// target. Sequences (joint_trajectory, pose_path) are blended: every point
// except the last one is approximated with default_approx_mm (C_DIS).
#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "kuka_bridge/config.hpp"
#include "kuka_bridge/kuka_client.hpp"

namespace kuka_bridge {

class KukaBridgeNode : public rclcpp::Node {
 public:
  // client == nullptr : headless mode - the node builds its own KukaClient from
  //                     its parameters and connects immediately.
  // client != nullptr : shared with the GUI - the caller owns the connection.
  // `defaults` are the parameter defaults (a --params-file still overrides them).
  explicit KukaBridgeNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions(),
                          std::shared_ptr<KukaClient> client = nullptr,
                          const BridgeConfig& defaults = BridgeConfig{});
  ~KukaBridgeNode() override;

  std::shared_ptr<KukaClient> client() const { return client_; }
  bool motionCommandsEnabled() const { return motion_enabled_; }
  void setMotionCommandsEnabled(bool enabled);

 private:
  // Everything the client callbacks need lives here so that they can hold a
  // weak_ptr instead of `this` (callbacks run on the client's threads).
  struct Outputs {
    std::mutex mutex;
    std::vector<std::string> joint_names;
    std::string base_frame_id;
    rclcpp::Clock::SharedPtr clock;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr tcp_pose_pub;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr command_event_pub;
  };

  BridgeConfig declareParameters(const BridgeConfig& defaults);
  rcl_interfaces::msg::SetParametersResult onSetParameters(const std::vector<rclcpp::Parameter>& params);
  void attachClientCallbacks();
  void onTimer();
  void onJointCommand(const sensor_msgs::msg::JointState::ConstSharedPtr& msg);
  void onPoseCommand(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg, bool linear);
  void onJointTrajectory(const trajectory_msgs::msg::JointTrajectory::ConstSharedPtr& msg);
  void onPosePath(const geometry_msgs::msg::PoseArray::ConstSharedPtr& msg);
  bool checkMotionAllowed(const char* what);
  // Converts a ROS pose (m, quaternion) to a KUKA frame; false if the quaternion is invalid.
  bool toFrame(const geometry_msgs::msg::Pose& pose, Frame& frame);
  bool checkFrameId(const std::string& frame_id, const char* what);

  std::shared_ptr<KukaClient> client_;
  bool owns_connection_ = false;
  std::shared_ptr<Outputs> outputs_;

  std::atomic<bool> motion_enabled_{false};
  std::atomic<double> ptp_velocity_{10.0};
  std::atomic<double> lin_velocity_{100.0};
  std::atomic<int> tool_{1};
  std::atomic<int> base_{0};
  std::atomic<double> approx_mm_{10.0};

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr connected_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_lin_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_ptp_sub_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr pose_path_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr override_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr abort_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  int last_connected_ = -1;
};

}  // namespace kuka_bridge
