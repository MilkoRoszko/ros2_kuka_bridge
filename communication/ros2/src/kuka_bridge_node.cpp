#include "kuka_bridge/kuka_bridge_node.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <optional>

#include "kuka_bridge/kuka_math.hpp"

namespace kuka_bridge {

using namespace std::chrono_literals;

namespace {

diagnostic_msgs::msg::KeyValue kv(const std::string& key, const std::string& value) {
  diagnostic_msgs::msg::KeyValue k;
  k.key = key;
  k.value = value;
  return k;
}

}  // namespace

KukaBridgeNode::KukaBridgeNode(const rclcpp::NodeOptions& options, std::shared_ptr<KukaClient> client,
                               const BridgeConfig& defaults)
    : rclcpp::Node("kuka_bridge", options), client_(std::move(client)) {
  const BridgeConfig cfg = declareParameters(defaults);
  if (const std::string err = validate(cfg); !err.empty()) {
    throw std::invalid_argument("invalid kuka_bridge parameters: " + err);
  }

  motion_enabled_ = cfg.accept_motion_commands;
  ptp_velocity_ = cfg.default_ptp_velocity_percent;
  lin_velocity_ = cfg.default_lin_velocity_mm_s;
  tool_ = cfg.default_tool;
  base_ = cfg.default_base;
  approx_mm_ = cfg.default_approx_mm;

  // --- outputs used from client threads ---
  outputs_ = std::make_shared<Outputs>();
  outputs_->joint_names = cfg.joint_names;
  outputs_->base_frame_id = cfg.base_frame_id;
  outputs_->clock = get_clock();
  outputs_->joint_state_pub = create_publisher<sensor_msgs::msg::JointState>("joint_states", rclcpp::QoS(10));
  outputs_->tcp_pose_pub = create_publisher<geometry_msgs::msg::PoseStamped>("~/tcp_pose", rclcpp::QoS(10));
  outputs_->command_event_pub = create_publisher<std_msgs::msg::String>("~/command_events", rclcpp::QoS(50));

  connected_pub_ = create_publisher<std_msgs::msg::Bool>("~/connected", rclcpp::QoS(1).transient_local());
  status_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticStatus>("~/status", rclcpp::QoS(10));

  // --- inputs ---
  joint_cmd_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "~/joint_command", rclcpp::QoS(10),
      [this](const sensor_msgs::msg::JointState::ConstSharedPtr msg) { onJointCommand(msg); });
  pose_lin_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "~/pose_command", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) { onPoseCommand(msg, true); });
  pose_ptp_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "~/pose_command_ptp", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) { onPoseCommand(msg, false); });
  trajectory_sub_ = create_subscription<trajectory_msgs::msg::JointTrajectory>(
      "~/joint_trajectory", rclcpp::QoS(10),
      [this](const trajectory_msgs::msg::JointTrajectory::ConstSharedPtr msg) { onJointTrajectory(msg); });
  pose_path_sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
      "~/pose_path", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::PoseArray::ConstSharedPtr msg) { onPosePath(msg); });
  override_sub_ = create_subscription<std_msgs::msg::Int32>(
      "~/override", rclcpp::QoS(10), [this](const std_msgs::msg::Int32::ConstSharedPtr msg) {
        std::string err;
        if (!client_->setOverride(msg->data, &err)) RCLCPP_WARN(get_logger(), "override rejected: %s", err.c_str());
      });

  abort_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/abort", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        std::string err;
        res->success = client_->abort(&err);
        res->message = res->success ? "abort sent" : err;
      });
  enable_srv_ = create_service<std_srvs::srv::SetBool>(
      "~/enable_motion", [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
                                std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
        setMotionCommandsEnabled(req->data);
        res->success = true;
        res->message = req->data ? "motion commands enabled" : "motion commands disabled";
      });

  param_cb_handle_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter>& p) { return onSetParameters(p); });

  // --- client ---
  if (!client_) {
    client_ = std::make_shared<KukaClient>(cfg);
    owns_connection_ = true;
  }
  attachClientCallbacks();
  if (owns_connection_) client_->connect();

  timer_ = create_wall_timer(500ms, [this] { onTimer(); });

  RCLCPP_INFO(get_logger(), "KUKA bridge ready (robot %s, motion commands %s)", cfg.robot_ip.c_str(),
              cfg.accept_motion_commands ? "ENABLED" : "disabled");
}

KukaBridgeNode::~KukaBridgeNode() {
  if (client_) {
    client_->setStateCallback(nullptr);
    client_->setCommandCallback(nullptr);
    client_->setLogCallback(nullptr);
    if (owns_connection_) client_->disconnect();
  }
}

BridgeConfig KukaBridgeNode::declareParameters(const BridgeConfig& d) {
  BridgeConfig c = d;
  c.robot_ip = declare_parameter<std::string>("robot_ip", d.robot_ip);
  c.state_port = static_cast<int>(declare_parameter<int64_t>("state_port", d.state_port));
  c.command_port = static_cast<int>(declare_parameter<int64_t>("command_port", d.command_port));
  c.connect_timeout_ms = static_cast<int>(declare_parameter<int64_t>("connect_timeout_ms", d.connect_timeout_ms));
  c.reconnect_interval_ms =
      static_cast<int>(declare_parameter<int64_t>("reconnect_interval_ms", d.reconnect_interval_ms));
  c.state_timeout_ms = static_cast<int>(declare_parameter<int64_t>("state_timeout_ms", d.state_timeout_ms));
  c.max_inflight_commands =
      static_cast<int>(declare_parameter<int64_t>("max_inflight_commands", d.max_inflight_commands));
  c.max_ptp_velocity_percent = declare_parameter<double>("max_ptp_velocity_percent", d.max_ptp_velocity_percent);
  c.max_lin_velocity_mm_s = declare_parameter<double>("max_lin_velocity_mm_s", d.max_lin_velocity_mm_s);
  c.default_ptp_velocity_percent =
      declare_parameter<double>("default_ptp_velocity_percent", d.default_ptp_velocity_percent);
  c.default_lin_velocity_mm_s = declare_parameter<double>("default_lin_velocity_mm_s", d.default_lin_velocity_mm_s);
  c.default_tool = static_cast<int>(declare_parameter<int64_t>("default_tool", d.default_tool));
  c.default_base = static_cast<int>(declare_parameter<int64_t>("default_base", d.default_base));
  c.max_approx_mm = declare_parameter<double>("max_approx_mm", d.max_approx_mm);
  c.default_approx_mm = declare_parameter<double>("default_approx_mm", d.default_approx_mm);
  c.max_sequence_length =
      static_cast<int>(declare_parameter<int64_t>("max_sequence_length", d.max_sequence_length));
  c.joint_names = declare_parameter<std::vector<std::string>>("joint_names", d.joint_names);
  c.base_frame_id = declare_parameter<std::string>("base_frame_id", d.base_frame_id);
  c.accept_motion_commands = declare_parameter<bool>("accept_motion_commands", d.accept_motion_commands);
  return c;
}

rcl_interfaces::msg::SetParametersResult KukaBridgeNode::onSetParameters(
    const std::vector<rclcpp::Parameter>& params) {
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  const BridgeConfig limits = client_ ? client_->config() : BridgeConfig{};

  // validate first, apply only if everything is valid
  for (const auto& p : params) {
    const std::string& n = p.get_name();
    if (n == "accept_motion_commands" || n == "base_frame_id") continue;
    if (n == "default_ptp_velocity_percent") {
      const double v = p.as_double();
      if (v <= 0.0 || v > limits.max_ptp_velocity_percent) {
        result.successful = false;
        result.reason = "default_ptp_velocity_percent must be in (0, max_ptp_velocity_percent]";
      }
    } else if (n == "default_lin_velocity_mm_s") {
      const double v = p.as_double();
      if (v <= 0.0 || v > limits.max_lin_velocity_mm_s) {
        result.successful = false;
        result.reason = "default_lin_velocity_mm_s must be in (0, max_lin_velocity_mm_s]";
      }
    } else if (n == "default_approx_mm") {
      const double v = p.as_double();
      if (v < 0.0 || v > limits.max_approx_mm) {
        result.successful = false;
        result.reason = "default_approx_mm must be in [0, max_approx_mm]";
      }
    } else if (n == "default_tool") {
      if (p.as_int() < 0 || p.as_int() > 16) {
        result.successful = false;
        result.reason = "default_tool must be 0..16";
      }
    } else if (n == "default_base") {
      if (p.as_int() < 0 || p.as_int() > 32) {
        result.successful = false;
        result.reason = "default_base must be 0..32";
      }
    } else if (n == "joint_names") {
      if (p.as_string_array().size() != kNumAxes) {
        result.successful = false;
        result.reason = "joint_names must contain 6 names";
      }
    } else {
      result.successful = false;
      result.reason = "parameter '" + n + "' can only be changed by restarting the node";
    }
    if (!result.successful) return result;
  }

  for (const auto& p : params) {
    const std::string& n = p.get_name();
    if (n == "accept_motion_commands") {
      motion_enabled_ = p.as_bool();
      RCLCPP_WARN(get_logger(), "motion commands from ROS %s", motion_enabled_ ? "ENABLED" : "disabled");
    } else if (n == "default_ptp_velocity_percent") {
      ptp_velocity_ = p.as_double();
    } else if (n == "default_lin_velocity_mm_s") {
      lin_velocity_ = p.as_double();
    } else if (n == "default_approx_mm") {
      approx_mm_ = p.as_double();
    } else if (n == "default_tool") {
      tool_ = static_cast<int>(p.as_int());
    } else if (n == "default_base") {
      base_ = static_cast<int>(p.as_int());
    } else if (n == "joint_names") {
      std::lock_guard<std::mutex> lock(outputs_->mutex);
      outputs_->joint_names = p.as_string_array();
    } else if (n == "base_frame_id") {
      std::lock_guard<std::mutex> lock(outputs_->mutex);
      outputs_->base_frame_id = p.as_string();
    }
  }
  return result;
}

void KukaBridgeNode::setMotionCommandsEnabled(bool enabled) {
  // goes through onSetParameters so `ros2 param get` stays consistent
  set_parameter(rclcpp::Parameter("accept_motion_commands", enabled));
}

void KukaBridgeNode::attachClientCallbacks() {
  std::weak_ptr<Outputs> weak = outputs_;
  const rclcpp::Logger logger = get_logger();

  client_->setStateCallback([weak](const RobotState& s) {
    const auto out = weak.lock();
    if (!out) return;
    std::vector<std::string> names;
    std::string frame_id;
    {
      std::lock_guard<std::mutex> lock(out->mutex);
      names = out->joint_names;
      frame_id = out->base_frame_id;
    }
    const rclcpp::Time stamp = out->clock->now();

    sensor_msgs::msg::JointState js;
    js.header.stamp = stamp;
    js.name = names;
    js.position.resize(kNumAxes);
    for (std::size_t i = 0; i < kNumAxes; ++i) js.position[i] = deg2rad(s.axes[i]);
    out->joint_state_pub->publish(js);

    const Pose p = frameToPose(s.tcp);
    geometry_msgs::msg::PoseStamped ps;
    ps.header.stamp = stamp;
    // $POS_ACT is expressed in the active base. Only base 0 (world = robot base
    // for a floor-mounted robot) is known to TF; other bases get their own name.
    ps.header.frame_id = s.base == 0 ? frame_id : "kuka_base_" + std::to_string(s.base);
    ps.pose.position.x = p.x;
    ps.pose.position.y = p.y;
    ps.pose.position.z = p.z;
    ps.pose.orientation.w = p.q.w;
    ps.pose.orientation.x = p.q.x;
    ps.pose.orientation.y = p.q.y;
    ps.pose.orientation.z = p.q.z;
    out->tcp_pose_pub->publish(ps);
  });

  client_->setCommandCallback([weak](const CommandRecord& r) {
    const auto out = weak.lock();
    if (!out) return;
    std_msgs::msg::String msg;
    msg.data = "id=" + std::to_string(r.command.id) + " type=" + toString(r.command.type) +
               " status=" + toString(r.status) +
               (r.sequence_id != 0 ? " seq=" + std::to_string(r.sequence_id) : "") +
               (r.detail.empty() ? "" : " detail=\"" + r.detail + "\"");
    out->command_event_pub->publish(msg);
  });

  if (owns_connection_) {
    client_->setLogCallback([logger](LogLevel level, const std::string& msg) {
      switch (level) {
        case LogLevel::Debug: RCLCPP_DEBUG(logger, "%s", msg.c_str()); break;
        case LogLevel::Info: RCLCPP_INFO(logger, "%s", msg.c_str()); break;
        case LogLevel::Warn: RCLCPP_WARN(logger, "%s", msg.c_str()); break;
        case LogLevel::Error: RCLCPP_ERROR(logger, "%s", msg.c_str()); break;
      }
    });
  }
}

void KukaBridgeNode::onTimer() {
  const bool connected = client_->isConnected();
  if (static_cast<int>(connected) != last_connected_) {
    std_msgs::msg::Bool b;
    b.data = connected;
    connected_pub_->publish(b);
    last_connected_ = connected ? 1 : 0;
  }

  diagnostic_msgs::msg::DiagnosticStatus st;
  st.name = get_fully_qualified_name();
  st.hardware_id = client_->config().robot_ip;
  const auto state = client_->latestState();
  const bool fresh = client_->isStateFresh();

  if (!connected) {
    st.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    st.message = std::string("not connected (state: ") + toString(client_->stateChannelState()) +
                 ", commands: " + toString(client_->commandChannelState()) + ")";
  } else if (!fresh) {
    st.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    st.message = "robot state is stale";
  } else if (state && !state->drives_ready) {
    st.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    st.message = "drives not ready";
  } else {
    st.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    st.message = "ok";
  }

  if (state) {
    st.values.push_back(kv("mode", toString(state->mode)));
    st.values.push_back(kv("override", std::to_string(state->override_percent)));
    st.values.push_back(kv("tool", std::to_string(state->tool)));
    st.values.push_back(kv("base", std::to_string(state->base)));
    st.values.push_back(kv("drives_ready", state->drives_ready ? "true" : "false"));
    st.values.push_back(kv("busy", state->busy ? "true" : "false"));
    st.values.push_back(kv("active_command_id", std::to_string(state->active_command_id)));
  }
  st.values.push_back(kv("state_rate_hz", protocol::formatReal(client_->stateRateHz())));
  st.values.push_back(kv("inflight_commands", std::to_string(client_->onRobotCount())));
  st.values.push_back(kv("queued_on_pc", std::to_string(client_->queuedCount())));
  if (const auto seq = client_->lastSequence()) {
    st.values.push_back(kv("last_sequence", std::to_string(seq->sequence_id) + ": " + std::to_string(seq->done) +
                                                "/" + std::to_string(seq->total) + " done, " +
                                                std::to_string(seq->failed) + " failed"));
  }
  st.values.push_back(kv("accept_motion_commands", motion_enabled_ ? "true" : "false"));
  status_pub_->publish(st);
}

bool KukaBridgeNode::checkMotionAllowed(const char* what) {
  if (!motion_enabled_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "%s ignored: accept_motion_commands is false (ros2 service call %s/enable_motion "
                         "std_srvs/srv/SetBool \"{data: true}\")",
                         what, get_fully_qualified_name());
    return false;
  }
  return true;
}

void KukaBridgeNode::onJointCommand(const sensor_msgs::msg::JointState::ConstSharedPtr& msg) {
  if (!checkMotionAllowed("joint_command")) return;

  std::vector<std::string> names;
  {
    std::lock_guard<std::mutex> lock(outputs_->mutex);
    names = outputs_->joint_names;
  }

  AxisArray target{};
  if (msg->name.empty()) {
    if (msg->position.size() != kNumAxes) {
      RCLCPP_ERROR(get_logger(), "joint_command needs 6 positions (got %zu)", msg->position.size());
      return;
    }
    for (std::size_t i = 0; i < kNumAxes; ++i) target[i] = rad2deg(msg->position[i]);
  } else {
    if (msg->name.size() != msg->position.size()) {
      RCLCPP_ERROR(get_logger(), "joint_command: name and position sizes differ");
      return;
    }
    for (std::size_t i = 0; i < kNumAxes; ++i) {
      const auto it = std::find(msg->name.begin(), msg->name.end(), names[i]);
      if (it == msg->name.end()) {
        RCLCPP_ERROR(get_logger(), "joint_command: missing joint '%s'", names[i].c_str());
        return;
      }
      target[i] = rad2deg(msg->position[static_cast<std::size_t>(it - msg->name.begin())]);
    }
  }

  const auto r = client_->moveAxisPtp(target, ptp_velocity_, tool_.load(), base_.load());
  if (!r.ok) RCLCPP_ERROR(get_logger(), "joint_command not sent: %s", r.error.c_str());
}

bool KukaBridgeNode::checkFrameId(const std::string& frame_id, const char* what) {
  std::string expected;
  {
    std::lock_guard<std::mutex> lock(outputs_->mutex);
    expected = outputs_->base_frame_id;
  }
  if (!frame_id.empty() && frame_id != expected) {
    RCLCPP_ERROR(get_logger(), "%s: frame '%s' not supported - send poses in '%s' (no TF lookup yet)", what,
                 frame_id.c_str(), expected.c_str());
    return false;
  }
  return true;
}

bool KukaBridgeNode::toFrame(const geometry_msgs::msg::Pose& pose, Frame& frame) {
  Pose p;
  p.x = pose.position.x;
  p.y = pose.position.y;
  p.z = pose.position.z;
  p.q = Quaternion{pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z};
  const double qn = std::sqrt(p.q.w * p.q.w + p.q.x * p.q.x + p.q.y * p.q.y + p.q.z * p.q.z);
  if (!(qn > 0.5 && qn < 1.5)) {
    RCLCPP_ERROR(get_logger(), "pose has an invalid quaternion (norm %.3f)", qn);
    return false;
  }
  frame = poseToFrame(p);
  return true;
}

void KukaBridgeNode::onPoseCommand(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg, bool linear) {
  if (!checkMotionAllowed(linear ? "pose_command" : "pose_command_ptp")) return;
  if (!checkFrameId(msg->header.frame_id, linear ? "pose_command" : "pose_command_ptp")) return;
  Frame f;
  if (!toFrame(msg->pose, f)) return;
  const auto r = linear ? client_->moveCartLin(f, lin_velocity_, tool_.load(), base_.load())
                        : client_->moveCartPtp(f, ptp_velocity_, tool_.load(), base_.load());
  if (!r.ok) RCLCPP_ERROR(get_logger(), "pose command not sent: %s", r.error.c_str());
}

void KukaBridgeNode::onJointTrajectory(const trajectory_msgs::msg::JointTrajectory::ConstSharedPtr& msg) {
  if (!checkMotionAllowed("joint_trajectory")) return;
  if (msg->points.empty()) {
    RCLCPP_WARN(get_logger(), "joint_trajectory: no points");
    return;
  }

  std::vector<std::string> names;
  {
    std::lock_guard<std::mutex> lock(outputs_->mutex);
    names = outputs_->joint_names;
  }
  // column of every robot axis in the message (joint_names may be in any order)
  std::array<std::size_t, kNumAxes> column{};
  for (std::size_t i = 0; i < kNumAxes; ++i) {
    if (msg->joint_names.empty()) {
      column[i] = i;
      continue;
    }
    const auto it = std::find(msg->joint_names.begin(), msg->joint_names.end(), names[i]);
    if (it == msg->joint_names.end()) {
      RCLCPP_ERROR(get_logger(), "joint_trajectory: missing joint '%s'", names[i].c_str());
      return;
    }
    column[i] = static_cast<std::size_t>(it - msg->joint_names.begin());
  }

  // Consecutive points closer than this are skipped (MoveIt starts with the
  // current state, a zero-length motion would only cost time).
  constexpr double kMinStepDeg = 0.01;
  auto same = [](const AxisArray& a, const AxisArray& b) {
    for (std::size_t i = 0; i < kNumAxes; ++i) {
      if (std::abs(a[i] - b[i]) > kMinStepDeg) return false;
    }
    return true;
  };

  std::vector<RobotCommand> commands;
  std::optional<AxisArray> previous;
  if (const auto state = client_->latestState(); state && client_->isStateFresh()) previous = state->axes;
  for (std::size_t k = 0; k < msg->points.size(); ++k) {
    const auto& pt = msg->points[k];
    AxisArray axes{};
    for (std::size_t i = 0; i < kNumAxes; ++i) {
      if (column[i] >= pt.positions.size()) {
        RCLCPP_ERROR(get_logger(), "joint_trajectory: point %zu has %zu positions", k, pt.positions.size());
        return;
      }
      axes[i] = rad2deg(pt.positions[column[i]]);
    }
    if (previous && same(*previous, axes)) continue;
    previous = axes;
    RobotCommand c;
    c.type = CommandType::PtpAxis;
    c.velocity = ptp_velocity_;
    c.tool = tool_.load();
    c.base = base_.load();
    c.axes = axes;
    commands.push_back(c);
  }
  if (commands.empty()) {
    RCLCPP_INFO(get_logger(), "joint_trajectory: robot is already at the target");
    return;
  }

  const auto r = client_->sendSequence(std::move(commands), approx_mm_.load());
  if (!r.ok) {
    RCLCPP_ERROR(get_logger(), "joint_trajectory not sent: %s", r.error.c_str());
    return;
  }
  RCLCPP_INFO(get_logger(), "joint_trajectory: sequence %d with %zu points (approximation %.1f mm)",
              r.sequence_id, r.ids.size(), approx_mm_.load());
}

void KukaBridgeNode::onPosePath(const geometry_msgs::msg::PoseArray::ConstSharedPtr& msg) {
  if (!checkMotionAllowed("pose_path")) return;
  if (!checkFrameId(msg->header.frame_id, "pose_path")) return;
  if (msg->poses.empty()) {
    RCLCPP_WARN(get_logger(), "pose_path: no poses");
    return;
  }
  std::vector<RobotCommand> commands;
  for (const auto& pose : msg->poses) {
    RobotCommand c;
    c.type = CommandType::LinCart;
    c.velocity = lin_velocity_;
    c.tool = tool_.load();
    c.base = base_.load();
    if (!toFrame(pose, c.pose)) return;
    commands.push_back(c);
  }
  const auto r = client_->sendSequence(std::move(commands), approx_mm_.load());
  if (!r.ok) {
    RCLCPP_ERROR(get_logger(), "pose_path not sent: %s", r.error.c_str());
    return;
  }
  RCLCPP_INFO(get_logger(), "pose_path: sequence %d with %zu points (approximation %.1f mm)", r.sequence_id,
              r.ids.size(), approx_mm_.load());
}

}  // namespace kuka_bridge
