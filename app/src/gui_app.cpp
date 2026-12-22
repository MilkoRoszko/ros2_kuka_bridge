#include "gui_app.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <iterator>

#include "imgui.h"
#include "kuka_bridge/messages.hpp"

#ifdef KUKA_BRIDGE_WITH_ROS2
#include "kuka_bridge/kuka_bridge_node.hpp"
#endif

namespace kuka_bridge {
namespace {

constexpr std::size_t kMaxLogLines = 2000;
const ImVec4 kGreen(0.30f, 0.85f, 0.35f, 1.0f);
const ImVec4 kYellow(0.95f, 0.80f, 0.25f, 1.0f);
const ImVec4 kRed(0.95f, 0.30f, 0.30f, 1.0f);
const ImVec4 kGrey(0.60f, 0.60f, 0.60f, 1.0f);

// Fixed panel inside the main window: bordered child with a title line.
// EndChild() must always be called, whatever BeginChild() returned.
template <typename Body>
void panel(const char* title, const ImVec2& size, Body&& body) {
  if (ImGui::BeginChild(title, size, ImGuiChildFlags_Borders)) {
    ImGui::SeparatorText(title);
    body();
  }
  ImGui::EndChild();
}

ImVec4 channelColor(ChannelState s) {
  switch (s) {
    case ChannelState::Connected: return kGreen;
    case ChannelState::Connecting: return kYellow;
    case ChannelState::Disconnected: break;
  }
  return kRed;
}

ImVec4 statusColor(CommandStatus s) {
  switch (s) {
    case CommandStatus::Queued: return kGrey;
    case CommandStatus::Sent: return kGrey;
    case CommandStatus::Accepted: return kYellow;
    case CommandStatus::Done: return kGreen;
    case CommandStatus::Rejected:
    case CommandStatus::Aborted:
    case CommandStatus::Lost: break;
  }
  return kRed;
}

ImVec4 levelColor(LogLevel l) {
  switch (l) {
    case LogLevel::Debug: return kGrey;
    case LogLevel::Info: return ImVec4(0.9f, 0.9f, 0.9f, 1.0f);
    case LogLevel::Warn: return kYellow;
    case LogLevel::Error: break;
  }
  return kRed;
}

// -1..1 shown as a bar growing from the middle of the cell.
void deflectionBar(float value) {
  const ImVec2 pos = ImGui::GetCursorScreenPos();
  const ImVec2 size(ImGui::GetContentRegionAvail().x, ImGui::GetTextLineHeight());
  const float mid = pos.x + size.x * 0.5f;
  const float end = mid + size.x * 0.5f * std::clamp(value, -1.0f, 1.0f);
  ImDrawList* draw = ImGui::GetWindowDrawList();
  draw->AddRectFilled(pos, ImVec2(pos.x + size.x, pos.y + size.y), ImGui::GetColorU32(ImGuiCol_FrameBg));
  draw->AddRectFilled(ImVec2(std::min(mid, end), pos.y), ImVec2(std::max(mid, end), pos.y + size.y),
                      ImGui::GetColorU32(ImGuiCol_SliderGrabActive));
  draw->AddLine(ImVec2(mid, pos.y), ImVec2(mid, pos.y + size.y), ImGui::GetColorU32(ImGuiCol_TextDisabled));
  ImGui::Dummy(size);
}

void statusDot(const ImVec4& color) {
  ImGui::TextColored(color, "%s", "(*)");
  ImGui::SameLine();
}

}  // namespace

// --------------------------------------------------------------- lifecycle

GuiApp::GuiApp(BridgeConfig config, std::string config_path)
    : config_(std::move(config)), config_path_(std::move(config_path)), client_(std::make_shared<KukaClient>(config_)) {
  std::snprintf(ip_buffer_, sizeof(ip_buffer_), "%s", config_.robot_ip.c_str());
  state_port_ = config_.state_port;
  command_port_ = config_.command_port;
  ptp_velocity_ = static_cast<float>(config_.default_ptp_velocity_percent);
  lin_velocity_ = static_cast<float>(config_.default_lin_velocity_mm_s);
  tool_ = config_.default_tool;
  base_ = config_.default_base;
  seq_approx_mm_ = static_cast<float>(config_.default_approx_mm);

  client_->setLogCallback([this](LogLevel level, const std::string& msg) { addLog(level, msg); });
  teleop_settings_ = TeleopSettings::fromConfig(config_);
  teleop_ = std::make_unique<Teleop>(client_, [this](LogLevel level, const std::string& msg) { addLog(level, msg); });
  addLog(LogLevel::Info, "config: " + (config_path_.empty() ? std::string("<built-in defaults>") : config_path_));
}

GuiApp::~GuiApp() { shutdown(); }

void GuiApp::shutdown() {
  teleop_.reset();  // brakes a running teleop motion - needs the connection
  if (client_) {
    client_->disconnect();
    client_->setLogCallback(nullptr);
  }
#ifdef KUKA_GUI_WITH_SIM
  stopSimulator();
#endif
}

void GuiApp::connect() {
  BridgeConfig cfg = config_;
  cfg.robot_ip = ip_buffer_;
  cfg.state_port = state_port_;
  cfg.command_port = command_port_;
  if (const std::string err = validate(cfg); !err.empty()) {
    addLog(LogLevel::Error, "cannot connect: " + err);
    return;
  }
  if (!client_->setConfig(cfg)) {
    addLog(LogLevel::Warn, "already connected");
    return;
  }
  config_ = cfg;
  client_->connect();
}

bool GuiApp::startBuiltInSimulator() {
#ifdef KUKA_GUI_WITH_SIM
  startSimulator();
  return simulator_ != nullptr;
#else
  addLog(LogLevel::Error, "this build has no built-in simulator (KUKA_BUILD_SIM=OFF)");
  return false;
#endif
}

#ifdef KUKA_GUI_WITH_SIM
void GuiApp::startSimulator() {
  if (simulator_) return;
  sim::RobotSimulator::Options opts;
  opts.bind_address = "127.0.0.1";
  opts.state_port = static_cast<std::uint16_t>(state_port_);
  opts.command_port = static_cast<std::uint16_t>(command_port_);
  auto sim = std::make_unique<sim::RobotSimulator>(opts, [this](const std::string& m) { addLog(LogLevel::Debug, "[sim] " + m); });
  std::string error;
  if (!sim->start(&error)) {
    addLog(LogLevel::Error, "simulator: " + error);
    return;
  }
  simulator_ = std::move(sim);
  std::snprintf(ip_buffer_, sizeof(ip_buffer_), "%s", "127.0.0.1");
  addLog(LogLevel::Info, "built-in simulator started on 127.0.0.1");
}

void GuiApp::stopSimulator() {
  if (!simulator_) return;
  simulator_->stop();
  simulator_.reset();
  addLog(LogLevel::Info, "built-in simulator stopped");
}
#endif

// -------------------------------------------------------------------- frame
//
// One borderless window fills the whole work area (below the main menu bar).
// Every panel is a BeginChild() inside it, laid out like this:
//
//   +------------+-----------------+-----------------+
//   | Connection |                 | Sequence        |
//   +------------+     Motion      +-----------------+
//   | Robot state|                 | Commands        |
//   +------------+-----------------+-----------------+
//   | Log                          | ROS 2           |
//   +------------------------------+-----------------+

void GuiApp::draw() {
  handleShortcuts();
  updateTeleop();
  drawMenuBar();

  const ImGuiViewport* vp = ImGui::GetMainViewport();
  ImGui::SetNextWindowPos(vp->WorkPos);
  ImGui::SetNextWindowSize(vp->WorkSize);
  constexpr ImGuiWindowFlags kHostFlags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                                          ImGuiWindowFlags_NoSavedSettings |
                                          ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoNavFocus;
  ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
  const bool host_visible = ImGui::Begin("##kuka_main", nullptr, kHostFlags);
  ImGui::PopStyleVar(2);

  if (host_visible) {
    const ImGuiStyle& style = ImGui::GetStyle();
    const float sx = style.ItemSpacing.x;
    const float sy = style.ItemSpacing.y;
    const ImVec2 avail = ImGui::GetContentRegionAvail();

    // Three columns separated by two gaps; two rows (panels + log) separated by one gap.
    const float cols_w = std::max(avail.x - 2.0f * sx, 300.0f);
    const float rows_h = std::max(avail.y - sy, 200.0f);
    const float w_left = std::floor(cols_w * 0.28f);
    const float w_mid = std::floor(cols_w * 0.36f);
    const float w_right = cols_w - w_left - w_mid;
    const float h_top = std::floor(rows_h * 0.74f);
    const float h_log = rows_h - h_top;

    // --- left + middle block, log underneath ---
    ImGui::BeginGroup();
    {
      const float h_conn = std::floor((h_top - sy) * (0.34f / 0.74f));
      ImGui::BeginGroup();
      panel("Connection", ImVec2(w_left, h_conn), [this] { drawConnectionWindow(); });
      panel("Robot state", ImVec2(w_left, h_top - sy - h_conn), [this] { drawStateWindow(); });
      ImGui::EndGroup();
      ImGui::SameLine();
      panel("Motion", ImVec2(w_mid, h_top), [this] { drawMotionWindow(); });
      panel("Log", ImVec2(w_left + sx + w_mid, h_log), [this] { drawLogWindow(); });
    }
    ImGui::EndGroup();

    // --- right column ---
    ImGui::SameLine();
    ImGui::BeginGroup();
#ifdef KUKA_BRIDGE_WITH_ROS2
    const float h_seq = std::floor(rows_h * 0.42f);
    const float h_cmd = std::floor(rows_h * 0.30f);
    panel("Sequence", ImVec2(w_right, h_seq), [this] { drawSequenceWindow(); });
    panel("Commands", ImVec2(w_right, h_cmd), [this] { drawCommandsWindow(); });
    panel("ROS 2", ImVec2(w_right, rows_h - h_seq - h_cmd - sy), [this] { drawRosWindow(); });
#else
    const float h_seq = std::floor(rows_h * 0.55f);
    panel("Sequence", ImVec2(w_right, h_seq), [this] { drawSequenceWindow(); });
    panel("Commands", ImVec2(w_right, rows_h - h_seq), [this] { drawCommandsWindow(); });
#endif
    ImGui::EndGroup();
  }
  ImGui::End();

  if (show_demo_) ImGui::ShowDemoWindow(&show_demo_);
}

void GuiApp::handleShortcuts() {
  const ImGuiIO& io = ImGui::GetIO();
  if (!io.WantTextInput && ImGui::IsKeyPressed(ImGuiKey_Escape, false)) {
    std::string err;
    if (!client_->abort(&err)) addLog(LogLevel::Error, "abort failed: " + err);
  }
  if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_Q, false)) quit_requested_ = true;
}

void GuiApp::drawMenuBar() {
  if (!ImGui::BeginMainMenuBar()) return;
  if (ImGui::BeginMenu("File")) {
    if (ImGui::MenuItem("Quit", "Ctrl+Q")) quit_requested_ = true;
    ImGui::EndMenu();
  }
  if (ImGui::BeginMenu("View")) {
    ImGui::MenuItem("ImGui demo window", nullptr, &show_demo_);
    ImGui::EndMenu();
  }
  if (ImGui::MenuItem("ABORT (Esc)")) {
    std::string err;
    if (!client_->abort(&err)) addLog(LogLevel::Error, "abort failed: " + err);
  }
  ImGui::SameLine(ImGui::GetWindowWidth() - 260.0f);
  ImGui::TextDisabled("%.0f FPS | KUKA Agilus ROS 2 bridge", static_cast<double>(ImGui::GetIO().Framerate));
  ImGui::EndMainMenuBar();
}

// --------------------------------------------------------------- connection
// The draw*Window() functions below only draw panel content; the child
// window around them is opened and closed in draw().

void GuiApp::drawConnectionWindow() {
  const bool running = client_->running();
  const ChannelState ss = client_->stateChannelState();
  const ChannelState cs = client_->commandChannelState();

  statusDot(channelColor(ss));
  ImGui::Text("RosState  %s", toString(ss));
  statusDot(channelColor(cs));
  ImGui::Text("RosCmd    %s", toString(cs));
  ImGui::Separator();

  ImGui::BeginDisabled(running);
  ImGui::InputText("Robot IP", ip_buffer_, sizeof(ip_buffer_));
  ImGui::InputInt("State port", &state_port_);
  ImGui::InputInt("Command port", &command_port_);
  ImGui::EndDisabled();

  if (!running) {
    if (ImGui::Button("Connect", ImVec2(120, 0))) connect();
  } else {
    if (ImGui::Button("Disconnect", ImVec2(120, 0))) client_->disconnect();
  }

#ifdef KUKA_GUI_WITH_SIM
  ImGui::SameLine();
  bool sim_on = simulator_ != nullptr;
  ImGui::BeginDisabled(running);
  if (ImGui::Checkbox("Built-in simulator", &sim_on)) {
    if (sim_on) startSimulator();
    else stopSimulator();
  }
  ImGui::EndDisabled();
  if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
    ImGui::SetTooltip("Fake KRC on 127.0.0.1 - no kinematics, for testing without a robot");
  }
#endif

  ImGui::Separator();
  const auto age = client_->stateAge();
  if (age == std::chrono::milliseconds::max()) {
    ImGui::TextDisabled("no state received yet");
  } else {
    ImGui::Text("State rate %.1f Hz, age %lld ms", client_->stateRateHz(), static_cast<long long>(age.count()));
    if (!client_->isStateFresh()) {
      ImGui::SameLine();
      ImGui::TextColored(kRed, "STALE");
    }
  }
  const auto st = client_->stateChannelStats();
  const auto ct = client_->commandChannelStats();
  ImGui::TextDisabled("rx %llu / %llu  tx %llu / %llu  parse errors %llu",
                      static_cast<unsigned long long>(st.rx_elements), static_cast<unsigned long long>(ct.rx_elements),
                      static_cast<unsigned long long>(st.tx_messages), static_cast<unsigned long long>(ct.tx_messages),
                      static_cast<unsigned long long>(st.parse_errors + ct.parse_errors));
}

// -------------------------------------------------------------------- state

void GuiApp::drawStateWindow() {
  const auto s = client_->latestState();
  if (!s) {
    ImGui::TextDisabled("no data");
    return;
  }
  if (!client_->isStateFresh()) ImGui::TextColored(kRed, "Data is stale - values below are old!");

  ImGui::Text("Mode: %s", toString(s->mode));
  ImGui::SameLine(150);
  ImGui::Text("Override: %d %%", s->override_percent);
  ImGui::TextColored(s->drives_ready ? kGreen : kRed, "Drives: %s", s->drives_ready ? "ready" : "OFF");
  ImGui::SameLine(150);
  ImGui::TextColored(s->busy ? kYellow : kGrey, "%s", s->busy ? "BUSY" : "idle");
  ImGui::Text("Tool: %d   Base: %d   Cmd: #%d   Seq: %d", s->tool, s->base, s->active_command_id, s->sequence);

  const ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchSame;
  ImGui::SeparatorText("Axes [deg]");
  if (ImGui::BeginTable("axes", 6, flags)) {
    for (int i = 0; i < 6; ++i) {
      char label[8];
      std::snprintf(label, sizeof(label), "A%d", i + 1);
      ImGui::TableSetupColumn(label);
    }
    ImGui::TableHeadersRow();
    ImGui::TableNextRow();
    for (std::size_t i = 0; i < kNumAxes; ++i) {
      ImGui::TableNextColumn();
      ImGui::Text("%.2f", s->axes[i]);
    }
    ImGui::EndTable();
  }

  ImGui::SeparatorText("TCP [mm, deg] in active tool/base");
  if (ImGui::BeginTable("tcp", 6, flags)) {
    for (const char* c : {"X", "Y", "Z", "A", "B", "C"}) ImGui::TableSetupColumn(c);
    ImGui::TableHeadersRow();
    ImGui::TableNextRow();
    for (double v : {s->tcp.x, s->tcp.y, s->tcp.z, s->tcp.a, s->tcp.b, s->tcp.c}) {
      ImGui::TableNextColumn();
      ImGui::Text("%.2f", v);
    }
    ImGui::EndTable();
  }
}

// ------------------------------------------------------------------- motion

bool GuiApp::motionAllowed() const {
  return motion_armed_ && client_->isConnected() && !(teleop_ && teleop_->moving());
}

void GuiApp::reportSend(const SendResult& result, const char* what) {
  if (!result.ok) addLog(LogLevel::Error, std::string(what) + " not sent: " + result.error);
}

SendResult GuiApp::sendSingle(CommandType type, const AxisArray& axes, const Frame& pose, double velocity) {
  RobotCommand c;
  c.type = type;
  c.velocity = velocity;
  c.tool = tool_;
  c.base = base_;
  c.axes = axes;
  c.pose = pose;
  c.approx_mm = static_cast<double>(approx_mm_);
  return client_->send(c);
}

void GuiApp::drawAbortButton() {
  ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.10f, 0.10f, 1.0f));
  ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.90f, 0.15f, 0.15f, 1.0f));
  ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(1.00f, 0.25f, 0.25f, 1.0f));
  if (ImGui::Button("ABORT MOTION  (Esc)", ImVec2(-1.0f, 48.0f))) {
    std::string err;
    if (!client_->abort(&err)) addLog(LogLevel::Error, "abort failed: " + err);
  }
  ImGui::PopStyleColor(3);
  if (ImGui::IsItemHovered()) {
    ImGui::SetTooltip("Brakes the current motion and clears the robot queue.\nNOT a safety function - use the E-stop.");
  }
}

void GuiApp::drawMotionWindow() {
  drawAbortButton();

  ImGui::Checkbox("Arm motion commands", &motion_armed_);
  ImGui::SameLine();
  if (!client_->isConnected()) ImGui::TextColored(kGrey, "(not connected)");
  else if (motion_armed_) ImGui::TextColored(kYellow, "ARMED - robot can move");
  else ImGui::TextColored(kGrey, "(buttons locked)");

  // --- override ---
  const auto state = client_->latestState();
  ImGui::SetNextItemWidth(200);
  ImGui::SliderInt("Override [%]", &override_ui_, 0, 100);
  if (ImGui::IsItemDeactivatedAfterEdit()) {
    std::string err;
    if (!client_->setOverride(override_ui_, &err)) addLog(LogLevel::Error, "override: " + err);
  }
  if (state) {
    ImGui::SameLine();
    ImGui::TextDisabled("robot: %d %%", state->override_percent);
  }

  const bool can_move = motionAllowed();
  // Jog targets are "last reported position + step". If the state stream has
  // stopped (channel still open), that position may be outdated and the robot
  // would move further than one step - so jogging needs a fresh state.
  const bool state_fresh = client_->isStateFresh();
  const bool can_jog = can_move && state.has_value() && state_fresh && client_->inflightCount() == 0;
  if (can_move && !state_fresh) ImGui::TextColored(kYellow, "Robot state is stale - jog locked");

  if (ImGui::BeginTabBar("motion_tabs")) {
    if (ImGui::BeginTabItem("Manual")) {
      drawManualTab(state, can_move, can_jog);
      ImGui::EndTabItem();
    }
    if (ImGui::BeginTabItem("Gamepad")) {
      drawGamepadTab();
      ImGui::EndTabItem();
    }
    ImGui::EndTabBar();
  }
}

void GuiApp::drawManualTab(const std::optional<RobotState>& state, bool can_move, bool can_jog) {
  // --- approximation of single commands (jog is always an exact stop) ---
  ImGui::SetNextItemWidth(200);
  ImGui::SliderFloat("Approximation [mm]", &approx_mm_, 0.0f, static_cast<float>(config_.max_approx_mm), "%.0f");
  if (ImGui::IsItemHovered()) {
    ImGui::SetTooltip("0 = exact stop at the target.\n> 0 = C_DIS: the robot does not stop, it blends into the NEXT\n"
                      "command and waits at the blend point until that command arrives.\n"
                      "Send the last point with 0. Jog buttons always stop exactly.");
  }
  if (approx_mm_ > 0.0f) {
    ImGui::SameLine();
    ImGui::TextColored(kYellow, "next command required");
  }

  // --- axis target ---
  ImGui::SeparatorText("Axis target (PTP)");
  ImGui::SetNextItemWidth(200);
  ImGui::SliderFloat("PTP velocity [%]", &ptp_velocity_, 1.0f,
                     static_cast<float>(config_.max_ptp_velocity_percent), "%.0f");
  ImGui::SetNextItemWidth(200);
  ImGui::SliderFloat("Jog step [deg]", &jog_step_deg_, 0.1f, 30.0f, "%.1f");

  for (int i = 0; i < 6; ++i) {
    ImGui::PushID(i);
    ImGui::AlignTextToFramePadding();
    ImGui::Text("A%d", i + 1);
    ImGui::SameLine(40);
    ImGui::SetNextItemWidth(120);
    ImGui::InputDouble("##target", &axis_target_[i], 0.0, 0.0, "%.3f");
    ImGui::SameLine();
    ImGui::BeginDisabled(!can_jog);
    const bool minus = ImGui::Button(" - ");
    ImGui::SameLine();
    const bool plus = ImGui::Button(" + ");
    ImGui::EndDisabled();
    if ((minus || plus) && state) {
      AxisArray target = state->axes;
      target[static_cast<std::size_t>(i)] += (plus ? 1.0 : -1.0) * static_cast<double>(jog_step_deg_);
      reportSend(client_->moveAxisPtp(target, static_cast<double>(ptp_velocity_), tool_, base_), "jog");
    }
    if (state) {
      ImGui::SameLine();
      ImGui::TextDisabled("act %.2f", state->axes[static_cast<std::size_t>(i)]);
    }
    ImGui::PopID();
  }
  ImGui::BeginDisabled(!state);
  if (ImGui::Button("Copy actual##axes") && state) {
    for (std::size_t i = 0; i < kNumAxes; ++i) axis_target_[i] = state->axes[i];
  }
  ImGui::EndDisabled();
  ImGui::SameLine();
  ImGui::BeginDisabled(!can_move);
  if (ImGui::Button("Send PTP (axes)")) {
    AxisArray target{};
    for (std::size_t i = 0; i < kNumAxes; ++i) target[i] = axis_target_[i];
    reportSend(sendSingle(CommandType::PtpAxis, target, Frame{}, static_cast<double>(ptp_velocity_)), "PTP axes");
  }
  ImGui::EndDisabled();

  // --- Cartesian target ---
  ImGui::SeparatorText("Cartesian target");
  ImGui::SetNextItemWidth(200);
  ImGui::SliderFloat("LIN velocity [mm/s]", &lin_velocity_, 1.0f,
                     static_cast<float>(config_.max_lin_velocity_mm_s), "%.0f");
  ImGui::SetNextItemWidth(200);
  ImGui::SliderFloat("Jog step [mm]", &jog_step_mm_, 0.1f, 100.0f, "%.1f");
  ImGui::SetNextItemWidth(100);
  ImGui::InputInt("Tool", &tool_);
  ImGui::SameLine();
  ImGui::SetNextItemWidth(100);
  ImGui::InputInt("Base", &base_);
  tool_ = std::clamp(tool_, 0, 16);
  base_ = std::clamp(base_, 0, 32);

  static const char* kCartLabels[6] = {"X", "Y", "Z", "A", "B", "C"};
  for (int i = 0; i < 6; ++i) {
    ImGui::PushID(100 + i);
    ImGui::AlignTextToFramePadding();
    ImGui::Text("%s", kCartLabels[i]);
    ImGui::SameLine(40);
    ImGui::SetNextItemWidth(120);
    ImGui::InputDouble("##cart", &cart_target_[i], 0.0, 0.0, "%.3f");
    ImGui::SameLine();
    // Cartesian jog is relative to the reported TCP, so it uses the tool/base the robot reports.
    const bool jog_ok = can_jog && state && state->tool >= 0 && state->base >= 0;
    ImGui::BeginDisabled(!jog_ok);
    const bool minus = ImGui::Button(" - ");
    ImGui::SameLine();
    const bool plus = ImGui::Button(" + ");
    ImGui::EndDisabled();
    if ((minus || plus) && state) {
      Frame f = state->tcp;
      const double step = (plus ? 1.0 : -1.0) * static_cast<double>(i < 3 ? jog_step_mm_ : jog_step_deg_);
      double* fields[6] = {&f.x, &f.y, &f.z, &f.a, &f.b, &f.c};
      *fields[i] += step;
      reportSend(client_->moveCartLin(f, static_cast<double>(lin_velocity_), state->tool, state->base), "jog");
    }
    ImGui::PopID();
  }
  ImGui::BeginDisabled(!state);
  if (ImGui::Button("Copy actual##cart") && state) {
    const double v[6] = {state->tcp.x, state->tcp.y, state->tcp.z, state->tcp.a, state->tcp.b, state->tcp.c};
    std::copy(std::begin(v), std::end(v), std::begin(cart_target_));
    if (state->tool >= 0) tool_ = state->tool;
    if (state->base >= 0) base_ = state->base;
  }
  ImGui::EndDisabled();
  ImGui::SameLine();
  ImGui::BeginDisabled(!can_move);
  const Frame target{cart_target_[0], cart_target_[1], cart_target_[2],
                     cart_target_[3], cart_target_[4], cart_target_[5]};
  if (ImGui::Button("Send PTP (cart)")) {
    reportSend(sendSingle(CommandType::PtpCart, AxisArray{}, target, static_cast<double>(ptp_velocity_)), "PTP cart");
  }
  ImGui::SameLine();
  if (ImGui::Button("Send LIN")) {
    reportSend(sendSingle(CommandType::LinCart, AxisArray{}, target, static_cast<double>(lin_velocity_)), "LIN");
  }
  ImGui::EndDisabled();
}

// ------------------------------------------------------------------ gamepad

void GuiApp::updateTeleop() {
  if (!teleop_) return;
  gamepad_.poll();

  if (gamepad_.pressed(Gamepad::B) && client_->running()) {  // also without teleop
    std::string err;
    if (!client_->abort(&err)) addLog(LogLevel::Error, "abort failed: " + err);
  }
  if (teleop_on_) {
    TeleopSettings& s = teleop_settings_;
    if (gamepad_.pressed(Gamepad::Y)) s.mode = s.mode == TeleopMode::Axis ? TeleopMode::Cartesian : TeleopMode::Axis;
    if (gamepad_.pressed(Gamepad::X)) s.frame = s.frame == TeleopFrame::Base ? TeleopFrame::Tool : TeleopFrame::Base;
    if (gamepad_.pressed(Gamepad::DpadUp)) s.speed_scale = std::min(1.0, s.speed_scale + 0.1);
    if (gamepad_.pressed(Gamepad::DpadDown)) s.speed_scale = std::max(0.1, s.speed_scale - 0.1);
  }
  teleop_settings_.enabled = teleop_on_ && motion_armed_;
  teleop_->setSettings(teleop_settings_);
  teleop_->setInput(gamepad_.teleopInput(teleop_settings_.mode));
}

void GuiApp::drawGamepadTab() {
  if (!teleop_) return;
  if (gamepad_.connected()) {
    statusDot(kGreen);
    ImGui::TextUnformatted(gamepad_.name().c_str());
  } else {
    statusDot(kRed);
    ImGui::TextUnformatted("no gamepad");
    if (!gamepad_.unmappedName().empty()) {
      ImGui::TextColored(kYellow, "'%s' has no gamepad mapping in GLFW", gamepad_.unmappedName().c_str());
    }
  }

  ImGui::Checkbox("Enable gamepad teleop", &teleop_on_);
  const TeleopStatus status = teleop_->status();
  ImVec4 color = kGrey;
  if (status.phase == TeleopPhase::Moving) color = kGreen;
  else if (status.phase == TeleopPhase::Blocked) color = kYellow;
  if (teleop_on_ && !motion_armed_) ImGui::TextColored(kYellow, "tick \"Arm motion commands\" as well");
  else ImGui::TextColored(color, "%s", status.text.c_str());

  // --- settings ---
  TeleopSettings& s = teleop_settings_;
  ImGui::SeparatorText("Mode");
  if (ImGui::RadioButton("Axes A1..A6", s.mode == TeleopMode::Axis)) s.mode = TeleopMode::Axis;
  ImGui::SameLine();
  if (ImGui::RadioButton("Cartesian", s.mode == TeleopMode::Cartesian)) s.mode = TeleopMode::Cartesian;
  ImGui::BeginDisabled(s.mode == TeleopMode::Axis);
  ImGui::TextUnformatted("Directions of:");
  ImGui::SameLine();
  if (ImGui::RadioButton("base", s.frame == TeleopFrame::Base)) s.frame = TeleopFrame::Base;
  ImGui::SameLine();
  if (ImGui::RadioButton("tool", s.frame == TeleopFrame::Tool)) s.frame = TeleopFrame::Tool;
  ImGui::EndDisabled();

  int percent = static_cast<int>(std::lround(s.speed_scale * 100.0));
  ImGui::SetNextItemWidth(200);
  if (ImGui::SliderInt("Speed [%]", &percent, 10, 100, "%d", ImGuiSliderFlags_AlwaysClamp)) s.speed_scale = percent / 100.0;
  if (s.mode == TeleopMode::Axis) {
    ImGui::TextDisabled("full stick: %.1f deg/s, times the override", s.max_axis_deg_s * s.speed_scale);
  } else {
    ImGui::TextDisabled("full stick: %.0f mm/s, %.1f deg/s, times the override", s.max_lin_mm_s * s.speed_scale,
                        s.max_rot_deg_s * s.speed_scale);
  }

  // --- live input + assignment ---
  ImGui::SeparatorText("Assignment");
  const TeleopInput in = gamepad_.teleopInput(s.mode);
  const bool axis_mode = s.mode == TeleopMode::Axis;
  static const char* kAxisRows[6][2] = {{"A1", "left stick  left/right"}, {"A2", "left stick  up/down"},
                                        {"A3", "right stick  up/down"},   {"A4", "right stick  left/right"},
                                        {"A5", "triggers  LT- / RT+"},    {"A6", "D-pad  left/right"}};
  static const char* kCartRows[6][2] = {{"X", "left stick  up/down"},  {"Y", "left stick  left/right"},
                                        {"Z", "right stick  up/down"}, {"A", "right stick  left/right"},
                                        {"B", "triggers  LT- / RT+"},  {"C", "D-pad  left/right"}};
  if (ImGui::BeginTable("assignment", 3, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, 24.0f);
    ImGui::TableSetupColumn("Control", ImGuiTableColumnFlags_WidthStretch, 1.4f);
    ImGui::TableSetupColumn("Input", ImGuiTableColumnFlags_WidthStretch, 1.0f);
    for (std::size_t i = 0; i < 6; ++i) {
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(axis_mode ? kAxisRows[i][0] : kCartRows[i][0]);
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(axis_mode ? kAxisRows[i][1] : kCartRows[i][1]);
      ImGui::TableNextColumn();
      deflectionBar(static_cast<float>(in.axes[i]));
    }
    ImGui::EndTable();
  }
  ImGui::TextColored(in.deadman ? kGreen : kGrey, "LB / L1");
  ImGui::SameLine(100);
  ImGui::TextUnformatted("hold to move (deadman), release = brake");
  ImGui::TextUnformatted("B / circle");
  ImGui::SameLine(100);
  ImGui::TextUnformatted("ABORT");
  ImGui::TextUnformatted("Y / X");
  ImGui::SameLine(100);
  ImGui::TextUnformatted("axes/Cartesian, base/tool directions");
  ImGui::TextUnformatted("D-pad");
  ImGui::SameLine(100);
  ImGui::TextUnformatted("up/down: speed +/- 10 %");
  ImGui::TextDisabled("Not a safety function - keep the enabling switch and E-stop at hand.");
}

// ----------------------------------------------------------------- commands

void GuiApp::drawCommandsWindow() {
  ImGui::Text("On robot: %zu / %d   queued on PC: %zu", client_->onRobotCount(), config_.max_inflight_commands,
              client_->queuedCount());
  const auto records = client_->recentCommands(100);
  const auto now = std::chrono::steady_clock::now();
  const ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY |
                                ImGuiTableFlags_Resizable | ImGuiTableFlags_SizingFixedFit;
  if (ImGui::BeginTable("commands", 7, flags, ImVec2(0.0f, 0.0f))) {
    ImGui::TableSetupScrollFreeze(0, 1);
    const float cw = ImGui::CalcTextSize("0").x;  // monospace-ish width of one character
    ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed, 5.0f * cw);
    ImGui::TableSetupColumn("Type", ImGuiTableColumnFlags_WidthFixed, 9.0f * cw);
    ImGui::TableSetupColumn("Vel", ImGuiTableColumnFlags_WidthFixed, 9.0f * cw);
    ImGui::TableSetupColumn("Apo", ImGuiTableColumnFlags_WidthFixed, 4.0f * cw);
    ImGui::TableSetupColumn("Status", ImGuiTableColumnFlags_WidthFixed, 9.0f * cw);
    ImGui::TableSetupColumn("Age [s]", ImGuiTableColumnFlags_WidthFixed, 7.0f * cw);
    ImGui::TableSetupColumn("Detail", ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableHeadersRow();
    for (auto it = records.rbegin(); it != records.rend(); ++it) {
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      ImGui::Text("%d", it->command.id);
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(toString(it->command.type));
      ImGui::TableNextColumn();
      ImGui::Text("%.0f%s", it->command.velocity, it->command.type == CommandType::LinCart ? " mm/s" : " %");
      ImGui::TableNextColumn();
      if (it->command.approx_mm > 0.0) ImGui::Text("%.0f", it->command.approx_mm);
      else ImGui::TextDisabled("-");
      ImGui::TableNextColumn();
      ImGui::TextColored(statusColor(it->status), "%s", toString(it->status));
      ImGui::TableNextColumn();
      ImGui::Text("%.1f", std::chrono::duration<double>(now - it->sent_at).count());
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(it->detail.c_str());
    }
    ImGui::EndTable();
  }
}

// ----------------------------------------------------------------- sequence
//
// A list of points executed as ONE continuous motion: every point except the
// last is approximated (C_DIS), the client streams the points to the robot.

void GuiApp::drawSequenceWindow() {
  const auto state = client_->latestState();
  const bool can_move = motionAllowed();
  const std::size_t queued = client_->queuedCount();

  // --- add points ---
  ImGui::TextDisabled("Add point:");
  ImGui::SameLine();
  ImGui::BeginDisabled(!state);
  if (ImGui::SmallButton("actual axes (PTP)") && state) {
    Waypoint w;
    w.type = CommandType::PtpAxis;
    w.axes = state->axes;
    w.velocity = static_cast<double>(ptp_velocity_);
    w.tool = tool_;
    w.base = base_;
    waypoints_.push_back(w);
  }
  ImGui::SameLine();
  const bool tcp_ok = state && state->tool >= 0 && state->base >= 0;
  ImGui::BeginDisabled(!tcp_ok);
  if (ImGui::SmallButton("actual TCP (LIN)") && tcp_ok) {
    Waypoint w;
    w.type = CommandType::LinCart;
    w.pose = state->tcp;
    w.velocity = static_cast<double>(lin_velocity_);
    w.tool = state->tool;
    w.base = state->base;
    waypoints_.push_back(w);
  }
  ImGui::EndDisabled();
  ImGui::EndDisabled();
  if (ImGui::SmallButton("axis target (PTP)")) {
    Waypoint w;
    w.type = CommandType::PtpAxis;
    for (std::size_t i = 0; i < kNumAxes; ++i) w.axes[i] = axis_target_[i];
    w.velocity = static_cast<double>(ptp_velocity_);
    w.tool = tool_;
    w.base = base_;
    waypoints_.push_back(w);
  }
  ImGui::SameLine();
  for (const auto type : {CommandType::PtpCart, CommandType::LinCart}) {
    const bool lin = type == CommandType::LinCart;
    if (ImGui::SmallButton(lin ? "Cartesian target (LIN)" : "Cartesian target (PTP)")) {
      Waypoint w;
      w.type = type;
      w.pose = Frame{cart_target_[0], cart_target_[1], cart_target_[2], cart_target_[3], cart_target_[4], cart_target_[5]};
      w.velocity = static_cast<double>(lin ? lin_velocity_ : ptp_velocity_);
      w.tool = tool_;
      w.base = base_;
      waypoints_.push_back(w);
    }
    if (!lin) ImGui::SameLine();
  }
  if (ImGui::IsItemHovered()) ImGui::SetTooltip("Targets, velocity, tool and base are taken from the Motion panel");

  // --- list ---
  const ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY |
                                ImGuiTableFlags_SizingFixedFit;
  const float list_h = std::max(ImGui::GetContentRegionAvail().y - 4.5f * ImGui::GetFrameHeightWithSpacing(), 60.0f);
  int move_from = -1, move_to = -1, remove = -1;
  if (ImGui::BeginTable("waypoints", 5, flags, ImVec2(0.0f, list_h))) {
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn("#");
    ImGui::TableSetupColumn("Type");
    ImGui::TableSetupColumn("Target", ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableSetupColumn("Vel");
    ImGui::TableSetupColumn("");
    ImGui::TableHeadersRow();
    for (int i = 0; i < static_cast<int>(waypoints_.size()); ++i) {
      const Waypoint& w = waypoints_[static_cast<std::size_t>(i)];
      ImGui::PushID(i);
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      ImGui::Text("%d", i + 1);
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(toString(w.type));
      ImGui::TableNextColumn();
      if (w.type == CommandType::PtpAxis) {
        ImGui::Text("%.1f %.1f %.1f %.1f %.1f %.1f", w.axes[0], w.axes[1], w.axes[2], w.axes[3], w.axes[4], w.axes[5]);
      } else {
        ImGui::Text("X%.1f Y%.1f Z%.1f A%.1f B%.1f C%.1f  T%d B%d", w.pose.x, w.pose.y, w.pose.z, w.pose.a, w.pose.b,
                    w.pose.c, w.tool, w.base);
      }
      ImGui::TableNextColumn();
      ImGui::Text("%.0f%s", w.velocity, w.type == CommandType::LinCart ? " mm/s" : " %");
      ImGui::TableNextColumn();
      if (ImGui::SmallButton("^") && i > 0) {
        move_from = i;
        move_to = i - 1;
      }
      ImGui::SameLine();
      if (ImGui::SmallButton("v") && i + 1 < static_cast<int>(waypoints_.size())) {
        move_from = i;
        move_to = i + 1;
      }
      ImGui::SameLine();
      if (ImGui::SmallButton("x")) remove = i;
      ImGui::PopID();
    }
    ImGui::EndTable();
  }
  if (move_from >= 0) std::swap(waypoints_[static_cast<std::size_t>(move_from)], waypoints_[static_cast<std::size_t>(move_to)]);
  if (remove >= 0) waypoints_.erase(waypoints_.begin() + remove);

  // --- run ---
  ImGui::SetNextItemWidth(160);
  ImGui::SliderFloat("Approx. [mm]##seq", &seq_approx_mm_, 0.0f, static_cast<float>(config_.max_approx_mm), "%.0f");
  if (ImGui::IsItemHovered()) {
    ImGui::SetTooltip("C_DIS distance for every point except the last one (always an exact stop).\n0 = stop at every point.");
  }
  ImGui::SameLine();
  ImGui::SetNextItemWidth(90);
  ImGui::InputInt("Repeat", &seq_repeat_);
  seq_repeat_ = std::clamp(seq_repeat_, 1, 100);
  if (config_.max_inflight_commands < 2 && seq_approx_mm_ > 0.0f) {
    ImGui::TextColored(kYellow, "max_inflight_commands < 2: points will not be blended");
  }

  ImGui::BeginDisabled(!can_move || waypoints_.empty() || queued > 0);
  if (ImGui::Button("Run sequence")) runSequence();
  ImGui::EndDisabled();
  ImGui::SameLine();
  ImGui::BeginDisabled(waypoints_.empty());
  if (ImGui::Button("Clear list")) waypoints_.clear();
  ImGui::EndDisabled();

  if (last_sequence_id_ != 0) {
    if (const auto p = client_->sequenceProgress(last_sequence_id_)) {
      ImGui::SameLine();
      char overlay[64];
      std::snprintf(overlay, sizeof(overlay), "%d / %d%s", p->done, p->total, p->failed > 0 ? "  FAILED" : "");
      if (p->failed > 0) ImGui::PushStyleColor(ImGuiCol_PlotHistogram, ImVec4(0.75f, 0.15f, 0.15f, 1.0f));
      ImGui::ProgressBar(p->total > 0 ? static_cast<float>(p->done + p->failed) / static_cast<float>(p->total) : 0.0f,
                         ImVec2(-1.0f, 0.0f), overlay);
      if (p->failed > 0) ImGui::PopStyleColor();
    }
  }
}

void GuiApp::runSequence() {
  std::vector<RobotCommand> commands;
  for (int r = 0; r < seq_repeat_; ++r) {
    for (const Waypoint& w : waypoints_) {
      RobotCommand c;
      c.type = w.type;
      c.velocity = w.velocity;
      c.tool = w.tool;
      c.base = w.base;
      c.axes = w.axes;
      c.pose = w.pose;
      commands.push_back(c);
    }
  }
  const auto result = client_->sendSequence(std::move(commands), static_cast<double>(seq_approx_mm_));
  if (!result.ok) {
    addLog(LogLevel::Error, "sequence not started: " + result.error);
    return;
  }
  last_sequence_id_ = result.sequence_id;
}

// ---------------------------------------------------------------------- log

void GuiApp::addLog(LogLevel level, const std::string& text) {
  std::lock_guard<std::mutex> lock(log_mutex_);
  log_.push_back({std::chrono::system_clock::now(), level, text});
  while (log_.size() > kMaxLogLines) log_.pop_front();
}

void GuiApp::drawLogWindow() {
  ImGui::SetNextItemWidth(100);
  ImGui::Combo("Level", &log_min_level_, "Debug\0Info\0Warn\0Error\0");
  ImGui::SameLine();
  ImGui::Checkbox("Auto-scroll", &log_autoscroll_);
  ImGui::SameLine();
  if (ImGui::Button("Clear")) {
    std::lock_guard<std::mutex> lock(log_mutex_);
    log_.clear();
  }
  ImGui::Separator();

  ImGui::BeginChild("log_lines", ImVec2(0, 0), ImGuiChildFlags_None, ImGuiWindowFlags_HorizontalScrollbar);
  {
    std::lock_guard<std::mutex> lock(log_mutex_);
    for (const auto& line : log_) {
      if (static_cast<int>(line.level) < log_min_level_) continue;
      const std::time_t t = std::chrono::system_clock::to_time_t(line.time);
      std::tm tm{};
      localtime_r(&t, &tm);
      char ts[16];
      std::strftime(ts, sizeof(ts), "%H:%M:%S", &tm);
      ImGui::TextColored(levelColor(line.level), "%s %-5s %s", ts, toString(line.level), line.text.c_str());
    }
  }
  if (log_autoscroll_ && ImGui::GetScrollY() >= ImGui::GetScrollMaxY()) ImGui::SetScrollHereY(1.0f);
  ImGui::EndChild();
}

// ---------------------------------------------------------------------- ROS

#ifdef KUKA_BRIDGE_WITH_ROS2
void GuiApp::drawRosWindow() {
  if (!ros_node_) {
    ImGui::TextDisabled("ROS 2 node not running");
    return;
  }
  ImGui::Text("Node: %s", ros_node_->get_fully_qualified_name());
  bool accept = ros_node_->motionCommandsEnabled();
  if (ImGui::Checkbox("Accept motion commands from ROS", &accept)) ros_node_->setMotionCommandsEnabled(accept);
  if (accept) ImGui::TextColored(kYellow, "ROS topics can move the robot");

  ImGui::SeparatorText("Topics");
  const std::string ns = ros_node_->get_fully_qualified_name();
  ImGui::BulletText("pub joint_states  (sensor_msgs/JointState)");
  ImGui::BulletText("pub %s/tcp_pose  (geometry_msgs/PoseStamped)", ns.c_str());
  ImGui::BulletText("pub %s/status  (diagnostic_msgs/DiagnosticStatus)", ns.c_str());
  ImGui::BulletText("pub %s/command_events  (std_msgs/String)", ns.c_str());
  ImGui::BulletText("sub %s/joint_command  (sensor_msgs/JointState)", ns.c_str());
  ImGui::BulletText("sub %s/pose_command  (PoseStamped -> LIN)", ns.c_str());
  ImGui::BulletText("sub %s/pose_command_ptp  (PoseStamped -> PTP)", ns.c_str());
  ImGui::BulletText("sub %s/joint_trajectory  (JointTrajectory -> blended PTP)", ns.c_str());
  ImGui::BulletText("sub %s/pose_path  (PoseArray -> blended LIN)", ns.c_str());
  ImGui::BulletText("sub %s/override  (std_msgs/Int32)", ns.c_str());
  ImGui::BulletText("srv %s/abort  (std_srvs/Trigger)", ns.c_str());
  ImGui::BulletText("srv %s/enable_motion  (std_srvs/SetBool)", ns.c_str());
}
#endif

}  // namespace kuka_bridge