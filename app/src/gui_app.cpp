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

  client_->setLogCallback([this](LogLevel level, const std::string& msg) { addLog(level, msg); });
  addLog(LogLevel::Info, "config: " + (config_path_.empty() ? std::string("<built-in defaults>") : config_path_));
}

GuiApp::~GuiApp() { shutdown(); }

void GuiApp::shutdown() {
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
//   | Connection |                 | Commands        |
//   +------------+     Motion      |                 |
//   | Robot state|                 +-----------------+
//   +------------+-----------------+ ROS 2           |
//   | Log                          |                 |
//   +------------------------------+-----------------+

void GuiApp::draw() {
  handleShortcuts();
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
    const float h_cmd = std::floor(rows_h * 0.44f);
    panel("Commands", ImVec2(w_right, h_cmd), [this] { drawCommandsWindow(); });
    panel("ROS 2", ImVec2(w_right, rows_h - h_cmd), [this] { drawRosWindow(); });
#else
    panel("Commands", ImVec2(w_right, rows_h + sy), [this] { drawCommandsWindow(); });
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

bool GuiApp::motionAllowed() const { return motion_armed_ && client_->isConnected(); }

void GuiApp::reportSend(const SendResult& result, const char* what) {
  if (!result.ok) addLog(LogLevel::Error, std::string(what) + " not sent: " + result.error);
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
    reportSend(client_->moveAxisPtp(target, static_cast<double>(ptp_velocity_), tool_, base_), "PTP axes");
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
    reportSend(client_->moveCartPtp(target, static_cast<double>(ptp_velocity_), tool_, base_), "PTP cart");
  }
  ImGui::SameLine();
  if (ImGui::Button("Send LIN")) {
    reportSend(client_->moveCartLin(target, static_cast<double>(lin_velocity_), tool_, base_), "LIN");
  }
  ImGui::EndDisabled();
}

// ----------------------------------------------------------------- commands

void GuiApp::drawCommandsWindow() {
  ImGui::Text("In flight: %zu / %d", client_->inflightCount(), config_.max_inflight_commands);
  const auto records = client_->recentCommands(100);
  const auto now = std::chrono::steady_clock::now();
  const ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY |
                                ImGuiTableFlags_Resizable | ImGuiTableFlags_SizingFixedFit;
  if (ImGui::BeginTable("commands", 6, flags, ImVec2(0.0f, 0.0f))) {
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn("#");
    ImGui::TableSetupColumn("Type");
    ImGui::TableSetupColumn("Vel");
    ImGui::TableSetupColumn("Status");
    ImGui::TableSetupColumn("Age [s]");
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
      ImGui::TextColored(statusColor(it->status), "%s", toString(it->status));
      ImGui::TableNextColumn();
      ImGui::Text("%.1f", std::chrono::duration<double>(now - it->sent_at).count());
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(it->detail.c_str());
    }
    ImGui::EndTable();
  }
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
  ImGui::BulletText("sub %s/override  (std_msgs/Int32)", ns.c_str());
  ImGui::BulletText("srv %s/abort  (std_srvs/Trigger)", ns.c_str());
  ImGui::BulletText("srv %s/enable_motion  (std_srvs/SetBool)", ns.c_str());
}
#endif

}  // namespace kuka_bridge