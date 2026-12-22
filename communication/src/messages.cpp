#include "kuka_bridge/messages.hpp"

#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace kuka_bridge {

const char* toString(OperationMode mode) {
  switch (mode) {
    case OperationMode::T1: return "T1";
    case OperationMode::T2: return "T2";
    case OperationMode::Aut: return "AUT";
    case OperationMode::Ext: return "EXT";
    case OperationMode::Unknown: break;
  }
  return "?";
}

const char* toString(CommandType type) {
  switch (type) {
    case CommandType::PtpAxis: return "PTP_AXIS";
    case CommandType::PtpCart: return "PTP_CART";
    case CommandType::LinCart: return "LIN_CART";
  }
  return "?";
}

const char* toString(AckStatus status) {
  switch (status) {
    case AckStatus::Accepted: return "ACCEPTED";
    case AckStatus::Done: return "DONE";
    case AckStatus::Rejected: return "REJECTED";
    case AckStatus::Aborted: return "ABORTED";
  }
  return "?";
}

namespace protocol {
namespace {

constexpr const char* kAxisNames[kNumAxes] = {"A1", "A2", "A3", "A4", "A5", "A6"};

std::optional<double> toDouble(const std::optional<std::string>& s) {
  if (!s || s->empty()) return std::nullopt;
  errno = 0;
  char* end = nullptr;
  const double v = std::strtod(s->c_str(), &end);
  if (errno != 0 || end == s->c_str() || !std::isfinite(v)) return std::nullopt;
  while (*end != '\0' && std::isspace(static_cast<unsigned char>(*end)) != 0) ++end;
  if (*end != '\0') return std::nullopt;
  return v;
}

std::optional<int> toInt(const std::optional<std::string>& s) {
  const auto d = toDouble(s);  // KRL may print integers as "12" or "12.0"
  if (!d || *d < std::numeric_limits<int>::min() || *d > std::numeric_limits<int>::max()) return std::nullopt;
  return static_cast<int>(std::lround(*d));
}

std::optional<bool> toBool(const std::optional<std::string>& s) {
  if (!s) return std::nullopt;
  std::string v;
  for (char c : *s) v += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  if (v == "1" || v == "true") return true;
  if (v == "0" || v == "false") return false;
  return std::nullopt;
}

bool readFrame(const xml::Element& root, const char* element, Frame& f) {
  const auto x = toDouble(root.value(std::string(element) + "/@X"));
  const auto y = toDouble(root.value(std::string(element) + "/@Y"));
  const auto z = toDouble(root.value(std::string(element) + "/@Z"));
  const auto a = toDouble(root.value(std::string(element) + "/@A"));
  const auto b = toDouble(root.value(std::string(element) + "/@B"));
  const auto c = toDouble(root.value(std::string(element) + "/@C"));
  if (!x || !y || !z || !a || !b || !c) return false;
  f = Frame{*x, *y, *z, *a, *b, *c};
  return true;
}

bool readAxes(const xml::Element& root, const char* element, AxisArray& axes) {
  for (std::size_t i = 0; i < kNumAxes; ++i) {
    const auto v = toDouble(root.value(std::string(element) + "/@" + kAxisNames[i]));
    if (!v) return false;
    axes[i] = *v;
  }
  return true;
}

void writeFrame(xml::Element& parent, const char* element, const Frame& f) {
  auto& e = parent.addChild(element);
  e.setAttribute("X", formatReal(f.x));
  e.setAttribute("Y", formatReal(f.y));
  e.setAttribute("Z", formatReal(f.z));
  e.setAttribute("A", formatReal(f.a));
  e.setAttribute("B", formatReal(f.b));
  e.setAttribute("C", formatReal(f.c));
}

void writeAxes(xml::Element& parent, const char* element, const AxisArray& axes) {
  auto& e = parent.addChild(element);
  for (std::size_t i = 0; i < kNumAxes; ++i) e.setAttribute(kAxisNames[i], formatReal(axes[i]));
}

}  // namespace

std::string formatReal(double value) {
  if (!std::isfinite(value)) value = 0.0;
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.4f", value);
  return buf;
}

// ------------------------------------------------------------ PC side

std::optional<RobotState> parseRobotState(const xml::Element& root) {
  if (root.name != kStateRoot) return std::nullopt;
  RobotState s;
  if (!readFrame(root, "Pos", s.tcp)) return std::nullopt;
  if (!readAxes(root, "Axis", s.axes)) return std::nullopt;

  const auto mode = toInt(root.value("Status/@Mode"));
  const auto ov = toInt(root.value("Status/@Ov"));
  if (!mode || !ov) return std::nullopt;
  s.mode = (*mode >= 0 && *mode <= 4) ? static_cast<OperationMode>(*mode) : OperationMode::Unknown;
  s.override_percent = *ov;
  s.tool = toInt(root.value("Status/@Tool")).value_or(-1);
  s.base = toInt(root.value("Status/@Base")).value_or(-1);
  s.drives_ready = toBool(root.value("Status/@Peri")).value_or(false);
  s.busy = toBool(root.value("Status/@Busy")).value_or(false);
  s.active_command_id = toInt(root.value("Status/@CmdId")).value_or(0);
  s.sequence = toInt(root.value("Status/@Seq")).value_or(0);
  return s;
}

std::optional<RobotAck> parseRobotAck(const xml::Element& root) {
  if (root.name != kAckRoot) return std::nullopt;
  const auto id = toInt(root.value("Id"));
  const auto status = toInt(root.value("Status"));
  if (!id || !status) return std::nullopt;
  switch (*status) {
    case 1: case 2: case -1: case -2: break;
    default: return std::nullopt;
  }
  return RobotAck{*id, static_cast<AckStatus>(*status)};
}

std::string serialize(const RobotCommand& command) {
  // Every field is always sent: the robot reads all EKI memories for each
  // record, so a missing element would shift the FIFOs out of sync.
  xml::Element root(kCommandRoot);
  root.addChild("Id").setText(std::to_string(command.id));
  root.addChild("Type").setText(std::to_string(static_cast<int>(command.type)));
  root.addChild("Vel").setText(formatReal(command.velocity));
  root.addChild("Tool").setText(std::to_string(command.tool));
  root.addChild("Base").setText(std::to_string(command.base));
  root.addChild("Apo").setText(formatReal(command.approx_mm));
  writeAxes(root, "Axis", command.axes);
  writeFrame(root, "Pos", command.pose);
  return xml::serialize(root);
}

std::string serialize(const RobotControl& control) {
  // Only present fields are sent: each element raises its own $FLAG.
  xml::Element root(kControlRoot);
  if (control.override_percent) root.addChild("Ov").setText(std::to_string(*control.override_percent));
  if (control.abort) root.addChild("Abort").setText("1");
  return xml::serialize(root);
}

// --------------------------------------------------------- robot side

std::optional<RobotCommand> parseRobotCommand(const xml::Element& root) {
  if (root.name != kCommandRoot) return std::nullopt;
  RobotCommand c;
  const auto id = toInt(root.value("Id"));
  const auto type = toInt(root.value("Type"));
  const auto vel = toDouble(root.value("Vel"));
  const auto tool = toInt(root.value("Tool"));
  const auto base = toInt(root.value("Base"));
  const auto apo = toDouble(root.value("Apo"));
  if (!id || !type || !vel || !tool || !base || !apo) return std::nullopt;
  c.id = *id;
  c.type = static_cast<CommandType>(*type);  // validated by the executor
  c.velocity = *vel;
  c.tool = *tool;
  c.base = *base;
  c.approx_mm = *apo;
  if (!readAxes(root, "Axis", c.axes)) return std::nullopt;
  if (!readFrame(root, "Pos", c.pose)) return std::nullopt;
  return c;
}

std::optional<RobotControl> parseRobotControl(const xml::Element& root) {
  if (root.name != kControlRoot) return std::nullopt;
  RobotControl c;
  if (root.child("Ov") != nullptr) {
    c.override_percent = toInt(root.value("Ov"));
    if (!c.override_percent) return std::nullopt;
  }
  if (root.child("Abort") != nullptr) c.abort = toBool(root.value("Abort")).value_or(false);
  return c;
}

std::string serialize(const RobotState& state) {
  xml::Element root(kStateRoot);
  writeFrame(root, "Pos", state.tcp);
  writeAxes(root, "Axis", state.axes);
  auto& st = root.addChild("Status");
  st.setAttribute("Mode", std::to_string(static_cast<int>(state.mode)));
  st.setAttribute("Ov", std::to_string(state.override_percent));
  st.setAttribute("Tool", std::to_string(state.tool));
  st.setAttribute("Base", std::to_string(state.base));
  st.setAttribute("Peri", state.drives_ready ? "1" : "0");
  st.setAttribute("Busy", state.busy ? "1" : "0");
  st.setAttribute("CmdId", std::to_string(state.active_command_id));
  st.setAttribute("Seq", std::to_string(state.sequence));
  return xml::serialize(root);
}

std::string serialize(const RobotAck& ack) {
  xml::Element root(kAckRoot);
  root.addChild("Id").setText(std::to_string(ack.id));
  root.addChild("Status").setText(std::to_string(static_cast<int>(ack.status)));
  return xml::serialize(root);
}

}  // namespace protocol
}  // namespace kuka_bridge
