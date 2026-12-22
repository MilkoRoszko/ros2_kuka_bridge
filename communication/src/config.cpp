#include "kuka_bridge/config.hpp"

#include <cctype>
#include <cerrno>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <map>
#include <sstream>

namespace kuka_bridge {
namespace {

std::string trim(const std::string& s) {
  std::size_t b = 0;
  std::size_t e = s.size();
  while (b < e && std::isspace(static_cast<unsigned char>(s[b])) != 0) ++b;
  while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1])) != 0) --e;
  return s.substr(b, e - b);
}

std::string stripComment(const std::string& line) {
  char quote = 0;
  for (std::size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (quote != 0) {
      if (c == quote) quote = 0;
    } else if (c == '"' || c == '\'') {
      quote = c;
    } else if (c == '#' && (i == 0 || std::isspace(static_cast<unsigned char>(line[i - 1])) != 0)) {
      return line.substr(0, i);
    }
  }
  return line;
}

std::string unquote(const std::string& s) {
  if (s.size() >= 2 && (s.front() == '"' || s.front() == '\'') && s.back() == s.front()) {
    return s.substr(1, s.size() - 2);
  }
  return s;
}

bool parseInt(const std::string& s, int& out) {
  errno = 0;
  char* end = nullptr;
  const long v = std::strtol(s.c_str(), &end, 10);
  if (errno != 0 || end == s.c_str() || *end != '\0') return false;
  out = static_cast<int>(v);
  return true;
}

bool parseDouble(const std::string& s, double& out) {
  errno = 0;
  char* end = nullptr;
  const double v = std::strtod(s.c_str(), &end);
  if (errno != 0 || end == s.c_str() || *end != '\0') return false;
  out = v;
  return true;
}

bool parseBool(const std::string& s, bool& out) {
  std::string v;
  for (char c : s) v += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  if (v == "true" || v == "yes" || v == "on" || v == "1") { out = true; return true; }
  if (v == "false" || v == "no" || v == "off" || v == "0") { out = false; return true; }
  return false;
}

bool parseStringList(const std::string& s, std::vector<std::string>& out) {
  if (s.size() < 2 || s.front() != '[' || s.back() != ']') return false;
  out.clear();
  std::stringstream ss(s.substr(1, s.size() - 2));
  std::string item;
  while (std::getline(ss, item, ',')) {
    item = unquote(trim(item));
    if (!item.empty()) out.push_back(item);
  }
  return true;
}

}  // namespace

bool loadConfigFile(const std::string& path, BridgeConfig& cfg, std::string* error,
                    std::vector<std::string>* warnings) {
  std::ifstream in(path);
  if (!in) {
    if (error) *error = "cannot open config file: " + path;
    return false;
  }

  using Setter = std::function<bool(const std::string&)>;
  const std::map<std::string, Setter> setters = {
      {"robot_ip", [&](const std::string& v) { cfg.robot_ip = unquote(v); return !cfg.robot_ip.empty(); }},
      {"state_port", [&](const std::string& v) { return parseInt(v, cfg.state_port); }},
      {"command_port", [&](const std::string& v) { return parseInt(v, cfg.command_port); }},
      {"connect_timeout_ms", [&](const std::string& v) { return parseInt(v, cfg.connect_timeout_ms); }},
      {"reconnect_interval_ms", [&](const std::string& v) { return parseInt(v, cfg.reconnect_interval_ms); }},
      {"state_timeout_ms", [&](const std::string& v) { return parseInt(v, cfg.state_timeout_ms); }},
      {"max_inflight_commands", [&](const std::string& v) { return parseInt(v, cfg.max_inflight_commands); }},
      {"max_ptp_velocity_percent", [&](const std::string& v) { return parseDouble(v, cfg.max_ptp_velocity_percent); }},
      {"max_lin_velocity_mm_s", [&](const std::string& v) { return parseDouble(v, cfg.max_lin_velocity_mm_s); }},
      {"default_ptp_velocity_percent", [&](const std::string& v) { return parseDouble(v, cfg.default_ptp_velocity_percent); }},
      {"default_lin_velocity_mm_s", [&](const std::string& v) { return parseDouble(v, cfg.default_lin_velocity_mm_s); }},
      {"default_tool", [&](const std::string& v) { return parseInt(v, cfg.default_tool); }},
      {"default_base", [&](const std::string& v) { return parseInt(v, cfg.default_base); }},
      {"max_approx_mm", [&](const std::string& v) { return parseDouble(v, cfg.max_approx_mm); }},
      {"default_approx_mm", [&](const std::string& v) { return parseDouble(v, cfg.default_approx_mm); }},
      {"max_sequence_length", [&](const std::string& v) { return parseInt(v, cfg.max_sequence_length); }},
      {"teleop_max_lin_mm_s", [&](const std::string& v) { return parseDouble(v, cfg.teleop_max_lin_mm_s); }},
      {"teleop_max_rot_deg_s", [&](const std::string& v) { return parseDouble(v, cfg.teleop_max_rot_deg_s); }},
      {"teleop_max_axis_deg_s", [&](const std::string& v) { return parseDouble(v, cfg.teleop_max_axis_deg_s); }},
      {"teleop_segment_ms", [&](const std::string& v) { return parseInt(v, cfg.teleop_segment_ms); }},
      {"teleop_lookahead", [&](const std::string& v) { return parseInt(v, cfg.teleop_lookahead); }},
      {"joint_names", [&](const std::string& v) { return parseStringList(v, cfg.joint_names); }},
      {"base_frame_id", [&](const std::string& v) { cfg.base_frame_id = unquote(v); return true; }},
      {"accept_motion_commands", [&](const std::string& v) { return parseBool(v, cfg.accept_motion_commands); }},
  };

  std::string line;
  int line_no = 0;
  while (std::getline(in, line)) {
    ++line_no;
    line = trim(stripComment(line));
    if (line.empty() || line == "---") continue;
    const std::size_t colon = line.find(':');
    if (colon == std::string::npos) continue;
    const std::string key = trim(line.substr(0, colon));
    const std::string value = trim(line.substr(colon + 1));
    if (value.empty()) continue;  // section header such as "ros__parameters:"

    const auto it = setters.find(key);
    if (it == setters.end()) {
      if (warnings) warnings->push_back(path + ":" + std::to_string(line_no) + ": unknown key '" + key + "'");
      continue;
    }
    if (!it->second(value)) {
      if (error) *error = path + ":" + std::to_string(line_no) + ": invalid value for '" + key + "': " + value;
      return false;
    }
  }
  return true;
}

std::string validate(const BridgeConfig& c) {
  auto port_ok = [](int p) { return p > 0 && p < 65536; };
  if (c.robot_ip.empty()) return "robot_ip is empty";
  if (!port_ok(c.state_port) || !port_ok(c.command_port)) return "invalid port number";
  if (c.state_port == c.command_port) return "state_port and command_port must differ";
  if (c.max_inflight_commands < 1 || c.max_inflight_commands > 15)
    return "max_inflight_commands must be 1..15 (EKI memory limit is 16)";
  if (c.max_ptp_velocity_percent <= 0.0 || c.max_ptp_velocity_percent > 100.0)
    return "max_ptp_velocity_percent must be in (0, 100]";
  if (c.max_lin_velocity_mm_s <= 0.0) return "max_lin_velocity_mm_s must be > 0";
  if (c.joint_names.size() != 6) return "joint_names must contain exactly 6 names";
  if (c.default_tool < 0 || c.default_tool > 16) return "default_tool must be 0..16";
  if (c.default_base < 0 || c.default_base > 32) return "default_base must be 0..32";
  if (c.max_approx_mm < 0.0) return "max_approx_mm must be >= 0";
  if (c.default_approx_mm < 0.0 || c.default_approx_mm > c.max_approx_mm)
    return "default_approx_mm must be in [0, max_approx_mm]";
  if (c.max_sequence_length < 1) return "max_sequence_length must be >= 1";
  if (c.teleop_max_lin_mm_s <= 0.0 || c.teleop_max_rot_deg_s <= 0.0 || c.teleop_max_axis_deg_s <= 0.0)
    return "teleop_max_* speeds must be > 0";
  if (c.teleop_segment_ms < 50 || c.teleop_segment_ms > 500) return "teleop_segment_ms must be 50..500";
  if (c.teleop_lookahead < 1 || c.teleop_lookahead > 6) return "teleop_lookahead must be 1..6";
  return {};
}

}  // namespace kuka_bridge
