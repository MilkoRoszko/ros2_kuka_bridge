// Data types and XML (de)serialization of the bridge protocol.
//
// The XML layout here MUST match the EKI configuration files in
// kuka/EthernetKRL/*.xml - those files are the protocol contract.
//
//   Channel "RosState" (KRC port 54600, Submit interpreter)
//     robot -> PC : <RobotState>   (cyclic, ~50 Hz)
//     PC -> robot : <RobotControl> (override, abort)
//   Channel "RosCmd"   (KRC port 54601, robot interpreter)
//     PC -> robot : <RobotCommand> (motion, queued FIFO on the robot)
//     robot -> PC : <RobotAck>     (accepted / done / rejected / aborted)
//
// Continuous motion (protocol v0.3): the robot reads and plans commands in
// its advance run, several motions ahead. RobotCommand/Apo > 0 [mm] makes the
// motion approximated (C_DIS): the robot blends into the next command instead
// of stopping. Apo > 0 means "another point follows" - the last point of a
// sequence must have Apo = 0, otherwise the robot waits at the start of the
// approximation arc for a successor that never comes.
//
// Units follow KUKA conventions: mm and degrees, orientation as A/B/C
// (rotation about Z, then Y, then X).
#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <string>

#include "kuka_bridge/xml.hpp"

namespace kuka_bridge {

constexpr std::size_t kNumAxes = 6;
using AxisArray = std::array<double, kNumAxes>;  // degrees

struct Frame {
  double x = 0.0, y = 0.0, z = 0.0;  // mm
  double a = 0.0, b = 0.0, c = 0.0;  // deg
};

enum class OperationMode : int { Unknown = 0, T1 = 1, T2 = 2, Aut = 3, Ext = 4 };

struct RobotState {
  Frame tcp;                // $POS_ACT in the active tool/base
  AxisArray axes{};         // $AXIS_ACT
  OperationMode mode = OperationMode::Unknown;
  int override_percent = 0; // $OV_PRO
  int tool = -1;            // $ACT_TOOL
  int base = -1;            // $ACT_BASE
  bool drives_ready = false;// $PERI_RDY
  bool busy = false;        // ros_bridge.src is executing a command
  int active_command_id = 0;
  int sequence = 0;         // increments with every message
};

enum class CommandType : int { PtpAxis = 1, PtpCart = 2, LinCart = 3 };

struct RobotCommand {
  int id = 0;
  CommandType type = CommandType::PtpAxis;
  double velocity = 10.0;  // PTP: percent of max axis speed, LIN: mm/s
  int tool = 1;            // TOOL_DATA index (0 = flange)
  int base = 0;            // BASE_DATA index (0 = world)
  double approx_mm = 0.0;  // Apo: 0 = exact stop, > 0 = approximation distance (C_DIS) [mm]
  AxisArray axes{};        // used by PtpAxis
  Frame pose;              // used by PtpCart / LinCart
  bool quiet = false;      // PC only (not sent): log answers at debug level (teleop stream)
};

// Accepted = validated and planned by the robot's advance run (the motion may
// start later, after the motions planned before it). Done = end point reached,
// or the middle of the approximation arc for an approximated motion.
enum class AckStatus : int { Accepted = 1, Done = 2, Rejected = -1, Aborted = -2 };

struct RobotAck {
  int id = 0;
  AckStatus status = AckStatus::Accepted;
};

struct RobotControl {
  std::optional<int> override_percent;
  bool abort = false;
};

const char* toString(OperationMode mode);
const char* toString(CommandType type);
const char* toString(AckStatus status);

namespace protocol {

inline constexpr const char* kStateRoot = "RobotState";
inline constexpr const char* kControlRoot = "RobotControl";
inline constexpr const char* kCommandRoot = "RobotCommand";
inline constexpr const char* kAckRoot = "RobotAck";

// PC side
std::optional<RobotState> parseRobotState(const xml::Element& root);
std::optional<RobotAck> parseRobotAck(const xml::Element& root);
std::string serialize(const RobotCommand& command);
std::string serialize(const RobotControl& control);

// Robot side (used by the simulator and tests)
std::optional<RobotCommand> parseRobotCommand(const xml::Element& root);
std::optional<RobotControl> parseRobotControl(const xml::Element& root);
std::string serialize(const RobotState& state);
std::string serialize(const RobotAck& ack);

// Number formatting used on the wire (fixed point, no exponent - KRL safe).
std::string formatReal(double value);

}  // namespace protocol
}  // namespace kuka_bridge
