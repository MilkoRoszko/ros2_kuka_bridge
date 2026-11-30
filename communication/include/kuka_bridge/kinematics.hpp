// Kinematics of a KUKA 6-axis arm with spherical wrist (KR AGILUS family).
//
// The model is a list of URDF-style joints (origin + axis), so forward
// kinematics is exactly what robot_state_publisher computes from
// config/urdf/kr6_r900_sixx.urdf (this is checked by a unit test).
// Joint values are KUKA axis values A1..A6 in degrees; Cartesian values use
// KUKA conventions (mm, A/B/C = Z-Y-X Euler, degrees) and describe the
// FLANGE in the robot base ($POS_ACT with $TOOL = $BASE = $NULLFRAME).
//
// Used by the simulator; the real controller does its own kinematics.
#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "kuka_bridge/messages.hpp"

namespace kuka_bridge {

struct Vec3 {
  double x = 0.0, y = 0.0, z = 0.0;
};

struct Mat3 {
  double m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  Vec3 col(int c) const { return {m[0][c], m[1][c], m[2][c]}; }
};

Mat3 operator*(const Mat3& a, const Mat3& b);
Vec3 operator*(const Mat3& a, const Vec3& v);
Mat3 transpose(const Mat3& a);
Mat3 rotX(double rad);
Mat3 rotY(double rad);
Mat3 rotZ(double rad);
Mat3 axisAngle(const Vec3& axis, double rad);
Mat3 rpyToMatrix(double roll, double pitch, double yaw);  // URDF convention, radians
Mat3 abcToMatrix(double a_deg, double b_deg, double c_deg);
void matrixToAbc(const Mat3& r, double& a_deg, double& b_deg, double& c_deg);

struct JointDef {
  std::string name;
  Vec3 origin_xyz;  // metres, relative to the parent link
  Vec3 origin_rpy;  // radians
  Vec3 axis;
  double lower_deg = -180.0;
  double upper_deg = 180.0;
};

struct KinematicModel {
  std::string name;
  std::array<JointDef, kNumAxes> joints;

  static KinematicModel kr6R900Sixx();

  bool withinLimits(const AxisArray& axes_deg, double tolerance_deg = 1e-6) const;
  AxisArray lowerLimits() const;
  AxisArray upperLimits() const;
  // True if the chain has the layout required by the analytic IK below.
  bool supportsAnalyticIk() const;
};

// Flange pose in the robot base frame.
Frame forwardKinematics(const KinematicModel& model, const AxisArray& axes_deg);

// All solutions within the joint limits (empty = unreachable).
// In a wrist singularity (A5 = 0) A4 is taken from `wrist_seed_a4_deg`.
std::vector<AxisArray> inverseKinematics(const KinematicModel& model, const Frame& flange,
                                         double wrist_seed_a4_deg = 0.0);

// The solution closest to `seed` (e.g. the current axes), if any.
std::optional<AxisArray> inverseKinematicsNearest(const KinematicModel& model, const Frame& flange,
                                                  const AxisArray& seed);

}  // namespace kuka_bridge
