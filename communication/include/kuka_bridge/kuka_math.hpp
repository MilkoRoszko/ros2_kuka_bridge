// Unit and orientation conversions between KUKA and ROS conventions.
//
// KUKA: mm, degrees, orientation A/B/C = intrinsic Z-Y'-X'' Euler angles
//       (R = Rz(A) * Ry(B) * Rx(C)).
// ROS : m, radians, orientation as a unit quaternion (REP 103).
#pragma once

#include "kuka_bridge/messages.hpp"

namespace kuka_bridge {

constexpr double kPi = 3.14159265358979323846;
constexpr double deg2rad(double deg) { return deg * kPi / 180.0; }
constexpr double rad2deg(double rad) { return rad * 180.0 / kPi; }

struct Quaternion {
  double w = 1.0, x = 0.0, y = 0.0, z = 0.0;
};

struct Pose {  // ROS-style pose: metres + quaternion
  double x = 0.0, y = 0.0, z = 0.0;
  Quaternion q;
};

Quaternion abcToQuaternion(double a_deg, double b_deg, double c_deg);
// Returns A/B/C in degrees. Near B = +-90 deg (gimbal lock) C is set to 0.
void quaternionToAbc(const Quaternion& q, double& a_deg, double& b_deg, double& c_deg);

// Spherical linear interpolation, t in [0, 1] (shortest path).
Quaternion slerp(const Quaternion& a, const Quaternion& b, double t);
// Rotation angle between two orientations, degrees (0..180).
double angularDistanceDeg(const Quaternion& a, const Quaternion& b);

Pose frameToPose(const Frame& frame);
Frame poseToFrame(const Pose& pose);

}  // namespace kuka_bridge
