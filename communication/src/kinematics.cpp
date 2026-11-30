#include "kuka_bridge/kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "kuka_bridge/kuka_math.hpp"

namespace kuka_bridge {

// ---------------------------------------------------------------- matrices

Mat3 operator*(const Mat3& a, const Mat3& b) {
  Mat3 r;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      r.m[i][j] = a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j] + a.m[i][2] * b.m[2][j];
    }
  }
  return r;
}

Vec3 operator*(const Mat3& a, const Vec3& v) {
  return {a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z,
          a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
          a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z};
}

Mat3 transpose(const Mat3& a) {
  Mat3 r;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) r.m[i][j] = a.m[j][i];
  }
  return r;
}

Mat3 rotX(double t) {
  Mat3 r;
  const double c = std::cos(t), s = std::sin(t);
  r.m[1][1] = c; r.m[1][2] = -s;
  r.m[2][1] = s; r.m[2][2] = c;
  return r;
}

Mat3 rotY(double t) {
  Mat3 r;
  const double c = std::cos(t), s = std::sin(t);
  r.m[0][0] = c; r.m[0][2] = s;
  r.m[2][0] = -s; r.m[2][2] = c;
  return r;
}

Mat3 rotZ(double t) {
  Mat3 r;
  const double c = std::cos(t), s = std::sin(t);
  r.m[0][0] = c; r.m[0][1] = -s;
  r.m[1][0] = s; r.m[1][1] = c;
  return r;
}

Mat3 axisAngle(const Vec3& axis, double t) {
  const double n = std::sqrt(axis.x * axis.x + axis.y * axis.y + axis.z * axis.z);
  const double x = axis.x / n, y = axis.y / n, z = axis.z / n;
  const double c = std::cos(t), s = std::sin(t), v = 1.0 - c;
  Mat3 r;
  r.m[0][0] = x * x * v + c;     r.m[0][1] = x * y * v - z * s; r.m[0][2] = x * z * v + y * s;
  r.m[1][0] = y * x * v + z * s; r.m[1][1] = y * y * v + c;     r.m[1][2] = y * z * v - x * s;
  r.m[2][0] = z * x * v - y * s; r.m[2][1] = z * y * v + x * s; r.m[2][2] = z * z * v + c;
  return r;
}

Mat3 rpyToMatrix(double roll, double pitch, double yaw) { return rotZ(yaw) * rotY(pitch) * rotX(roll); }

Mat3 abcToMatrix(double a_deg, double b_deg, double c_deg) {
  return rotZ(deg2rad(a_deg)) * rotY(deg2rad(b_deg)) * rotX(deg2rad(c_deg));
}

void matrixToAbc(const Mat3& r, double& a_deg, double& b_deg, double& c_deg) {
  const double sb = std::clamp(-r.m[2][0], -1.0, 1.0);
  const double b = std::asin(sb);
  double a = 0.0;
  double c = 0.0;
  if (std::abs(sb) < 1.0 - 1e-9) {
    a = std::atan2(r.m[1][0], r.m[0][0]);
    c = std::atan2(r.m[2][1], r.m[2][2]);
  } else {
    a = std::atan2(-r.m[0][1], r.m[1][1]);  // gimbal lock: everything into A
  }
  a_deg = rad2deg(a);
  b_deg = rad2deg(b);
  c_deg = rad2deg(c);
}

// ------------------------------------------------------------------- model

KinematicModel KinematicModel::kr6R900Sixx() {
  // Same numbers as config/urdf/kr6_r900_sixx.urdf (from ROS-Industrial kuka_experimental).
  KinematicModel k;
  k.name = "KR 6 R900 sixx";
  k.joints = {{
      {"joint_a1", {0.0, 0.0, 0.400}, {}, {0, 0, -1}, -170.0, 170.0},
      {"joint_a2", {0.025, 0.0, 0.0}, {}, {0, 1, 0}, -190.0, 45.0},
      {"joint_a3", {0.455, 0.0, 0.0}, {}, {0, 1, 0}, -120.0, 156.0},
      {"joint_a4", {0.0, 0.0, 0.035}, {}, {-1, 0, 0}, -185.0, 185.0},
      {"joint_a5", {0.420, 0.0, 0.0}, {}, {0, 1, 0}, -120.0, 120.0},
      {"joint_a6", {0.080, 0.0, 0.0}, {}, {-1, 0, 0}, -350.0, 350.0},
  }};
  return k;
}

bool KinematicModel::withinLimits(const AxisArray& axes, double tol) const {
  for (std::size_t i = 0; i < kNumAxes; ++i) {
    if (axes[i] < joints[i].lower_deg - tol || axes[i] > joints[i].upper_deg + tol) return false;
  }
  return true;
}

AxisArray KinematicModel::lowerLimits() const {
  AxisArray a{};
  for (std::size_t i = 0; i < kNumAxes; ++i) a[i] = joints[i].lower_deg;
  return a;
}

AxisArray KinematicModel::upperLimits() const {
  AxisArray a{};
  for (std::size_t i = 0; i < kNumAxes; ++i) a[i] = joints[i].upper_deg;
  return a;
}

namespace {

bool near(const Vec3& a, double x, double y, double z) {
  return std::abs(a.x - x) < 1e-12 && std::abs(a.y - y) < 1e-12 && std::abs(a.z - z) < 1e-12;
}

bool zero(const Vec3& v) { return near(v, 0, 0, 0); }

double wrapPi(double a) {
  while (a > kPi) a -= 2.0 * kPi;
  while (a <= -kPi) a += 2.0 * kPi;
  return a;
}

}  // namespace

bool KinematicModel::supportsAnalyticIk() const {
  const auto& j = joints;
  for (const auto& jt : j) {
    if (!zero(jt.origin_rpy)) return false;
  }
  return near(j[0].axis, 0, 0, -1) && j[0].origin_xyz.x == 0.0 && j[0].origin_xyz.y == 0.0 &&
         near(j[1].axis, 0, 1, 0) && j[1].origin_xyz.y == 0.0 && j[1].origin_xyz.z == 0.0 &&
         near(j[2].axis, 0, 1, 0) && j[2].origin_xyz.y == 0.0 && j[2].origin_xyz.z == 0.0 &&
         near(j[3].axis, -1, 0, 0) && j[3].origin_xyz.x == 0.0 && j[3].origin_xyz.y == 0.0 &&
         near(j[4].axis, 0, 1, 0) && j[4].origin_xyz.y == 0.0 && j[4].origin_xyz.z == 0.0 &&
         near(j[5].axis, -1, 0, 0) && j[5].origin_xyz.y == 0.0 && j[5].origin_xyz.z == 0.0;
}

// --------------------------------------------------------------------- FK

Frame forwardKinematics(const KinematicModel& model, const AxisArray& axes_deg) {
  Mat3 r;
  Vec3 p;
  for (std::size_t i = 0; i < kNumAxes; ++i) {
    const JointDef& j = model.joints[i];
    const Vec3 o = r * j.origin_xyz;
    p = {p.x + o.x, p.y + o.y, p.z + o.z};
    r = r * rpyToMatrix(j.origin_rpy.x, j.origin_rpy.y, j.origin_rpy.z) * axisAngle(j.axis, deg2rad(axes_deg[i]));
  }
  Frame f;
  f.x = p.x * 1000.0;
  f.y = p.y * 1000.0;
  f.z = p.z * 1000.0;
  matrixToAbc(r, f.a, f.b, f.c);
  return f;
}

// --------------------------------------------------------------------- IK

std::vector<AxisArray> inverseKinematics(const KinematicModel& model, const Frame& flange, double wrist_seed_a4_deg) {
  std::vector<AxisArray> result;
  if (!model.supportsAnalyticIk()) return result;

  const double d1 = model.joints[0].origin_xyz.z;
  const double a1 = model.joints[1].origin_xyz.x;
  const double a2 = model.joints[2].origin_xyz.x;
  const double a3 = model.joints[3].origin_xyz.z;
  const double d4 = model.joints[4].origin_xyz.x;
  const double d6 = model.joints[5].origin_xyz.x;
  const double L3 = std::hypot(d4, a3);
  const double phi = std::atan2(a3, d4);

  const Mat3 R = abcToMatrix(flange.a, flange.b, flange.c);
  const Vec3 x6 = R.col(0);  // flange x axis = A6 axis
  const Vec3 w{flange.x / 1000.0 - d6 * x6.x, flange.y / 1000.0 - d6 * x6.y, flange.z / 1000.0 - d6 * x6.z};
  const double rho = std::hypot(w.x, w.y);

  std::vector<std::array<double, kNumAxes>> raw;  // radians, before limit expansion

  for (int arm = 0; arm < 2; ++arm) {
    // A1 rotates about -Z: the arm plane is at angle -q1.
    double q1 = rho > 1e-9 ? -std::atan2(w.y, w.x) : 0.0;
    double r = rho;
    if (arm == 1) {
      q1 = wrapPi(q1 + kPi);
      r = -rho;
    }
    const double dx = r - a1;
    const double dz = w.z - d1;
    double c = (dx * dx + dz * dz - a2 * a2 - L3 * L3) / (2.0 * a2 * L3);
    if (c > 1.0 + 1e-9 || c < -1.0 - 1e-9) continue;
    c = std::clamp(c, -1.0, 1.0);

    for (int elbow = 0; elbow < 2; ++elbow) {
      const double delta = (elbow == 0 ? 1.0 : -1.0) * std::acos(c);
      // angles measured in the arm plane, counter-clockwise from the radial axis
      const double alpha2 = std::atan2(dz, dx) - std::atan2(L3 * std::sin(delta), a2 + L3 * std::cos(delta));
      const double alpha3 = alpha2 + delta;
      const double q2 = -alpha2;  // positive A2 lowers the arm
      const double q23 = phi - alpha3;
      const double q3 = q23 - q2;

      // Wrist: R = Rz(-q1) Ry(q23) * Rx(-q4) Ry(q5) Rx(-q6)
      const Mat3 M = transpose(rotZ(-q1) * rotY(q23)) * R;
      const double cb = std::clamp(M.m[0][0], -1.0, 1.0);
      const double sb_abs = std::sqrt(std::max(0.0, 1.0 - cb * cb));
      if (sb_abs > 1e-7) {
        for (int flip = 0; flip < 2; ++flip) {
          const double b = std::atan2(flip == 0 ? sb_abs : -sb_abs, cb);
          const double sb = std::sin(b);
          const double a = std::atan2(M.m[1][0] / sb, -M.m[2][0] / sb);
          const double cc = std::atan2(M.m[0][1] / sb, M.m[0][2] / sb);
          raw.push_back({q1, q2, q3, -a, b, -cc});
        }
      } else if (cb > 0.0) {
        // A5 = 0: only A4 + A6 is defined. M = Rx(a + c), a = -q4, c = -q6
        const double sum = std::atan2(M.m[2][1], M.m[1][1]);
        const double q4 = deg2rad(wrist_seed_a4_deg);
        raw.push_back({q1, q2, q3, q4, 0.0, -sum - q4});
      }
      // A5 = +-180 deg is outside the limits of every Agilus - ignored
    }
  }

  // Normalise, then add +-360 deg variants that are still within the limits.
  for (const auto& q : raw) {
    std::array<std::vector<double>, kNumAxes> options;
    bool ok = true;
    for (std::size_t i = 0; i < kNumAxes && ok; ++i) {
      const double base = rad2deg(wrapPi(q[i]));
      for (double k : {-360.0, 0.0, 360.0}) {
        const double v = base + k;
        if (v >= model.joints[i].lower_deg - 1e-9 && v <= model.joints[i].upper_deg + 1e-9) options[i].push_back(v);
      }
      ok = !options[i].empty();
    }
    if (!ok) continue;
    AxisArray s{};
    // cartesian product (small: at most 3 values per axis, usually 1)
    std::array<std::size_t, kNumAxes> idx{};
    for (;;) {
      for (std::size_t i = 0; i < kNumAxes; ++i) s[i] = options[i][idx[i]];
      result.push_back(s);
      std::size_t i = 0;
      while (i < kNumAxes && ++idx[i] == options[i].size()) {
        idx[i] = 0;
        ++i;
      }
      if (i == kNumAxes) break;
    }
  }
  return result;
}

std::optional<AxisArray> inverseKinematicsNearest(const KinematicModel& model, const Frame& flange,
                                                  const AxisArray& seed) {
  const auto solutions = inverseKinematics(model, flange, seed[3]);
  std::optional<AxisArray> best;
  double best_cost = std::numeric_limits<double>::infinity();
  for (const auto& s : solutions) {
    double cost = 0.0;
    for (std::size_t i = 0; i < kNumAxes; ++i) {
      const double d = s[i] - seed[i];
      cost += d * d * (i < 3 ? 2.0 : 1.0);  // prefer keeping the main axes
    }
    if (cost < best_cost) {
      best_cost = cost;
      best = s;
    }
  }
  return best;
}

}  // namespace kuka_bridge
