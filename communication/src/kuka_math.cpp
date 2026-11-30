#include "kuka_bridge/kuka_math.hpp"

#include <algorithm>
#include <cmath>

namespace kuka_bridge {

Quaternion abcToQuaternion(double a_deg, double b_deg, double c_deg) {
  const double ha = deg2rad(a_deg) * 0.5;  // yaw   (Z)
  const double hb = deg2rad(b_deg) * 0.5;  // pitch (Y)
  const double hc = deg2rad(c_deg) * 0.5;  // roll  (X)
  const double ca = std::cos(ha), sa = std::sin(ha);
  const double cb = std::cos(hb), sb = std::sin(hb);
  const double cc = std::cos(hc), sc = std::sin(hc);
  // q = qz(A) * qy(B) * qx(C)
  Quaternion q;
  q.w = ca * cb * cc + sa * sb * sc;
  q.x = ca * cb * sc - sa * sb * cc;
  q.y = ca * sb * cc + sa * cb * sc;
  q.z = sa * cb * cc - ca * sb * sc;
  return q;
}

void quaternionToAbc(const Quaternion& in, double& a_deg, double& b_deg, double& c_deg) {
  const double n = std::sqrt(in.w * in.w + in.x * in.x + in.y * in.y + in.z * in.z);
  Quaternion q = in;
  if (n > 1e-12) {
    q.w /= n; q.x /= n; q.y /= n; q.z /= n;
  } else {
    q = Quaternion{};
  }
  // Rotation matrix elements needed for Z-Y-X extraction.
  const double r00 = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  const double r10 = 2.0 * (q.x * q.y + q.w * q.z);
  const double r20 = 2.0 * (q.x * q.z - q.w * q.y);
  const double r21 = 2.0 * (q.y * q.z + q.w * q.x);
  const double r22 = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
  const double r01 = 2.0 * (q.x * q.y - q.w * q.z);
  const double r11 = 1.0 - 2.0 * (q.x * q.x + q.z * q.z);

  const double sb = std::clamp(-r20, -1.0, 1.0);
  const double b = std::asin(sb);
  double a = 0.0;
  double c = 0.0;
  if (std::abs(sb) < 1.0 - 1e-9) {
    a = std::atan2(r10, r00);
    c = std::atan2(r21, r22);
  } else {
    // Gimbal lock: only A +- C is defined; put everything into A.
    a = std::atan2(-r01, r11);
    c = 0.0;
  }
  a_deg = rad2deg(a);
  b_deg = rad2deg(b);
  c_deg = rad2deg(c);
}

namespace {
Quaternion normalized(const Quaternion& q) {
  const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (n < 1e-12) return Quaternion{};
  return Quaternion{q.w / n, q.x / n, q.y / n, q.z / n};
}
}  // namespace

Quaternion slerp(const Quaternion& qa, const Quaternion& qb_in, double t) {
  const Quaternion a = normalized(qa);
  Quaternion b = normalized(qb_in);
  double dot = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
  if (dot < 0.0) {  // take the short way round
    b = Quaternion{-b.w, -b.x, -b.y, -b.z};
    dot = -dot;
  }
  if (dot > 0.9995) {  // nearly identical: linear interpolation is accurate
    return normalized(Quaternion{a.w + t * (b.w - a.w), a.x + t * (b.x - a.x), a.y + t * (b.y - a.y),
                                 a.z + t * (b.z - a.z)});
  }
  const double theta = std::acos(std::clamp(dot, -1.0, 1.0));
  const double sa = std::sin((1.0 - t) * theta) / std::sin(theta);
  const double sb = std::sin(t * theta) / std::sin(theta);
  return Quaternion{sa * a.w + sb * b.w, sa * a.x + sb * b.x, sa * a.y + sb * b.y, sa * a.z + sb * b.z};
}

double angularDistanceDeg(const Quaternion& qa, const Quaternion& qb_in) {
  // 2*atan2(|a-b|, |a+b|) is accurate for tiny and for large angles (acos is not)
  const Quaternion a = normalized(qa);
  Quaternion b = normalized(qb_in);
  if (a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z < 0.0) b = Quaternion{-b.w, -b.x, -b.y, -b.z};
  const double dw = a.w - b.w, dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
  const double sw = a.w + b.w, sx = a.x + b.x, sy = a.y + b.y, sz = a.z + b.z;
  const double diff = std::sqrt(dw * dw + dx * dx + dy * dy + dz * dz);
  const double sum = std::sqrt(sw * sw + sx * sx + sy * sy + sz * sz);
  return rad2deg(4.0 * std::atan2(diff, sum));
}

Pose frameToPose(const Frame& f) {
  Pose p;
  p.x = f.x / 1000.0;
  p.y = f.y / 1000.0;
  p.z = f.z / 1000.0;
  p.q = abcToQuaternion(f.a, f.b, f.c);
  return p;
}

Frame poseToFrame(const Pose& p) {
  Frame f;
  f.x = p.x * 1000.0;
  f.y = p.y * 1000.0;
  f.z = p.z * 1000.0;
  quaternionToAbc(p.q, f.a, f.b, f.c);
  return f;
}

}  // namespace kuka_bridge
