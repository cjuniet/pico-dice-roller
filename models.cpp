#include "models.hpp"

#include <cmath>

float length(Vec3 a) { return sqrtf(dot(a, a)); }

Vec3 normalize(Vec3 a) { return a * (1.0f / length(a)); }

Vec3 operator*(const Mat3 &m, Vec3 v) {
  return {m.m[0][0] * v.x + m.m[0][1] * v.y + m.m[0][2] * v.z,
          m.m[1][0] * v.x + m.m[1][1] * v.y + m.m[1][2] * v.z,
          m.m[2][0] * v.x + m.m[2][1] * v.y + m.m[2][2] * v.z};
}

Quat operator*(Quat a, Quat b) {
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
          a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
          a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

Quat normalize(Quat q) {
  const float s = 1.0f / sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  return {q.w * s, q.x * s, q.y * s, q.z * s};
}

Quat axis_angle(Vec3 a, float radians) {
  const float s = sinf(radians / 2);
  return {cosf(radians / 2), a.x * s, a.y * s, a.z * s};
}

Mat3 to_matrix(Quat q) {
  const float w = q.w, x = q.x, y = q.y, z = q.z;
  return {{{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},
           {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
           {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}}};
}

Vec3 rotate(Quat q, Vec3 v) { return to_matrix(q) * v; }

Quat from_basis(Vec3 r, Vec3 u, Vec3 n) {
  // Rows of the rotation matrix are r, u, n; convert with Shepperd's method,
  // picking the largest of w, x, y, z to divide by for accuracy.
  const float m00 = r.x, m01 = r.y, m02 = r.z;
  const float m10 = u.x, m11 = u.y, m12 = u.z;
  const float m20 = n.x, m21 = n.y, m22 = n.z;
  const float tr = m00 + m11 + m22;
  Quat q;
  if (tr > 0) {
    const float s = sqrtf(tr + 1) * 2;
    q = {s / 4, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s};
  } else if (m00 > m11 && m00 > m22) {
    const float s = sqrtf(1 + m00 - m11 - m22) * 2;
    q = {(m21 - m12) / s, s / 4, (m01 + m10) / s, (m02 + m20) / s};
  } else if (m11 > m22) {
    const float s = sqrtf(1 + m11 - m00 - m22) * 2;
    q = {(m02 - m20) / s, (m01 + m10) / s, s / 4, (m12 + m21) / s};
  } else {
    const float s = sqrtf(1 + m22 - m00 - m11) * 2;
    q = {(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, s / 4};
  }
  return normalize(q);
}
