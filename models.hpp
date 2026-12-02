// 3D maths and die models. No Pico dependency: also built by the host tests.
#pragma once
#include <cstdint>

// World space: x right, y up, z towards the viewer.
struct Vec3 { float x, y, z; };

inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator-(Vec3 a) { return {-a.x, -a.y, -a.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
float length(Vec3 a);
Vec3 normalize(Vec3 a);

struct Mat3 { float m[3][3]; };  // m[row][column]
Vec3 operator*(const Mat3 &m, Vec3 v);

// Unit quaternion: w + xi + yj + zk.
struct Quat { float w, x, y, z; };
Quat operator*(Quat a, Quat b);  // apply b first, then a
Quat normalize(Quat q);
Quat axis_angle(Vec3 unit_axis, float radians);
Mat3 to_matrix(Quat q);
Vec3 rotate(Quat q, Vec3 v);
// Rotation mapping right -> +x, up -> +y, normal -> +z (orthonormal, right-handed).
Quat from_basis(Vec3 right, Vec3 up, Vec3 normal);
