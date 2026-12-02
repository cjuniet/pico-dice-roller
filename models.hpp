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

// --- Die models ---------------------------------------------------------------
// Every model is centred on the origin with circumradius 1. Faces are convex,
// listed counter-clockwise seen from outside.
enum class Solid : uint8_t { Coin, Tetra, Cube, Octa, Trapezo, Dodeca, Icosa };

struct Face {
  uint8_t n;       // vertex count
  uint8_t v[16];   // vertex indices
  Vec3 normal;     // outward unit normal
  Vec3 centre;     // average of the vertices
  Vec3 up;         // unit, in the face plane: the top of the face's label
  float label_r;   // distance from the centre to the nearest edge
  uint8_t value;   // 1..faces with a label; 0 for the coin's rim
};

struct Model {
  uint8_t nverts, nfaces;
  Vec3 verts[32];
  Face faces[20];
  float label_scale;  // label height as a fraction of 2 * label_r
};

const Model &model(Solid s);
const Face *face_with_value(const Model &m, int value);

// --- Resting orientation and tumble -------------------------------------------
// Orientation that shows `f` face-on: normal towards the viewer, label upright.
Quat rest_orientation(const Face &f);

// A roll spins about `axis` by `angle` in total, slowing to a stop at the rest
// orientation: q(t) = rotation(axis, angle * (1 - t)^2) * rest, t in [0, 1].
struct Tumble { Vec3 axis; float angle; };
Quat tumble_at(const Tumble &t, Quat rest, float time);

// Largest k <= 1 such that a label rectangle of half-width half_w (along the
// label's right) and half-height half_h (along its up), scaled by k and centred
// on the face, stays inside the face.
float fit_scale(const Model &m, const Face &f, float half_w, float half_h);
