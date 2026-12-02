#include "models.hpp"

#include <cmath>
#include <initializer_list>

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

// --- Die models ---------------------------------------------------------------
namespace {

constexpr float PI = 3.14159265358979f;

// Fills normal, centre, up and label_r, and makes the vertex order
// counter-clockwise from outside (keeping the first vertex, which sets `up`).
void finish_face(Model &m, Face &f, bool up_to_edge) {
  Vec3 c{0, 0, 0}, n{0, 0, 0};
  for (int i = 0; i < f.n; i++) c = c + m.verts[f.v[i]];
  c = c * (1.0f / f.n);
  for (int i = 0; i < f.n; i++) {  // Newell's method
    const Vec3 a = m.verts[f.v[i]], b = m.verts[f.v[(i + 1) % f.n]];
    n = n + Vec3{(a.y - b.y) * (a.z + b.z), (a.z - b.z) * (a.x + b.x), (a.x - b.x) * (a.y + b.y)};
  }
  n = normalize(n);
  if (dot(n, c) < 0) {
    for (int i = 1, j = f.n - 1; i < j; i++, j--) {
      const uint8_t t = f.v[i];
      f.v[i] = f.v[j];
      f.v[j] = t;
    }
    n = -n;
  }
  const Vec3 target = up_to_edge ? (m.verts[f.v[0]] + m.verts[f.v[1]]) * 0.5f : m.verts[f.v[0]];
  Vec3 up = target - c;
  up = normalize(up - n * dot(up, n));
  float r = 1e9f;
  for (int i = 0; i < f.n; i++) {
    const Vec3 a = m.verts[f.v[i]], b = m.verts[f.v[(i + 1) % f.n]];
    const Vec3 e = normalize(b - a), d = c - a;
    r = fminf(r, length(d - e * dot(d, e)));
  }
  f.normal = n;
  f.centre = c;
  f.up = up;
  f.label_r = r;
}

void add_face(Model &m, std::initializer_list<int> verts, int value = 0) {
  Face &f = m.faces[m.nfaces++];
  f.n = 0;
  for (int v : verts) f.v[f.n++] = uint8_t(v);
  f.value = uint8_t(value);
}

void scale_to_unit(Model &m) {
  float r = 0;
  for (int i = 0; i < m.nverts; i++) r = fmaxf(r, length(m.verts[i]));
  for (int i = 0; i < m.nverts; i++) m.verts[i] = m.verts[i] * (1 / r);
}

// Values 1..k, with opposite faces summing to k + 1 (centrally symmetric solids).
void number_opposites(Model &m) {
  int next = 1;
  for (int f = 0; f < m.nfaces; f++) m.faces[f].value = 0;
  for (int f = 0; f < m.nfaces; f++) {
    if (m.faces[f].value) continue;
    for (int g = 0; g < m.nfaces; g++)
      if (dot(m.faces[f].normal, m.faces[g].normal) < -0.9999f) {
        m.faces[f].value = uint8_t(next);
        m.faces[g].value = uint8_t(m.nfaces + 1 - next);
        next++;
      }
  }
}

void finish(Model &m, bool up_to_edge = false) {
  scale_to_unit(m);
  for (int f = 0; f < m.nfaces; f++) finish_face(m, m.faces[f], up_to_edge);
}

// Faces of a convex solid whose edges all have the same length: every set of
// vertices pairwise one edge apart (triangles only; used for the icosahedron).
void triangles_by_edge(Model &m, float edge) {
  auto near = [&](int a, int b) { return fabsf(length(m.verts[a] - m.verts[b]) - edge) < 1e-3f; };
  for (int a = 0; a < m.nverts; a++)
    for (int b = a + 1; b < m.nverts; b++)
      for (int c = b + 1; c < m.nverts; c++)
        if (near(a, b) && near(b, c) && near(a, c)) add_face(m, {a, b, c});
}

Model make_coin() {
  Model m{};
  const int N = 16;
  for (int i = 0; i < N; i++) {
    const float a = PI / 2 + 2 * PI * i / N;  // first vertex at the top: label up = +y
    m.verts[i] = {cosf(a), sinf(a), 0.08f};
    m.verts[N + i] = {cosf(a), sinf(a), -0.08f};
  }
  m.nverts = 2 * N;
  Face &top = m.faces[m.nfaces++], &bottom = m.faces[m.nfaces++];
  top.n = bottom.n = N;
  for (int i = 0; i < N; i++) {
    top.v[i] = uint8_t(i);
    bottom.v[i] = uint8_t(N + i);
  }
  top.value = 1;
  bottom.value = 2;
  for (int i = 0; i < N; i++) add_face(m, {i, N + i, N + (i + 1) % N, (i + 1) % N});
  finish(m);
  m.label_scale = 0.6f;
  return m;
}

Model make_tetra() {
  Model m{};
  const Vec3 v[] = {{1, 1, 1}, {1, -1, -1}, {-1, 1, -1}, {-1, -1, 1}};
  for (const Vec3 &p : v) m.verts[m.nverts++] = p;
  add_face(m, {1, 2, 3}, 1);
  add_face(m, {0, 3, 2}, 2);
  add_face(m, {0, 1, 3}, 3);
  add_face(m, {0, 2, 1}, 4);
  finish(m);
  m.label_scale = 0.75f;
  return m;
}

Model make_cube() {
  Model m{};
  for (int i = 0; i < 8; i++) m.verts[m.nverts++] = {i & 1 ? 1.f : -1.f, i & 2 ? 1.f : -1.f, i & 4 ? 1.f : -1.f};
  add_face(m, {4, 5, 7, 6});  // +z
  add_face(m, {0, 2, 3, 1});  // -z
  add_face(m, {1, 3, 7, 5});  // +x
  add_face(m, {0, 4, 6, 2});  // -x
  add_face(m, {2, 6, 7, 3});  // +y
  add_face(m, {0, 1, 5, 4});  // -y
  finish(m, true);
  number_opposites(m);
  m.label_scale = 0.62f;
  return m;
}

Model make_octa() {
  Model m{};
  const Vec3 v[] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
  for (const Vec3 &p : v) m.verts[m.nverts++] = p;
  for (int i = 0; i < 8; i++) add_face(m, {i & 1 ? 1 : 0, i & 2 ? 3 : 2, i & 4 ? 5 : 4});
  finish(m);
  number_opposites(m);
  m.label_scale = 0.8f;
  return m;
}

// Pentagonal trapezohedron: apexes on +-z, a zig-zag ring of ten vertices.
// The ring height z0 = H (1 - cos 36) / (1 + cos 36) makes the kites planar.
Model make_trapezo() {
  Model m{};
  const float H = 1.0f, c36 = cosf(PI / 5), z0 = H * (1 - c36) / (1 + c36);
  m.verts[m.nverts++] = {0, 0, H};   // 0: top apex
  m.verts[m.nverts++] = {0, 0, -H};  // 1: bottom apex
  for (int i = 0; i < 10; i++) {     // 2 + i: ring, even i up, odd i down
    const float a = PI / 2 + PI * i / 5;
    m.verts[m.nverts++] = {cosf(a), sinf(a), i % 2 ? -z0 : z0};
  }
  auto ring = [](int i) { return 2 + (i + 10) % 10; };
  for (int k = 0; k < 5; k++) {
    add_face(m, {0, ring(2 * k), ring(2 * k + 1), ring(2 * k + 2)});      // apex first: label points to it
    add_face(m, {1, ring(2 * k + 1), ring(2 * k + 2), ring(2 * k + 3)});
  }
  finish(m);
  number_opposites(m);
  m.label_scale = 0.65f;
  return m;
}

Model make_icosa() {
  Model m{};
  const float p = (1 + sqrtf(5)) / 2;
  for (int i = 0; i < 4; i++) {
    const float a = i & 1 ? -1.f : 1.f, b = i & 2 ? -p : p;
    m.verts[m.nverts++] = {0, a, b};
    m.verts[m.nverts++] = {a, b, 0};
    m.verts[m.nverts++] = {b, 0, a};
  }
  triangles_by_edge(m, 2);
  finish(m);
  number_opposites(m);
  m.label_scale = 0.75f;
  return m;
}

// Dodecahedron as the dual of the icosahedron: one vertex per icosahedron face
// (its centre), one face per icosahedron vertex (the five faces around it).
Model make_dodeca() {
  const Model ico = make_icosa();
  Model m{};
  for (int f = 0; f < ico.nfaces; f++) m.verts[m.nverts++] = ico.faces[f].centre;
  for (int v = 0; v < ico.nverts; v++) {
    int ring[5], n = 0;
    for (int f = 0; f < ico.nfaces && n < 5; f++)
      for (int i = 0; i < 3; i++)
        if (ico.faces[f].v[i] == v) ring[n++] = f;
    // Order the five centres by angle around the vertex direction.
    const Vec3 axis = normalize(ico.verts[v]);
    const Vec3 ref = normalize(m.verts[ring[0]] - axis * dot(m.verts[ring[0]], axis));
    const Vec3 side = cross(axis, ref);
    float ang[5];
    for (int i = 0; i < 5; i++) {
      const Vec3 d = m.verts[ring[i]];
      ang[i] = atan2f(dot(d, side), dot(d, ref));
    }
    for (int i = 1; i < 5; i++)
      for (int j = i; j > 0 && ang[j] < ang[j - 1]; j--) {
        const float ta = ang[j]; ang[j] = ang[j - 1]; ang[j - 1] = ta;
        const int tr = ring[j]; ring[j] = ring[j - 1]; ring[j - 1] = tr;
      }
    add_face(m, {ring[0], ring[1], ring[2], ring[3], ring[4]});
  }
  finish(m);
  number_opposites(m);
  m.label_scale = 0.8f;
  return m;
}

}  // namespace

const Model &model(Solid s) {
  static const Model models[] = {make_coin(), make_tetra(), make_cube(), make_octa(),
                                 make_trapezo(), make_dodeca(), make_icosa()};
  return models[int(s)];
}

const Face *face_with_value(const Model &m, int value) {
  for (int f = 0; f < m.nfaces; f++)
    if (m.faces[f].value == value) return &m.faces[f];
  return nullptr;
}

Quat rest_orientation(const Face &f) { return from_basis(cross(f.up, f.normal), f.up, f.normal); }

Quat tumble_at(const Tumble &t, Quat rest, float time) {
  const float u = 1 - fminf(1, fmaxf(0, time));
  return axis_angle(t.axis, t.angle * u * u) * rest;
}

float fit_scale(const Model &m, const Face &f, float half_w, float half_h) {
  const Vec3 right = cross(f.up, f.normal);
  float k = 1;
  for (int i = 0; i < f.n; i++) {
    const Vec3 a = m.verts[f.v[i]], b = m.verts[f.v[(i + 1) % f.n]];
    const Vec3 inward = normalize(cross(f.normal, b - a));
    const float room = dot(f.centre - a, inward);  // centre to this edge
    const float reach = fabsf(dot(inward, right)) * half_w + fabsf(dot(inward, f.up)) * half_h;
    if (reach > 0) k = fminf(k, room / reach);
  }
  return k;
}
