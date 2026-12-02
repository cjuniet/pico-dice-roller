#include "../models.hpp"
#include "check.hpp"

static const float PI = 3.14159265358979f;

static void check_vec(Vec3 a, Vec3 b, float eps) {
  CHECK_NEAR(a.x, b.x, eps);
  CHECK_NEAR(a.y, b.y, eps);
  CHECK_NEAR(a.z, b.z, eps);
}

static void test_axis_angle_quarter_turn() {
  check_vec(rotate(axis_angle({0, 0, 1}, PI / 2), {1, 0, 0}), {0, 1, 0}, 1e-6f);
}

static void test_matrix_matches_rotate() {
  const Quat q = normalize(Quat{0.3f, -0.5f, 0.7f, 0.4f});
  const Vec3 v{0.2f, -1, 3};
  check_vec(to_matrix(q) * v, rotate(q, v), 1e-5f);
}

static void test_product_order() {
  const Quat a = axis_angle(normalize(Vec3{1, 2, 3}), 0.7f);
  const Quat b = axis_angle(normalize(Vec3{-2, 0.5f, 1}), 2.1f);
  const Vec3 v{0.3f, 1.5f, -0.8f};
  check_vec(rotate(a * b, v), rotate(a, rotate(b, v)), 1e-5f);
}

static void check_basis(Vec3 r, Vec3 u, Vec3 n) {
  const Quat q = from_basis(r, u, n);
  check_vec(rotate(q, r), {1, 0, 0}, 1e-5f);
  check_vec(rotate(q, u), {0, 1, 0}, 1e-5f);
  check_vec(rotate(q, n), {0, 0, 1}, 1e-5f);
}

static void test_from_basis() {
  check_basis(normalize(Vec3{1, 1, 0}), normalize(Vec3{-1, 1, 0}), {0, 0, 1});
  const Vec3 n = normalize(Vec3{1, 2, 3});
  const Vec3 u = normalize(cross(n, {1, 0, 0}));
  check_basis(cross(u, n), u, n);
}


// --- Die models ---------------------------------------------------------------
#include <set>
#include <utility>

static const Solid SOLIDS[] = {Solid::Coin, Solid::Tetra, Solid::Cube, Solid::Octa,
                               Solid::Trapezo, Solid::Dodeca, Solid::Icosa};
static const int LABELLED[] = {2, 4, 6, 8, 10, 12, 20};  // faces with values, per solid

static void test_closed_convex() {
  for (Solid s : SOLIDS) {
    const Model &m = model(s);
    std::set<std::pair<int, int>> edges;
    for (int f = 0; f < m.nfaces; f++)
      for (int i = 0; i < m.faces[f].n; i++) {
        int a = m.faces[f].v[i], b = m.faces[f].v[(i + 1) % m.faces[f].n];
        edges.insert({a < b ? a : b, a < b ? b : a});
      }
    CHECK(m.nverts - int(edges.size()) + m.nfaces == 2);
    for (int f = 0; f < m.nfaces; f++)
      for (int v = 0; v < m.nverts; v++)
        CHECK(dot(m.verts[v] - m.faces[f].centre, m.faces[f].normal) <= 1e-5f);
  }
}

static void test_outward_normals() {
  for (Solid s : SOLIDS) {
    const Model &m = model(s);
    for (int f = 0; f < m.nfaces; f++) {
      CHECK(dot(m.faces[f].normal, m.faces[f].centre) > 0);
      CHECK_NEAR(length(m.faces[f].normal), 1, 1e-5);
    }
  }
}

static void test_label_up() {
  for (Solid s : SOLIDS) {
    const Model &m = model(s);
    for (int f = 0; f < m.nfaces; f++) {
      CHECK_NEAR(length(m.faces[f].up), 1, 1e-5);
      CHECK_NEAR(dot(m.faces[f].up, m.faces[f].normal), 0, 1e-5);
    }
  }
}

static void test_values() {
  for (int i = 0; i < 7; i++) {
    const Model &m = model(SOLIDS[i]);
    int count[21] = {}, unlabelled = 0;
    for (int f = 0; f < m.nfaces; f++) {
      const int v = m.faces[f].value;
      CHECK(v >= 0 && v <= LABELLED[i]);
      if (v == 0) unlabelled++;
      else count[v]++;
    }
    for (int v = 1; v <= LABELLED[i]; v++) CHECK(count[v] == 1);
    CHECK(unlabelled == (SOLIDS[i] == Solid::Coin ? 16 : 0));
  }
}

static void test_opposites() {
  for (int i = 2; i < 7; i++) {  // Cube, Octa, Trapezo, Dodeca, Icosa
    const Model &m = model(SOLIDS[i]);
    for (int f = 0; f < m.nfaces; f++) {
      int opposite = -1;
      for (int g = 0; g < m.nfaces; g++)
        if (dot(m.faces[f].normal, m.faces[g].normal) < -0.9999f) opposite = g;
      CHECK(opposite >= 0);
      if (opposite >= 0) CHECK(m.faces[f].value + m.faces[opposite].value == LABELLED[i] + 1);
    }
  }
}

// --- Resting orientation and tumble -------------------------------------------
static void test_rest_faces_viewer() {
  for (Solid s : SOLIDS) {
    const Model &m = model(s);
    for (int f = 0; f < m.nfaces; f++) {
      if (!m.faces[f].value) continue;
      const Quat q = rest_orientation(m.faces[f]);
      check_vec(rotate(q, m.faces[f].normal), {0, 0, 1}, 1e-5f);
      check_vec(rotate(q, m.faces[f].up), {0, 1, 0}, 1e-5f);
    }
  }
}

static void test_tumble_ends_at_rest() {
  const Quat rest = rest_orientation(*face_with_value(model(Solid::Icosa), 17));
  const Tumble t{normalize(Vec3{1, 2, 3}), 3.5f * 2 * PI};
  const Quat q = tumble_at(t, rest, 1);
  const float sign = q.w * rest.w + q.x * rest.x + q.y * rest.y + q.z * rest.z < 0 ? -1.f : 1.f;
  CHECK_NEAR(q.w * sign, rest.w, 1e-6);
  CHECK_NEAR(q.x * sign, rest.x, 1e-6);
  CHECK_NEAR(q.y * sign, rest.y, 1e-6);
  CHECK_NEAR(q.z * sign, rest.z, 1e-6);
}

static void test_tumble_continuous() {
  const Quat rest = rest_orientation(*face_with_value(model(Solid::Cube), 3));
  const Tumble t{normalize(Vec3{-1, 0.5f, 2}), 4.5f * 2 * PI};
  Quat prev = tumble_at(t, rest, 0);
  float worst = 0;
  for (int i = 1; i <= 2000; i++) {
    const Quat q = tumble_at(t, rest, i / 2000.0f);
    const float d = fabsf(q.w * prev.w + q.x * prev.x + q.y * prev.y + q.z * prev.z);
    worst = fmaxf(worst, 2 * acosf(fminf(1, d)));  // angle between orientations
    prev = q;
  }
  CHECK(worst < 0.05f);
}

// --- Label fit -----------------------------------------------------------------
static void check_rect_inside(const Model &m, const Face &f, float hw, float hh) {
  const Vec3 right = cross(f.up, f.normal);
  for (int c = 0; c < 4; c++) {
    const Vec3 p = f.centre + right * (c & 1 ? hw : -hw) + f.up * (c & 2 ? hh : -hh);
    for (int i = 0; i < f.n; i++) {  // inside every edge, seen in the face plane
      const Vec3 a = m.verts[f.v[i]], b = m.verts[f.v[(i + 1) % f.n]];
      const Vec3 inward = cross(f.normal, b - a);  // vertices are counter-clockwise from outside
      CHECK(dot(p - a, inward) >= -1e-5f);
    }
  }
}

static void test_label_fit_inside() {
  const float sizes[][2] = {{0.9f, 0.3f}, {0.5f, 0.4f}, {0.05f, 0.05f}};
  for (Solid s : SOLIDS) {
    const Model &m = model(s);
    for (int f = 0; f < m.nfaces; f++) {
      if (!m.faces[f].value) continue;
      for (const auto &hs : sizes) {
        const float k = fit_scale(m, m.faces[f], hs[0], hs[1]);
        CHECK(k > 0 && k <= 1);
        check_rect_inside(m, m.faces[f], hs[0] * k, hs[1] * k);
      }
    }
  }
  CHECK(fit_scale(model(Solid::Cube), model(Solid::Cube).faces[0], 0.05f, 0.05f) == 1);  // small: unchanged
}

int main() {
  test_axis_angle_quarter_turn();
  test_matrix_matches_rotate();
  test_product_order();
  test_from_basis();
  test_closed_convex();
  test_outward_normals();
  test_label_up();
  test_values();
  test_opposites();
  test_rest_faces_viewer();
  test_tumble_ends_at_rest();
  test_tumble_continuous();
  test_label_fit_inside();
  return check_result();
}
