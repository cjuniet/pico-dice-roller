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

int main() {
  test_axis_angle_quarter_turn();
  test_matrix_matches_rotate();
  test_product_order();
  test_from_basis();
  return check_result();
}
