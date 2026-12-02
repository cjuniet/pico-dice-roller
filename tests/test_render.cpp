#include "../render3d.hpp"
#include "check.hpp"

#include <cstdlib>

static uint16_t buffer[WIDTH * HEIGHT];
uint16_t *fb = buffer;

static const uint16_t BG = rgb(10, 40, 60);

static void clear() {
  for (uint16_t &p : buffer) p = swap(BG);
}
static int r8(uint16_t c) { return ((c >> 11) & 31) * 255 / 31; }
static int g8(uint16_t c) { return ((c >> 5) & 63) * 255 / 63; }
static int b8(uint16_t c) { return (c & 31) * 255 / 31; }
static uint16_t px(int x, int y) { return swap(buffer[y * WIDTH + x]); }
static bool near(uint16_t a, uint16_t b, int tol) {
  return std::abs(r8(a) - r8(b)) <= tol && std::abs(g8(a) - g8(b)) <= tol && std::abs(b8(a) - b8(b)) <= tol;
}

static DieView at_rest(Solid s, int value, const LabelSet *labels) {
  const Model &m = model(s);
  return {s, rest_orientation(*face_with_value(m, value)), 120, 67, 80, false, labels};
}

static void test_face_and_background() {
  clear();
  draw_die3d(at_rest(Solid::Cube, 1, nullptr));
  CHECK(near(px(120 + 12, 67 - 12), FACE, 24));  // on the front face, away from the centre
  CHECK(px(5, 5) == BG);                          // far outside
}

static void test_silhouette_blended() {
  clear();
  draw_die3d(at_rest(Solid::Icosa, 20, nullptr));
  // Along the row through the centre, going left from the die into the felt,
  // at least one pixel is neither the background nor a shade of the face.
  bool blended = false;
  for (int x = 120; x > 60; x--) {
    const uint16_t c = px(x, 67);
    if (c != BG && r8(c) < r8(FACE) - 60 && r8(c) > r8(BG) + 20) blended = true;
    if (c == BG) break;
  }
  CHECK(blended);
}

static void test_label_ink() {
  static LabelSet labels;
  build_labels(labels, TYPES[6]);  // D20
  clear();
  draw_die3d(at_rest(Solid::Icosa, 20, &labels));
  int red = 0;  // the highest face's number is red (PIP_EVEN)
  for (int y = 55; y < 80; y++)
    for (int x = 105; x < 135; x++)
      if (near(px(x, y), PIP_EVEN, 40)) red++;
  CHECK(red > 20);
}

static void test_cursor_ring() {
  clear();
  const DieView v = at_rest(Solid::Cube, 1, nullptr);
  draw_cursor3d(v);
  draw_die3d(v);
  float xs[16], ys[16];
  const int n = silhouette(v, xs, ys);
  CHECK(n >= 4 && n <= 16);
  float left = 1e9f;
  for (int i = 0; i < n; i++) left = std::min(left, xs[i]);
  CHECK(near(px(int(left) - 2, 67), CURSOR, 24));  // 2 px outside the die's left edge
}

int main() {
  test_face_and_background();
  test_silhouette_blended();
  test_label_ink();
  test_cursor_ring();
  return check_result();
}
