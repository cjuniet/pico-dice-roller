#include "../glyphs.hpp"
#include "check.hpp"

#include <cstdlib>
#include <string>

uint16_t *fb = nullptr;  // gfx.cpp draws into this; the label code never does
Band current_band() { return {0, WIDTH, 0, HEIGHT}; }

static const DieType &type_named(const char *name) {
  for (const DieType &t : TYPES)
    if (std::string(t.name) == name) return t;
  return D100_UNITS;  // not reached in these tests
}

static size_t capacity(const LabelSet &s) {
  size_t n = 0;
  for (const LabelBitmap &b : s.by_value)
    for (const auto &level : b.px) n += level.capacity();
  return n;
}

static void test_heights() {
  static LabelSet set;
  build_labels(set, type_named("D20"));
  const LabelBitmap &b = set.by_value[20];
  CHECK(b.h[0] == 48 && b.h[1] == 24 && b.h[2] == 12);
  CHECK(b.w[0] > 0);
  CHECK(std::abs(b.w[1] - (b.w[0] + 1) / 2) <= 1);
  CHECK(std::abs(b.w[2] - (b.w[1] + 1) / 2) <= 1);
  CHECK(b.px[0].size() == size_t(b.w[0]) * b.h[0]);
}

static void test_mip_is_box_average() {
  static LabelSet set;
  build_labels(set, type_named("D20"));
  const LabelBitmap &b = set.by_value[17];
  auto at = [&](int x, int y) { return x < b.w[0] && y < b.h[0] ? int(b.px[0][y * b.w[0] + x]) : 0; };
  for (int y = 0; y < b.h[1]; y++)
    for (int x = 0; x < b.w[1]; x++) {
      const int avg = (at(2 * x, 2 * y) + at(2 * x + 1, 2 * y) + at(2 * x, 2 * y + 1) + at(2 * x + 1, 2 * y + 1) + 2) / 4;
      CHECK(std::abs(int(b.px[1][y * b.w[1] + x]) - avg) <= 1);
    }
}

static bool empty(const LabelBitmap &b) {
  for (uint8_t a : b.px[0])
    if (a) return false;
  return true;
}

static void test_blank_and_symbols() {
  static LabelSet set;
  const DieType &df = type_named("DF");
  build_labels(set, df);
  char buf[8];
  for (int v = 1; v <= df.nfaces; v++) CHECK(empty(set.by_value[v]) == (df.label(v, buf)[0] == 0));
  build_labels(set, type_named("\x03\x04\x05"));
  for (int v = 1; v <= 6; v++) CHECK(!empty(set.by_value[v]));
  build_labels(set, type_named("D2"));
  CHECK(!empty(set.by_value[1]) && !empty(set.by_value[2]));
}

static void test_six_and_nine_dotted() {
  static LabelSet set;
  build_labels(set, type_named("D8"));
  CHECK(set.by_value[6].w[0] > set.by_value[8].w[0]);
  build_labels(set, type_named("D6"));
  for (int v = 1; v <= 6; v++) {
    CHECK(!empty(set.by_value[v]));
    CHECK(set.by_value[v].color == (v % 2 == 0 ? PIP_EVEN : PIP_ODD));
  }
}

static void test_rebuild_does_not_grow() {
  static LabelSet set;
  build_labels(set, type_named("D20"));  // one full cycle sizes every slot
  build_labels(set, type_named("DF"));
  build_labels(set, type_named("D20"));
  const size_t first = capacity(set);
  for (int i = 0; i < 50; i++) {
    build_labels(set, type_named("DF"));
    build_labels(set, type_named("D20"));
  }
  CHECK(capacity(set) == first);
}

int main() {
  test_heights();
  test_mip_is_box_average();
  test_blank_and_symbols();
  test_six_and_nine_dotted();
  test_rebuild_does_not_grow();
  return check_result();
}
