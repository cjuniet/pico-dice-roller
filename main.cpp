// dice - dice roller (D2 to D100, Fate, rock-paper-scissors) for Raspberry Pi
// Pico + Pimoroni Pico Display.
// C++ port of dice/dice.py: same screens, controls and look.
//
//     A  +--------------+  X
//        |              |
//     B  +--------------+  Y
//
// SETUP:  X / Y more / fewer dice (1..6), A next die type (hold: previous), B roll.
// ROLL:   X / Y next / previous die, A hold / release, B reroll,
//         hold A new hand, hold B back to SETUP.
// A long press on a button with no hold action counts as a normal press.
// The backlight dims after DIM_MS without a press; any press brightens it.
// After SLEEP_MS the screen goes off (stand-by); a press only wakes it.
//
// Differences from the Python version
//   * Two framebuffers: one is sent to the display by DMA while the next
//     frame is drawn into the other.
//   * The roll animation is timed (ROLL_MS) instead of a fixed frame count,
//     so it lasts about as long but runs at a higher frame rate.
//   * The dice count and type are kept in one flash sector (SETTINGS_OFFSET).
//   * Die types other than D6: shapes with numbers, Fate dice, and a coin and
//     rock-paper-scissors showing hand emoji.
//
// USB serial commands (debugging): a/b/x/y press, A/B/X/Y hold,
// c dumps the screen (raw big-endian RGB565, base64, between BEGIN cap / END),
// r restarts. Opening the port at 1200 baud reboots into BOOTSEL (Pico SDK).

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <vector>

#include "hardware/dma.h"
#include "hardware/flash.h"
#include "hardware/spi.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "pico/rand.h"
#include "pico/stdlib.h"

#include "drivers/rgbled/rgbled.hpp"
#include "libraries/pico_display/pico_display.hpp"
#include "drivers/st7789/st7789.hpp"
#include "libraries/pico_graphics/pico_graphics.hpp"

#include "dice.hpp"
#include "gfx.hpp"
#include "glyphs.hpp"
#include "render3d.hpp"

using namespace pimoroni;

constexpr int MIN_DICE = 1, MAX_DICE = 6;
constexpr uint32_t HOLD_MS = 700, DEBOUNCE_MS = 30;
constexpr uint32_t ROLL_MS = 1000;  // tumbling time
constexpr uint32_t FACE_MS = 100;   // a tumbling die shows a new face this often
constexpr int LIFT = 6;             // pixels a held die is raised
constexpr uint32_t DIM_MS = 60000;  // idle time before the backlight dims
constexpr uint32_t SLEEP_MS = 5 * 60000;  // idle time before stand-by (backlight off, panel asleep)
constexpr int BRIGHT = 204, DIM = 60;  // backlight levels, 0..255 (gamma-corrected by the driver)
constexpr int FADE_STEP = 3;        // backlight steps per 10 ms loop when dimming

// Pip positions on a 3x3 grid (column, row) for each face value.
struct Cell { int8_t col, row; };
static const Cell PIPS[7][6] = {
    {},
    {{1, 1}},
    {{0, 0}, {2, 2}},
    {{0, 0}, {1, 1}, {2, 2}},
    {{0, 0}, {2, 0}, {0, 2}, {2, 2}},
    {{0, 0}, {2, 0}, {1, 1}, {0, 2}, {2, 2}},
    {{0, 0}, {2, 0}, {0, 1}, {2, 1}, {0, 2}, {2, 2}},
};

// Polygon outlines in units of half the die size (y down, clockwise), and where
// the number goes: its vertical centre (same units) and height (fraction of size).
struct ShapeDef { int n; float v[MAX_VERTS][2]; float text_y, text_h; };
static const ShapeDef SHAPES[] = {
    {0, {}, 0, 0.5f},  // SQUARE: outline drawn by draw_die; text size for labelled faces
    {3, {{0, -0.95f}, {1.08f, 0.82f}, {-1.08f, 0.82f}}, 0.24f, 0.28f},     // TRIANGLE
    {4, {{0, -1.08f}, {1.08f, 0}, {0, 1.08f}, {-1.08f, 0}}, 0, 0.31f},      // DIAMOND
    {4, {{0, -1.05f}, {0.95f, 0.3f}, {0, 1.0f}, {-0.95f, 0.3f}}, 0.1f, 0.27f},  // KITE
    {5, {{0, -0.95f}, {0.9986f, -0.2245f}, {0.6172f, 0.9495f}, {-0.6172f, 0.9495f}, {-0.9986f, -0.2245f}},
     0.05f, 0.33f},  // PENTAGON
    {6, {{0, -1.05f}, {0.9093f, -0.525f}, {0.9093f, 0.525f}, {0, 1.05f}, {-0.9093f, 0.525f}, {-0.9093f, -0.525f}},
     0, 0.32f},  // HEXAGON
    {16, {{0, -1.0f}, {0.3827f, -0.9239f}, {0.7071f, -0.7071f}, {0.9239f, -0.3827f}, {1.0f, 0}, {0.9239f, 0.3827f}, {0.7071f, 0.7071f}, {0.3827f, 0.9239f}, {0, 1.0f}, {-0.3827f, 0.9239f}, {-0.7071f, 0.7071f}, {-0.9239f, 0.3827f}, {-1.0f, 0}, {-0.9239f, -0.3827f}, {-0.7071f, -0.7071f}, {-0.3827f, -0.9239f}},
     0, 0.5f},  // CIRCLE (a 16-gon)
};

// ---------------------------------------------------------------------------
// Display: two framebuffers, the front one streamed to the panel by DMA.
// ---------------------------------------------------------------------------
static uint16_t fb_a[WIDTH * HEIGHT], fb_b[WIDTH * HEIGHT];
uint16_t *fb = fb_a;             // being drawn (gfx.hpp)
static uint16_t *front = fb_b;   // on screen (or being sent)

static const SPIPins PINS = get_spi_pins(BG_SPI_FRONT);
static ST7789 st7789(WIDTH, HEIGHT, ROTATE_0, false, PINS);
static PicoGraphics_PenRGB565 gfx(WIDTH, HEIGHT, fb_a);

static int dma_ch = -1;
static bool sending = false;

static void flush_wait() {
  if (!sending) return;
  dma_channel_wait_for_finish_blocking(dma_ch);
  while (spi_is_busy(PINS.spi)) tight_loop_contents();
  gpio_put(PINS.cs, 1);
  sending = false;
}

static void flush_init() {
  dma_ch = dma_claim_unused_channel(true);
  dma_channel_config c = dma_channel_get_default_config(dma_ch);
  channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
  channel_config_set_dreq(&c, spi_get_dreq(PINS.spi, true));
  dma_channel_configure(dma_ch, &c, &spi_get_hw(PINS.spi)->dr, nullptr, 0, false);
}

// Show the frame just drawn, and start drawing the next one in the other buffer.
static void present() {
  flush_wait();
  const uint8_t ramwr = 0x2C;
  gpio_put(PINS.dc, 0);
  gpio_put(PINS.cs, 0);
  spi_write_blocking(PINS.spi, &ramwr, 1);
  gpio_put(PINS.dc, 1);
  dma_channel_transfer_from_buffer_now(dma_ch, fb, sizeof(fb_a));
  sending = true;
  front = fb;
  fb = (fb == fb_a) ? fb_b : fb_a;
  gfx.set_framebuffer(fb);
}

// Panel sleep mode keeps its frame memory, so waking shows the last frame.
// Sleep in/out commands need 5 ms before the next command.
static void panel_sleep(bool on) {
  flush_wait();
  const uint8_t cmd = on ? 0x10 : 0x11;  // SLPIN, SLPOUT
  gpio_put(PINS.dc, 0);
  gpio_put(PINS.cs, 0);
  spi_write_blocking(PINS.spi, &cmd, 1);
  gpio_put(PINS.cs, 1);
  sleep_ms(5);
}

static void set_pen(uint16_t c) { gfx.set_pen(swap(c)); }

// ---------------------------------------------------------------------------
// Buttons: "press" on release (short), "hold" once when held long.
// ---------------------------------------------------------------------------
static uint32_t now_ms() { return to_ms_since_boot(get_absolute_time()); }

struct Event { char name; bool hold; };

struct Key {
  char name;
  uint pin;
  bool down = false, held = false, ignore = false;  // ignore: drop this press's events
  uint32_t down_at = 0;

  void init() {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_IN);
    gpio_pull_up(pin);
  }

  // Returns true and fills ev when there is an event.
  bool poll(uint32_t now, Event &ev) {
    if (!gpio_get(pin)) {
      if (!down) {
        down = true;
        held = false;
        down_at = now;
      } else if (!held && now - down_at >= HOLD_MS) {
        held = true;
        ev = {name, true};
        return !ignore;
      }
    } else if (down) {
      down = false;
      const bool ignored = ignore;
      ignore = false;
      if (now - down_at >= DEBOUNCE_MS && !held && !ignored) {
        ev = {name, false};
        return true;
      }
    }
    return false;
  }
};

static Key keys[] = {{'A', PicoDisplay::A}, {'B', PicoDisplay::B}, {'X', PicoDisplay::X}, {'Y', PicoDisplay::Y}};

// ---------------------------------------------------------------------------
// Settings: one flash sector well past the end of this program. That region
// held the old MicroPython firmware, so its filesystem (at the end of flash)
// is left alone.
// ---------------------------------------------------------------------------
constexpr uint32_t SETTINGS_OFFSET = 256 * 1024;
constexpr uint32_t SETTINGS_MAGIC = 0x45434944;  // "DICE"
extern "C" char __flash_binary_end;

// The first three words are the original layout (count only); the die type was
// appended as its id, so a record without it (erased flash, 0xFF)
// loads as a D6. TYPE_SALT tells it apart from an early layout that stored the
// index into TYPES.
constexpr uint32_t TYPE_SALT = 0x444E494B;  // "KIND"
struct Settings { uint32_t magic, count, check, type, type_check; };

static void load_settings(int &count, int &type) {
  auto *s = reinterpret_cast<const Settings *>(XIP_BASE + SETTINGS_OFFSET);
  count = 2;
  type = D6;
  if (s->magic != SETTINGS_MAGIC || s->check != ~s->count || s->count < MIN_DICE || s->count > MAX_DICE)
    return;
  count = int(s->count);
  if (s->type_check != (~s->type ^ s->count ^ TYPE_SALT)) return;
  for (int i = 0; i < NUM_TYPES; i++)
    if (TYPES[i].id == s->type) type = i;
}

static void save_settings(int count, int type) {
  if (uintptr_t(&__flash_binary_end) - XIP_BASE > SETTINGS_OFFSET) return;  // would overwrite code
  static uint8_t page[FLASH_PAGE_SIZE];
  memset(page, 0xFF, sizeof(page));
  const uint32_t n = uint32_t(count), t = uint32_t(TYPES[type].id);
  Settings s{SETTINGS_MAGIC, n, ~n, t, ~t ^ n ^ TYPE_SALT};
  memcpy(page, &s, sizeof(s));
  flush_wait();
  uint32_t irq = save_and_disable_interrupts();
  flash_range_erase(SETTINGS_OFFSET, FLASH_SECTOR_SIZE);
  flash_range_program(SETTINGS_OFFSET, page, FLASH_PAGE_SIZE);
  restore_interrupts(irq);
}

// ---------------------------------------------------------------------------
// Random numbers (xorshift32, seeded from the hardware entropy source).
// ---------------------------------------------------------------------------
static uint32_t rng_state = 1;
static uint32_t rnd() {
  rng_state ^= rng_state << 13;
  rng_state ^= rng_state >> 17;
  rng_state ^= rng_state << 5;
  return rng_state;
}
static int randint(int a, int b) { return a + int(rnd() % uint32_t(b - a + 1)); }
static float uniform(float a, float b) { return a + (b - a) * float(rnd() >> 8) * (1.0f / 16777216.0f); }

// Core of a die outline from SHAPES (see Core in gfx.hpp).
static Core core_polygon(Shape shape, int size, float r) {
  const ShapeDef &s = SHAPES[shape];
  const float half = size / 2.0f;
  Core k;
  k.n = s.n;
  for (int i = 0; i < s.n; i++) {
    const float *a = s.v[i], *b = s.v[(i + 1) % s.n];
    float nx = b[1] - a[1], ny = a[0] - b[0];  // outward for clockwise (y down) outlines
    const float len = sqrtf(nx * nx + ny * ny);
    nx /= len;
    ny /= len;
    k.nx[i] = nx;
    k.ny[i] = ny;
    k.c[i] = (nx * a[0] + ny * a[1]) * half - r;
  }
  for (int i = 0; i < s.n; i++) {  // vertex i joins edges i-1 and i
    const int j = (i + s.n - 1) % s.n;
    const float det = k.nx[j] * k.ny[i] - k.ny[j] * k.nx[i];
    k.x[i] = (k.c[j] * k.ny[i] - k.ny[j] * k.c[i]) / det;
    k.y[i] = (k.nx[j] * k.c[i] - k.c[j] * k.nx[i]) / det;
  }
  return k;
}

static int poly_radius(int size) { return size / 9 > 3 ? size / 9 : 3; }

// Polygon die outline, grown by `grow` pixels (cursor ring), centred at
// (fx, fy) relative to pixel (0, 0)'s corner. A handful of sizes are in use at
// a time, so the cache is simply emptied when it fills up.
static const ShapeMask &poly_mask(Shape shape, int size, int grow, float fx, float fy) {
  static std::map<int, ShapeMask> cache;
  const int key = ((size * 8 + shape) * 8 + grow) * 4 + (fx > 0 ? 2 : 0) + (fy > 0 ? 1 : 0);
  auto it = cache.find(key);
  if (it != cache.end()) return it->second;
  if (cache.size() >= 16) cache.clear();
  ShapeMask &m = cache[key];
  const int r = poly_radius(size);
  const Core k = core_polygon(shape, size, float(r));
  const int R = int(size * 0.55f) + grow + 2;
  for (int py = -R; py <= R; py++) {
    int run = 0;
    for (int px = -R; px <= R + 1; px++) {
      const float far = r + grow + 1.0f;
      const int a = px > R ? 0 : coverage(core_dist(k, px + 0.5f - fx, py + 0.5f - fy, far), float(r + grow));
      if (a == 16) {
        run++;
        continue;
      }
      if (run) m.spans.push_back({int8_t(py), int8_t(px - run), uint8_t(run)});
      run = 0;
      if (a) m.edge.push_back({int8_t(px), int8_t(py), uint8_t(a)});
    }
  }
  return m;
}

// Anti-aliased rounded polygon centred on (cx, cy); centre snapped to half pixels.
static void aa_poly(float cx, float cy, Shape shape, int size, int grow, uint16_t color) {
  int ix = int(floorf(cx)), iy = int(floorf(cy));
  float fx = rintf((cx - ix) * 2) / 2, fy = rintf((cy - iy) * 2) / 2;
  if (fx == 1) { ix++; fx = 0; }
  if (fy == 1) { iy++; fy = 0; }
  fill_mask(ix, iy, poly_mask(shape, size, grow, fx, fy), color);
}

// ---------------------------------------------------------------------------
// Dice
// ---------------------------------------------------------------------------
static int corner_radius(int size) { return size / 6 > 5 ? size / 6 : 5; }

static uint16_t pip_color(int value) { return value % 2 == 0 ? PIP_EVEN : PIP_ODD; }

// Still die, centred on (cx, cy), fully anti-aliased.
static void draw_face(float cx, float cy, int size, const DieType &t, int value);

static void draw_die(float cx, float cy, int size, const DieType &t, int value, bool held, bool cursor) {
  const int r = corner_radius(size);
  const float half = size / 2.0f;
  const int lift = held ? LIFT : 0;
  const int left = pyround(cx - half), top = pyround(cy - half - lift);
  aa_rrect(left + 2 + lift / 2, top + 4 + lift, size, size, r, SHADOW);
  if (cursor) aa_rrect(left - 4, top - 4, size + 8, size + 10, r + 3, CURSOR);
  aa_rrect(left, top + 2, size, size, r, held ? HELD_EDGE : FACE_EDGE);
  aa_rrect(left, top, size, size, r, held ? HELD_FACE : FACE);
  if (t.faces) return draw_face(left + half, top + half, size, t, value);
  const float pr = rintf(fmaxf(2.5f, size / 11.0f) * 2) / 2;
  const float step = size / 4.0f;
  for (int i = 0; i < value; i++) {
    const Cell &p = PIPS[value][i];
    aa_circle(left + half + (p.col - 1) * step, top + half + (p.row - 1) * step, pr, pip_color(value));
  }
}

// Rotated die for animation frames, drawn with plain (aliased) primitives.
static void draw_tumbling_die(float cx, float cy, int size, const DieType &t, int value, float angle) {
  static std::vector<Point> pts, tmp;
  const float c = cosf(angle), s = sinf(angle);
  const int r = corner_radius(size);
  const float h = size / 2.0f - r;
  static const float quads[4][3] = {{1, 1, 0}, {-1, 1, 90}, {-1, -1, 180}, {1, -1, 270}};
  pts.clear();
  for (const auto &q : quads)
    for (int k = 0; k < 4; k++) {
      const float a = (q[2] + 30 * k) * float(M_PI) / 180;
      const float x = q[0] * h + r * cosf(a), y = q[1] * h + r * sinf(a);
      pts.emplace_back(pyround(cx + x * c - y * s), pyround(cy + x * s + y * c));
    }
  auto offset = [&](int dx, int dy) -> const std::vector<Point> & {
    tmp.clear();
    for (const Point &p : pts) tmp.emplace_back(p.x + dx, p.y + dy);
    return tmp;
  };
  set_pen(SHADOW);
  gfx.polygon(offset(2, 4));  // same offset as draw_die
  set_pen(FACE_EDGE);
  gfx.polygon(offset(0, 2));
  set_pen(FACE);
  gfx.polygon(pts);
  if (t.faces) return draw_face(cx, cy, size, t, value);  // upright, like numbers
  set_pen(pip_color(value));
  const int pr = pyround(size / 11.0f) > 2 ? pyround(size / 11.0f) : 2;
  const float step = size / 4.0f;
  for (int i = 0; i < value; i++) {
    const float dx = (PIPS[value][i].col - 1) * step, dy = (PIPS[value][i].row - 1) * step;
    gfx.circle(Point(pyround(cx + dx * c - dy * s), pyround(cy + dx * s + dy * c)), pr);
  }
}

static int number_height(int size, const DieType &t, int value) {
  return pyround(size * SHAPES[t.shape].text_h * (value >= 100 ? 0.78f : 1.0f));
}

static int label_height(int size, const DieType &t) { return pyround(size * SHAPES[t.shape].text_h); }

// Face label, or number: dark, or red for a number die's highest face.
static void draw_face(float cx, float cy, int size, const DieType &t, int value) {
  const float y = cy + SHAPES[t.shape].text_y * size / 2;
  if (t.faces) return aa_text(t.faces[value - 1], cx, y, label_height(size, t), PIP_ODD, true);
  char buf[4];
  snprintf(buf, sizeof(buf), "%d", value);
  aa_text(buf, cx, y, number_height(size, t, value), value == t.sides ? PIP_EVEN : PIP_ODD);
}

// Build every glyph a roll can show before it starts, so the tumble doesn't stall.
static void prepare_faces(int size, const DieType &t) {
  if (t.shape == SQUARE && !t.faces) return;  // pips
  if (glyph_cache_size() > 16) clear_glyph_cache();  // room for all of them
  if (t.faces) {
    for (int f = 0; f < t.sides; f++)
      for (const char *p = t.faces[f]; *p; p++) glyph(*p, label_height(size, t));
    return;
  }
  const int h = number_height(size, t, 1);
  for (int d = t.sides < 10 ? 1 : 0; d <= std::min(t.sides, 9); d++) glyph(char('0' + d), h);
  if (t.sides >= 100) {
    glyph('1', number_height(size, t, 100));
    glyph('0', number_height(size, t, 100));
  }
}

// Still polygon die, same layers as draw_die.
static void draw_poly_die(float cx, float cy, int size, const DieType &t, int value, bool held, bool cursor) {
  const int lift = held ? LIFT : 0;
  const float top = cy - lift;
  aa_poly(cx + 2 + lift / 2, top + 4 + lift, t.shape, size, 0, SHADOW);
  if (cursor) {  // ring around the face and the edge below it
    aa_poly(cx, top + 2, t.shape, size, 4, CURSOR);
    aa_poly(cx, top, t.shape, size, 4, CURSOR);
  }
  aa_poly(cx, top + 2, t.shape, size, 0, held ? HELD_EDGE : FACE_EDGE);
  aa_poly(cx, top, t.shape, size, 0, held ? HELD_FACE : FACE);
  draw_face(cx, top, size, t, value);
}

// Rotated polygon die for animation frames: aliased outline, upright number.
static void draw_tumbling_poly_die(float cx, float cy, int size, const DieType &t, int value, float angle) {
  static std::vector<Point> pts, tmp;
  const float c = cosf(angle), s = sinf(angle);
  const float r = float(poly_radius(size));
  const Core k = core_polygon(t.shape, size, r);
  pts.clear();
  for (int i = 0; i < k.n; i++) {  // arc of radius r around each core vertex
    const int j = (i + k.n - 1) % k.n;
    const float a0 = atan2f(k.ny[j], k.nx[j]);
    float da = atan2f(k.ny[i], k.nx[i]) - a0;
    if (da < -float(M_PI)) da += 2 * float(M_PI);
    if (da > float(M_PI)) da -= 2 * float(M_PI);
    const int steps = k.n > 6 ? 1 : 4;  // the circle's 16 corners need no arc
    for (int q = 0; q < steps; q++) {
      const float a = steps > 1 ? a0 + da * q / (steps - 1) : a0 + da / 2;
      const float x = k.x[i] + r * cosf(a), y = k.y[i] + r * sinf(a);
      pts.emplace_back(pyround(cx + x * c - y * s), pyround(cy + x * s + y * c));
    }
  }
  auto offset = [&](int dx, int dy) -> const std::vector<Point> & {
    tmp.clear();
    for (const Point &p : pts) tmp.emplace_back(p.x + dx, p.y + dy);
    return tmp;
  };
  set_pen(SHADOW);
  gfx.polygon(offset(2, 4));
  set_pen(FACE_EDGE);
  gfx.polygon(offset(0, 2));
  set_pen(FACE);
  gfx.polygon(pts);
  draw_face(cx, cy, size, t, value);
}

static void draw_any_die(float cx, float cy, int size, int type, int value, bool held = false, bool cursor = false) {
  const DieType &t = TYPES[type];
  if (t.shape == SQUARE) draw_die(cx, cy, size, t, value, held, cursor);
  else draw_poly_die(cx, cy, size, t, value, held, cursor);
}

static void draw_any_tumbling_die(float cx, float cy, int size, int type, int value, float angle) {
  const DieType &t = TYPES[type];
  if (t.shape == SQUARE) draw_tumbling_die(cx, cy, size, t, value, angle);
  else draw_tumbling_poly_die(cx, cy, size, t, value, angle);
}

// ---------------------------------------------------------------------------
// Screens
// ---------------------------------------------------------------------------
static void text_centered(const char *s, int y, uint16_t color) {
  const int w = gfx.measure_text(s, 1);
  set_pen(color);
  gfx.text(s, Point((WIDTH - w) / 2, y), WIDTH, 1);
}

// Small round key badge plus a label in a screen corner.
static void hint(const char *key, const char *label, bool right, bool bottom) {
  const int y = bottom ? HEIGHT - 8 : 7;
  const int bx = right ? WIDTH - 8 : 7;
  const int w = gfx.measure_text(label, 1);
  aa_circle(bx + 0.5f, y + 0.5f, 6, HINT_KEY);
  set_pen(TITLE);
  gfx.text(key, Point(bx - gfx.measure_text(key, 1) / 2 + 1, y - 3), WIDTH, 1);
  set_pen(HINT);
  gfx.text(label, Point(right ? bx - 10 - w : bx + 10, y - 3), WIDTH, 1);
}

static void hints(const char *a, const char *b, const char *x, const char *y) {
  hint("A", a, false, false);
  hint("B", b, false, true);
  hint("X", x, true, false);
  hint("Y", y, true, true);
}

constexpr float DICE_CY = 14 + (HEIGHT - 28) / 2.0f;  // vertical centre of the dice row

// Centres (xs) and size of n dice in a row.
static int dice_layout(int n, float xs[]) {
  const int gap = n == 5 ? 8 : (n == 6 ? 6 : 12);  // tighter gaps when space runs out
  int size = (WIDTH - 16 - (n - 1) * gap) / n;     // 8 px each side for the cursor ring
  if (size > 64) size = 64;
  const int total_w = n * size + (n - 1) * gap;
  const float x0 = (WIDTH - total_w) / 2.0f + size / 2.0f;
  for (int i = 0; i < n; i++) xs[i] = x0 + i * (size + gap);
  return size;
}

// Setup shows the type's name and every die on its highest face, or, for
// labelled faces, the faces in turn.
// Face labels of the current type, rebuilt when the type changes.
static LabelSet labels;
static int labels_type = -1;
static const LabelSet *labels_for(int type) {
  if (labels_type != type) {
    build_labels(labels, TYPES[type]);
    labels_type = type;
  }
  return &labels;
}

// Face shown on setup: the highest face, or for symbol dice their faces in turn.
static int setup_value(const DieType &t, int i) {
  static const int FATE[] = {1, 5, 3};  // +, -, blank
  if (t.label == label_fate) return FATE[i % 3];
  if (t.label == label_rps) return i % 3 + 1;  // fist, hand, victory hand
  if (t.label == label_coin) return i % 2 + 1;  // thumbs up, down
  if (t.label == label_tens) return 1;         // 00
  return t.nfaces;
}

static DieView rest_view(int type, int value, float cx, float cy, int size, bool held) {
  const DieType &t = TYPES[type];
  return {t.solid, rest_orientation(*face_with_value(model(t.solid), value)), cx, cy, float(size), held,
          labels_for(type)};
}

static float floor_y(int size) { return DICE_CY + 0.45f * size; }

// Setup shows the type's name and every die at rest.
static void draw_setup(int count, int type) {
  draw_felt();
  hints("type", "roll", "more", "fewer");
  aa_text(TYPES[type].name, WIDTH / 2.0f, 12, 13, TITLE);
  float xs[MAX_DICE];
  const int size = dice_layout(count, xs);
  labels_for(type);
  for (int i = 0; i < count; i++) draw_shadow(xs[i], floor_y(size), size, 0);
  for (int i = 0; i < count; i++) draw_die3d(rest_view(type, setup_value(TYPES[type], i), xs[i], DICE_CY, size, false));
  present();
}

struct Hand {
  int n = 0, cursor = 0, type = D6;
  int values[MAX_DICE];
  bool held[MAX_DICE];

  void reset(int count, int die_type) {
    n = count;
    type = die_type;
    cursor = 0;
    for (int i = 0; i < n; i++) { values[i] = 1; held[i] = false; }
  }
  bool all_held() const {
    for (int i = 0; i < n; i++) if (!held[i]) return false;
    return true;
  }
};

static void draw_roll(const Hand &h, const char *message = nullptr) {
  draw_felt();
  hints("hold / new", "roll / setup", "next", "prev");
  if (message) text_centered(message, 15, GOLD);
  float xs[MAX_DICE];
  const int size = dice_layout(h.n, xs);
  for (int i = 0; i < h.n; i++) draw_any_die(xs[i], DICE_CY, size, h.type, h.values[i], h.held[i], i == h.cursor);
  present();
}

// Tumble every die that is not held, then show the result.
static void roll(Hand &h) {
  int final_[MAX_DICE], shown[MAX_DICE];
  float spin[MAX_DICE], hops[MAX_DICE], xs[MAX_DICE];
  const int sides = TYPES[h.type].sides;
  for (int i = 0; i < h.n; i++) {
    if (h.held[i]) continue;
    final_[i] = randint(1, sides);
    shown[i] = randint(1, sides);
    // each die gets its own spin direction, amount and bounce rhythm
    spin[i] = (rnd() & 1 ? 1 : -1) * uniform(1.6f, 2.8f) * float(M_PI);
    hops[i] = uniform(1.5f, 2.5f);
  }
  const int size = dice_layout(h.n, xs);
  prepare_faces(size, TYPES[h.type]);

  const uint32_t start = now_ms();
  uint32_t last_face = start, frames = 0, draw_us = 0;
  for (uint32_t now = start; now - start < ROLL_MS; now = now_ms()) {
    const float t = float(now - start) / ROLL_MS;
    const float ease = (1 - t) * (1 - t);
    const bool new_faces = now - last_face >= FACE_MS;
    if (new_faces) last_face = now;
    const uint64_t t0 = time_us_64();
    draw_felt();
    for (int i = 0; i < h.n; i++) {
      if (h.held[i]) {
        draw_any_die(xs[i], DICE_CY, size, h.type, h.values[i], true);
        continue;
      }
      if (t >= 0.7f) shown[i] = final_[i];
      else if (new_faces) shown[i] = randint(1, sides);
      const float bounce = 12 * fabsf(sinf(float(M_PI) * hops[i] * t)) * (1 - t);
      draw_any_tumbling_die(xs[i], DICE_CY - bounce, size, h.type, shown[i], spin[i] * ease);
    }
    draw_us += uint32_t(time_us_64() - t0);
    present();
    frames++;
  }
  printf("roll: %lu frames in %lu ms, drawing %lu us/frame\n", (unsigned long)frames,
         (unsigned long)(now_ms() - start), (unsigned long)(draw_us / (frames ? frames : 1)));

  for (int i = 0; i < h.n; i++)
    if (!h.held[i]) h.values[i] = final_[i];
  draw_roll(h);
}

// ---------------------------------------------------------------------------
// USB debug: simulated buttons and screen capture.
// ---------------------------------------------------------------------------
static void dump_screen() {
  flush_wait();  // `front` is complete once it has been sent
  static const char b64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  const uint8_t *p = reinterpret_cast<const uint8_t *>(front);
  const size_t len = sizeof(fb_a);
  printf("BEGIN cap\n");
  char line[81];
  size_t n = 0;
  for (size_t i = 0; i < len; i += 3) {
    const uint32_t v = (p[i] << 16) | ((i + 1 < len ? p[i + 1] : 0) << 8) | (i + 2 < len ? p[i + 2] : 0);
    line[n++] = b64[(v >> 18) & 63];
    line[n++] = b64[(v >> 12) & 63];
    line[n++] = i + 1 < len ? b64[(v >> 6) & 63] : '=';
    line[n++] = i + 2 < len ? b64[v & 63] : '=';
    if (n == 80 || i + 3 >= len) {
      line[n] = 0;
      puts(line);
      n = 0;
    }
  }
  printf("END\n");
}

static int poll_events(Event out[], int max) {
  int n = 0;
  const uint32_t now = now_ms();
  for (Key &k : keys)
    if (n < max && k.poll(now, out[n])) n++;
  int c;
  while (n < max && (c = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
    if (c == 'c') dump_screen();
    else if (c == 'r') watchdog_reboot(0, 0, 0);
    else if (strchr("abxy", c)) out[n++] = {char(c - 32), false};
    else if (strchr("ABXY", c)) out[n++] = {char(c), true};
  }
  return n;
}

// ---------------------------------------------------------------------------
// Main loop
// ---------------------------------------------------------------------------
int main() {
  stdio_init_all();
  static RGBLED led(PicoDisplay::LED_R, PicoDisplay::LED_G, PicoDisplay::LED_B);
  led.set_rgb(0, 0, 0);  // LED off for good
  for (Key &k : keys) k.init();
  rng_state = get_rand_32() | 1;

  flush_init();
  gfx.set_font("bitmap8");
  render_felt(FELT_TOP, FELT_BOTTOM, 1234);

  int count, type;
  load_settings(count, type);
  int saved_count = count, saved_type = type;
  bool setup = true;
  Hand hand;
  draw_setup(count, type);
  int backlight = BRIGHT;
  st7789.set_backlight(backlight);  // after the first frame, so no garbage shows
  uint32_t last_active = now_ms();
  bool asleep = false;

  while (true) {
    Event events[8];
    int n = poll_events(events, 8);
    bool active = n > 0;
    for (const Key &k : keys) active |= k.down;
    if (asleep && active) {  // wake up; the waking press does nothing else
      panel_sleep(false);
      asleep = false;
      for (Key &k : keys) k.ignore = k.down;
      n = 0;
    }
    for (int e = 0; e < n; e++) {
      const char name = events[e].name;
      const bool hold = events[e].hold;
      // A hold has its own meaning for A on SETUP and for A and B on ROLL;
      // everywhere else it acts as a press, so a slow press is not lost.
      if (setup) {
        if (name == 'X' && count < MAX_DICE) {
          draw_setup(++count, type);
        } else if (name == 'Y' && count > MIN_DICE) {
          draw_setup(--count, type);
        } else if (name == 'A') {
          type = (type + (hold ? NUM_TYPES - 1 : 1)) % NUM_TYPES;
          draw_setup(count, type);
        } else if (name == 'B') {
          if (count != saved_count || type != saved_type) {
            save_settings(count, type);
            saved_count = count;
            saved_type = type;
          }
          setup = false;
          hand.reset(count, type);
          roll(hand);
        }
      } else if (hold && name == 'B') {
        setup = true;
        draw_setup(count, type);
      } else if (hold && name == 'A') {
        for (int i = 0; i < hand.n; i++) hand.held[i] = false;
        hand.cursor = 0;
        roll(hand);
      } else if (name == 'A') {
        hand.held[hand.cursor] = !hand.held[hand.cursor];
        draw_roll(hand);
      } else if (name == 'B') {
        if (hand.all_held()) draw_roll(hand, "All dice held");
        else roll(hand);
      } else if (name == 'X') {
        hand.cursor = (hand.cursor + 1) % hand.n;
        draw_roll(hand);
      } else if (name == 'Y') {
        hand.cursor = (hand.cursor + hand.n - 1) % hand.n;
        draw_roll(hand);
      }
    }

    // Brighten as soon as a button goes down; fade to DIM after DIM_MS idle,
    // then to off after SLEEP_MS, and put the panel to sleep once it is dark.
    if (active) last_active = now_ms();
    const uint32_t idle = now_ms() - last_active;
    const int target = idle >= SLEEP_MS ? 0 : (idle >= DIM_MS ? DIM : BRIGHT);
    if (backlight != target) {
      backlight = target > backlight ? target : (backlight - FADE_STEP > target ? backlight - FADE_STEP : target);
      st7789.set_backlight(uint8_t(backlight));
    }
    if (!asleep && idle >= SLEEP_MS && backlight == 0) {
      panel_sleep(true);
      asleep = true;
    }
    sleep_ms(10);
  }
}
