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
//
// Differences from the Python version
//   * Two framebuffers: one is sent to the display by DMA while the next
//     frame is drawn into the other.
//   * The roll animation is timed (ROLL_MS) instead of a fixed frame count,
//     so it lasts about as long but runs at a higher frame rate.
//   * The dice count and type are kept in one flash sector (SETTINGS_OFFSET).
//   * Die types other than D6: shapes with numbers, a coin (arrows), Fate dice
//     and rock-paper-scissors (pictograms).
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

using namespace pimoroni;

constexpr int MIN_DICE = 1, MAX_DICE = 6;
constexpr uint32_t HOLD_MS = 700, DEBOUNCE_MS = 30;
constexpr uint32_t ROLL_MS = 1000;  // tumbling time
constexpr uint32_t FACE_MS = 100;   // a tumbling die shows a new face this often
constexpr int LIFT = 6;             // pixels a held die is raised
constexpr uint32_t DIM_MS = 10000;  // idle time before the backlight dims
constexpr int BRIGHT = 204, DIM = 60;  // backlight levels, 0..255 (gamma-corrected by the driver)
constexpr int FADE_STEP = 3;        // backlight steps per 10 ms loop when dimming

constexpr int WIDTH = 240, HEIGHT = 135;
constexpr int FELT_W = 48;  // felt rendered as a strip, tiled across the screen
static_assert(WIDTH % FELT_W == 0, "felt strip must tile the screen");

// ---------------------------------------------------------------------------
// Colours: plain RGB565 values. Framebuffers hold them byte-swapped
// (big-endian), which is the display's byte order.
// ---------------------------------------------------------------------------
constexpr uint16_t rgb(int r, int g, int b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}
constexpr uint16_t swap(uint16_t v) { return __builtin_bswap16(v); }

constexpr uint32_t FELT_TOP = 0x164868;     // (22, 72, 104)
constexpr uint32_t FELT_BOTTOM = 0x082636;  // (8, 38, 54)

constexpr uint16_t SHADOW = rgb(4, 24, 34);
constexpr uint16_t HINT = rgb(160, 205, 182);
constexpr uint16_t HINT_KEY = rgb(60, 130, 100);
constexpr uint16_t TITLE = rgb(244, 238, 220);
constexpr uint16_t GOLD = rgb(255, 196, 70);
constexpr uint16_t CURSOR = rgb(192, 147, 52);
constexpr uint16_t FACE = rgb(247, 244, 233);
constexpr uint16_t FACE_EDGE = rgb(196, 188, 168);
constexpr uint16_t HELD_FACE = rgb(242, 242, 189);
constexpr uint16_t HELD_EDGE = rgb(205, 160, 70);
constexpr uint16_t PIP_ODD = rgb(32, 30, 40);
constexpr uint16_t PIP_EVEN = rgb(196, 32, 44);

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

// Die types. The D6 is a rounded square with pips; the others are flat
// rounded shapes showing their number, or a label per face when `faces` is set
// (face 1 first). `id` identifies the type in flash: never reuse one.
enum Shape : uint8_t { SQUARE, TRIANGLE, DIAMOND, KITE, PENTAGON, HEXAGON, CIRCLE };
struct DieType { uint8_t id; const char *name; int sides; Shape shape; const char *const *faces; };

// Pictograms (below ' ', see STROKES) keep the coin and rock-paper-scissors
// free of words. A Fate die has two faces of each kind, so three are enough.
static const char *const COIN_FACES[] = {"\x01", "\x02"};          // arrow up, arrow down
static const char *const FATE_FACES[] = {"+", "-", ""};
static const char *const RPS_FACES[] = {"\x03", "\x04", "\x05"};  // rock, paper, scissors

static const DieType TYPES[] = {
    {1, "D2", 2, CIRCLE, COIN_FACES}, {2, "D4", 4, TRIANGLE},       {3, "D6", 6, SQUARE},
    {4, "D8", 8, DIAMOND},            {5, "D10", 10, KITE},         {6, "D12", 12, PENTAGON},
    {7, "D20", 20, HEXAGON},          {8, "D100", 100, KITE},       {9, "DF", 3, SQUARE, FATE_FACES},
    {10, "\x03\x04\x05", 3, SQUARE, RPS_FACES},
};
constexpr int NUM_TYPES = sizeof(TYPES) / sizeof(TYPES[0]);
constexpr int D6 = 2;  // default type, index in TYPES

// Polygon outlines in units of half the die size (y down, clockwise), and where
// the number goes: its vertical centre (same units) and height (fraction of size).
constexpr int MAX_VERTS = 16;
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
static uint16_t felt[FELT_W * HEIGHT];
static uint16_t *fb = fb_a;      // being drawn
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

static void set_pen(uint16_t c) { gfx.set_pen(swap(c)); }

// ---------------------------------------------------------------------------
// Buttons: "press" on release (short), "hold" once when held long.
// ---------------------------------------------------------------------------
static uint32_t now_ms() { return to_ms_since_boot(get_absolute_time()); }

struct Event { char name; bool hold; };

struct Key {
  char name;
  uint pin;
  bool down = false, held = false;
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
        return true;
      }
    } else if (down) {
      down = false;
      if (now - down_at >= DEBOUNCE_MS && !held) {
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

// Python's round(): ties to even, which rintf does in the default rounding mode.
static int pyround(float v) { return int(rintf(v)); }

// ---------------------------------------------------------------------------
// Felt: vertical gradient, ordered dither and faint noise, rendered once.
// ---------------------------------------------------------------------------
static void render_felt(uint32_t top, uint32_t bottom, uint32_t seed) {
  static const uint8_t bayer[16] = {0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5};
  const int tr = (top >> 16) & 255, tg = (top >> 8) & 255, tb = top & 255;
  const int br = (bottom >> 16) & 255, bg = (bottom >> 8) & 255, bb = bottom & 255;
  uint32_t s = seed;
  for (int y = 0; y < HEIGHT; y++) {
    // channel values in 1/16ths of an RGB565 step (x489 >> 16 is /134)
    const int r16 = (((tr * (134 - y) + br * y) * 16 * 489) >> 16) >> 3;
    const int g16 = (((tg * (134 - y) + bg * y) * 16 * 489) >> 16) >> 2;
    const int b16 = (((tb * (134 - y) + bb * y) * 16 * 489) >> 16) >> 3;
    for (int x = 0; x < FELT_W; x++) {
      s = s * 1664525u + 1013904223u;
      const int noise = int((s >> 20) & 7) - 3;
      const int t = bayer[((y & 3) << 2) | (x & 3)] + noise;
      int r = (r16 + t) >> 4, g = (g16 + t + noise) >> 4, b = (b16 + t) >> 4;
      r = r < 0 ? 0 : (r > 31 ? 31 : r);
      g = g < 0 ? 0 : (g > 63 ? 63 : g);
      b = b < 0 ? 0 : (b > 31 ? 31 : b);
      felt[y * FELT_W + x] = swap(uint16_t((r << 11) | (g << 5) | b));
    }
  }
}

static void draw_felt() {
  for (int y = 0; y < HEIGHT; y++)
    for (int x = 0; x < WIDTH; x += FELT_W)
      memcpy(&fb[y * WIDTH + x], &felt[y * FELT_W], FELT_W * sizeof(uint16_t));
}

// ---------------------------------------------------------------------------
// Anti-aliasing with cached coverage masks.
// ---------------------------------------------------------------------------
struct MaskPx { int8_t dx, dy; uint8_t a; };  // a: coverage 0..16
using Mask = std::vector<MaskPx>;

static int coverage(float dist, float radius) {
  const int a = pyround((radius + 0.5f - dist) * 16);
  return a < 0 ? 0 : (a > 16 ? 16 : a);
}

// Disc of `radius` centred at (fx, fy) relative to pixel (0, 0)'s corner.
static const Mask &circle_mask(float radius, float fx, float fy) {
  static std::map<int, Mask> cache;
  const int key = pyround(radius * 2) * 4 + (fx > 0 ? 2 : 0) + (fy > 0 ? 1 : 0);
  auto it = cache.find(key);
  if (it != cache.end()) return it->second;
  Mask &m = cache[key];
  const int R = int(radius) + 2;
  for (int py = -R; py <= R; py++)
    for (int px = -R; px <= R; px++) {
      const float dx = px + 0.5f - fx, dy = py + 0.5f - fy;
      const int a = coverage(sqrtf(dx * dx + dy * dy), radius);
      if (a) m.push_back({int8_t(px), int8_t(py), uint8_t(a)});
    }
  return m;
}

// Four r x r corner masks (TL, TR, BL, BR) for a rounded rectangle.
struct Corners { Mask q[4]; };
static const Corners &corner_masks(int r) {
  static std::map<int, Corners> cache;
  auto it = cache.find(r);
  if (it != cache.end()) return it->second;
  Corners &c = cache[r];
  for (int i = 0; i < 4; i++) {
    const bool mirror_x = i & 1, mirror_y = i & 2;
    for (int py = 0; py < r; py++)
      for (int px = 0; px < r; px++) {
        const float dx = px + 0.5f - r, dy = py + 0.5f - r;
        const int a = coverage(sqrtf(dx * dx + dy * dy), float(r));
        if (a) {
          const int mx = mirror_x ? r - 1 - px : px, my = mirror_y ? r - 1 - py : py;
          c.q[i].push_back({int8_t(mx), int8_t(my), uint8_t(a)});
        }
      }
  }
  return c;
}

static void blend_mask(int x0, int y0, const Mask &mask, uint16_t color) {
  const int sr = (color >> 11) & 31, sg = (color >> 5) & 63, sb = color & 31;
  const uint16_t solid = swap(color);
  for (const MaskPx &m : mask) {
    const int x = x0 + m.dx, y = y0 + m.dy;
    if (x < 0 || y < 0 || x >= WIDTH || y >= HEIGHT) continue;
    uint16_t &p = fb[y * WIDTH + x];
    const int a = m.a;
    if (a >= 16) {
      p = solid;
      continue;
    }
    const uint16_t v = swap(p);
    const int r = (sr * a + ((v >> 11) & 31) * (16 - a)) >> 4;
    const int g = (sg * a + ((v >> 5) & 63) * (16 - a)) >> 4;
    const int b = (sb * a + (v & 31) * (16 - a)) >> 4;
    p = swap(uint16_t((r << 11) | (g << 5) | b));
  }
}

// Anti-aliased rounded rectangle: straight edges filled, corners blended.
static void aa_rrect(int x, int y, int w, int h, int r, uint16_t color) {
  set_pen(color);
  gfx.rectangle(Rect(x + r, y, w - 2 * r, h));
  gfx.rectangle(Rect(x, y + r, r, h - 2 * r));
  gfx.rectangle(Rect(x + w - r, y + r, r, h - 2 * r));
  const Corners &c = corner_masks(r);
  blend_mask(x, y, c.q[0], color);
  blend_mask(x + w - r, y, c.q[1], color);
  blend_mask(x, y + h - r, c.q[2], color);
  blend_mask(x + w - r, y + h - r, c.q[3], color);
}

// Anti-aliased disc; centre snapped to the half-pixel grid.
static void aa_circle(float cx, float cy, float radius, uint16_t color) {
  int ix = int(floorf(cx)), iy = int(floorf(cy));
  float fx = rintf((cx - ix) * 2) / 2, fy = rintf((cy - iy) * 2) / 2;
  if (fx == 1) { ix++; fx = 0; }  // keep offsets in {0, 0.5}
  if (fy == 1) { iy++; fy = 0; }
  blend_mask(ix, iy, circle_mask(radius, fx, fy), color);
}

// Distance from p to the segment a-b.
static float seg_dist(float px, float py, float ax, float ay, float bx, float by) {
  const float vx = bx - ax, vy = by - ay, wx = px - ax, wy = py - ay;
  const float len2 = vx * vx + vy * vy;
  float t = len2 > 0 ? (wx * vx + wy * vy) / len2 : 0;
  t = t < 0 ? 0 : (t > 1 ? 1 : t);
  const float dx = wx - t * vx, dy = wy - t * vy;
  return sqrtf(dx * dx + dy * dy);
}

// A rounded convex polygon is the set of points within r of its "core": the
// polygon with every edge moved inwards by r. core_polygon() returns that core
// (in pixels, centred on 0) and the outward edge normals.
struct Core { int n; float x[MAX_VERTS], y[MAX_VERTS], nx[MAX_VERTS], ny[MAX_VERTS], c[MAX_VERTS]; };  // edge i: nx*x + ny*y <= c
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

// Distance from p to the core, or a value above `far` when p is clearly
// farther than that. The nearest point always lies on an edge whose half-plane
// p is outside of, so only those edges are measured.
static float core_dist(const Core &k, float px, float py, float far) {
  float out[MAX_VERTS];
  for (int i = 0; i < k.n; i++) {
    out[i] = k.nx[i] * px + k.ny[i] * py - k.c[i];
    if (out[i] > far) return out[i];  // the distance is at least this
  }
  float d = 1e9f;
  for (int i = 0; i < k.n; i++)
    if (out[i] > 0) {
      const int j = (i + 1) % k.n;
      d = fminf(d, seg_dist(px, py, k.x[i], k.y[i], k.x[j], k.y[j]));
    }
  return d < 1e9f ? d : 0;
}

static int poly_radius(int size) { return size / 9 > 3 ? size / 9 : 3; }

// Mask for large shapes: full rows as spans, partial pixels blended.
struct Span { int8_t dy, dx; uint8_t len; };
struct ShapeMask { std::vector<Span> spans; Mask edge; };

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

static void fill_mask(int x0, int y0, const ShapeMask &m, uint16_t color) {
  const uint16_t solid = swap(color);
  for (const Span &s : m.spans) {
    const int y = y0 + s.dy;
    if (y < 0 || y >= HEIGHT) continue;
    int xa = x0 + s.dx, xb = xa + s.len;
    if (xa < 0) xa = 0;
    if (xb > WIDTH) xb = WIDTH;
    uint16_t *row = fb + y * WIDTH;
    for (int x = xa; x < xb; x++) row[x] = solid;
  }
  blend_mask(x0, y0, m.edge, color);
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
// Text: glyphs of the Hershey "sans" stroke font (in pimoroni-pico), drawn as
// thick round-ended strokes, anti-aliased and cached per character and height.
// ---------------------------------------------------------------------------
constexpr int CAP_TOP = -12, CAP_H = 21;  // capitals and digits span y -12..9 in font units

// Pictograms in the same layout as the Hershey data: x, y pairs, the first one
// a move, PEN_UP lifts the pen. Same units as the font. A filled glyph's first
// path is a closed outline whose inside is solid.
constexpr int8_t PEN_UP = -128;
static const int8_t ARROW_UP_V[] = {0, 9, 0, -12, PEN_UP, PEN_UP, -7, -5, 0, -12, 7, -5};
static const int8_t ARROW_DOWN_V[] = {0, -12, 0, 9, PEN_UP, PEN_UP, -7, 2, 0, 9, 7, 2};
static const int8_t ROCK_V[] = {-10, -2, -7, -8, -1, -10, 4, -8, 9, -5, 11, 2, 8, 8, -1, 9, -8, 8, -11, 3, -10, -2};
static const int8_t PAPER_V[] = {-7, -12, 3, -12, 8, -7, 8, 9, -7, 9, -7, -12,
                                 PEN_UP, PEN_UP, 3, -12, 3, -7, 8, -7,
                                 PEN_UP, PEN_UP, -3, -2, 4, -2, PEN_UP, PEN_UP, -3, 3, 4, 3};
static const int8_t SCISSORS_V[] = {-2, 2, 6, -12, PEN_UP, PEN_UP, 2, 2, -6, -12,
                                    PEN_UP, PEN_UP, -5, 1, -2, 2, -1, 5, -2, 8, -5, 9, -8, 8, -9, 5, -8, 2, -5, 1,
                                    PEN_UP, PEN_UP, 5, 1, 2, 2, 1, 5, 2, 8, 5, 9, 8, 8, 9, 5, 8, 2, 5, 1};
struct Strokes { const int8_t *v; uint32_t n; bool fill; };
#define STROKES_OF(a, fill) {a, sizeof(a) / 2, fill}
static const Strokes STROKES[] = {
    {},
    STROKES_OF(ARROW_UP_V, false),
    STROKES_OF(ARROW_DOWN_V, false),
    STROKES_OF(ROCK_V, true),
    STROKES_OF(PAPER_V, false),
    STROKES_OF(SCISSORS_V, false),
};
#undef STROKES_OF
constexpr int NUM_STROKES = sizeof(STROKES) / sizeof(STROKES[0]);

// width: ink width; ink_mid: ink centre below the top of the capitals (pixels)
struct Glyph { Mask mask; float width, ink_mid; int pad; };
static std::map<int, Glyph> glyph_cache;

// Pictograms have more detail than digits, so thinner strokes.
static float stroke_halfwidth(char c, int height) { return fmaxf(0.9f, height * (c < ' ' ? 0.055f : 0.075f)); }

static const Glyph &glyph(char c, int height) {
  auto &cache = glyph_cache;
  const int key = height * 128 + c;
  auto it = cache.find(key);
  if (it != cache.end()) return it->second;
  if (cache.size() >= 32) cache.clear();
  Glyph &g = cache[key];

  // Strokes as segments in font units.
  std::vector<float> seg;
  const int8_t *pv;
  uint32_t count;
  bool fill = false;
  if (c >= ' ') {
    pv = hershey::futural.chars[c - ' '].vertices;
    count = hershey::futural.chars[c - ' '].vertex_count;
  } else {
    const Strokes &st = STROKES[c < NUM_STROKES ? c : 1];
    pv = st.v;
    count = st.n;
    fill = st.fill;
  }
  const size_t outline_end = [&] {  // segments in the first path
    for (uint32_t i = 0; i < count; i++)
      if (pv[2 * i] == PEN_UP) return size_t(i - 1) * 4;
    return size_t(count - 1) * 4;
  }();
  float x = pv[0], y = pv[1], minx = x, maxx = x, miny = y, maxy = y;
  pv += 2;
  bool pen = true;
  for (uint32_t i = 1; i < count; i++, pv += 2) {
    if (pv[0] == -128 && pv[1] == -128) { pen = false; continue; }
    if (pen) seg.insert(seg.end(), {x, y, float(pv[0]), float(pv[1])});
    x = pv[0];
    y = pv[1];
    minx = fminf(minx, x);
    maxx = fmaxf(maxx, x);
    miny = fminf(miny, y);
    maxy = fmaxf(maxy, y);
    pen = true;
  }

  const float s = float(height) / CAP_H, w = stroke_halfwidth(c, height);
  g.pad = int(ceilf(w)) + 1;
  g.width = (maxx - minx) * s;
  g.ink_mid = ((miny + maxy) / 2 - CAP_TOP) * s;
  const int mw = int(ceilf(g.width)) + 2 * g.pad, mh = height + 2 * g.pad;
  // Coverage stroke by stroke, each over the pixels near it only (no FPU, so
  // measuring every pixel against every stroke is slow).
  std::vector<uint8_t> cov(mw * mh, 0);
  for (size_t i = 0; i < seg.size(); i += 4) {
    // segment in pixels, ink starting at (pad, pad)
    const float ax = (seg[i] - minx) * s + g.pad, ay = (seg[i + 1] - CAP_TOP) * s + g.pad;
    const float bx = (seg[i + 2] - minx) * s + g.pad, by = (seg[i + 3] - CAP_TOP) * s + g.pad;
    const int x0 = std::max(0, int(fminf(ax, bx) - w - 1)), x1 = std::min(mw - 1, int(fmaxf(ax, bx) + w + 1));
    const int y0 = std::max(0, int(fminf(ay, by) - w - 1)), y1 = std::min(mh - 1, int(fmaxf(ay, by) + w + 1));
    for (int py = y0; py <= y1; py++)
      for (int px = x0; px <= x1; px++) {
        const int a = coverage(seg_dist(px + 0.5f, py + 0.5f, ax, ay, bx, by), w);
        uint8_t &c = cov[py * mw + px];
        if (a > c) c = uint8_t(a);
      }
  }
  if (fill)  // inside the first path (even-odd), sampled at pixel centres
    for (int py = 0; py < mh; py++)
      for (int px = 0; px < mw; px++) {
        const float fx = (px + 0.5f - g.pad) / s + minx, fy = (py + 0.5f - g.pad) / s + CAP_TOP;
        bool in = false;
        for (size_t i = 0; i < outline_end && i < seg.size(); i += 4) {
          const float ax = seg[i], ay = seg[i + 1], bx = seg[i + 2], by = seg[i + 3];
          if ((ay > fy) != (by > fy) && fx < ax + (fy - ay) * (bx - ax) / (by - ay)) in = !in;
        }
        if (in) cov[py * mw + px] = 16;
      }
  for (int py = 0; py < mh; py++)
    for (int px = 0; px < mw; px++)
      if (const uint8_t a = cov[py * mw + px]) g.mask.push_back({int8_t(px - g.pad), int8_t(py - g.pad), a});
  return g;
}

// Text centred on (cx, cy). Vertically, the capitals' height is centred, which
// keeps numbers aligned; a single symbol (+, -, pictograms) is better centred on
// its own ink, since it may sit anywhere in that height.
static void aa_text(const char *str, float cx, float cy, int height, uint16_t color, bool symbol = false) {
  const float gap = height * 0.18f + 2 * stroke_halfwidth(*str, height);
  float total = 0;
  for (const char *p = str; *p; p++) total += glyph(*p, height).width + (p[1] ? gap : 0);
  float x = cx - total / 2;
  const int y = pyround(cy - (symbol && *str ? glyph(*str, height).ink_mid : height / 2.0f));
  for (const char *p = str; *p; p++) {
    const Glyph &g = glyph(*p, height);
    blend_mask(pyround(x), y, g.mask, color);
    x += g.width + gap;
  }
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
  if (glyph_cache.size() > 16) glyph_cache.clear();  // room for all of them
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
static void draw_setup(int count, int type) {
  draw_felt();
  hints("type", "roll", "more", "fewer");
  aa_text(TYPES[type].name, WIDTH / 2.0f, 12, 13, TITLE);
  float xs[MAX_DICE];
  const int size = dice_layout(count, xs);
  const DieType &t = TYPES[type];
  for (int i = 0; i < count; i++) draw_any_die(xs[i], DICE_CY, size, type, t.faces ? i % t.sides + 1 : t.sides);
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

  while (true) {
    Event events[8];
    const int n = poll_events(events, 8);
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

    // Brighten as soon as a button goes down; fade out after DIM_MS idle.
    bool active = n > 0;
    for (const Key &k : keys) active |= k.down;
    if (active) last_active = now_ms();
    const int target = now_ms() - last_active >= DIM_MS ? DIM : BRIGHT;
    if (backlight != target) {
      backlight = target > backlight ? target : (backlight - FADE_STEP > target ? backlight - FADE_STEP : target);
      st7789.set_backlight(uint8_t(backlight));
    }
    sleep_ms(10);
  }
}
