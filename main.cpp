// dice - 6-sided dice roller for Raspberry Pi Pico + Pimoroni Pico Display.
// C++ port of dice/dice.py: same screens, controls and look.
//
//     A  +--------------+  X
//        |              |
//     B  +--------------+  Y
//
// SETUP:  X / Y more / fewer dice (1..6), A or B roll.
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
//   * The dice count is kept in one flash sector (SETTINGS_OFFSET).
//
// USB serial commands (debugging): a/b/x/y press, A/B/X/Y hold,
// c dumps the screen (raw big-endian RGB565, base64, between BEGIN cap / END),
// r restarts. Opening the port at 1200 baud reboots into BOOTSEL (Pico SDK).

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

struct Settings { uint32_t magic, count, check; };

static int load_count() {
  auto *s = reinterpret_cast<const Settings *>(XIP_BASE + SETTINGS_OFFSET);
  if (s->magic == SETTINGS_MAGIC && s->check == ~s->count &&
      s->count >= MIN_DICE && s->count <= MAX_DICE)
    return int(s->count);
  return 2;
}

static void save_count(int n) {
  if (uintptr_t(&__flash_binary_end) - XIP_BASE > SETTINGS_OFFSET) return;  // would overwrite code
  static uint8_t page[FLASH_PAGE_SIZE];
  memset(page, 0xFF, sizeof(page));
  Settings s{SETTINGS_MAGIC, uint32_t(n), ~uint32_t(n)};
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

// ---------------------------------------------------------------------------
// Dice
// ---------------------------------------------------------------------------
static int corner_radius(int size) { return size / 6 > 5 ? size / 6 : 5; }

static uint16_t pip_color(int value) { return value % 2 == 0 ? PIP_EVEN : PIP_ODD; }

// Still die, centred on (cx, cy), fully anti-aliased.
static void draw_die(float cx, float cy, int size, int value, bool held = false, bool cursor = false) {
  const int r = corner_radius(size);
  const float half = size / 2.0f;
  const int lift = held ? LIFT : 0;
  const int left = pyround(cx - half), top = pyround(cy - half - lift);
  aa_rrect(left + 2 + lift / 2, top + 4 + lift, size, size, r, SHADOW);
  if (cursor) aa_rrect(left - 4, top - 4, size + 8, size + 10, r + 3, CURSOR);
  aa_rrect(left, top + 2, size, size, r, held ? HELD_EDGE : FACE_EDGE);
  aa_rrect(left, top, size, size, r, held ? HELD_FACE : FACE);
  const float pr = rintf(fmaxf(2.5f, size / 11.0f) * 2) / 2;
  const float step = size / 4.0f;
  for (int i = 0; i < value; i++) {
    const Cell &p = PIPS[value][i];
    aa_circle(left + half + (p.col - 1) * step, top + half + (p.row - 1) * step, pr, pip_color(value));
  }
}

// Rotated die for animation frames, drawn with plain (aliased) primitives.
static void draw_tumbling_die(float cx, float cy, int size, int value, float angle) {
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
  set_pen(pip_color(value));
  const int pr = pyround(size / 11.0f) > 2 ? pyround(size / 11.0f) : 2;
  const float step = size / 4.0f;
  for (int i = 0; i < value; i++) {
    const float dx = (PIPS[value][i].col - 1) * step, dy = (PIPS[value][i].row - 1) * step;
    gfx.circle(Point(pyround(cx + dx * c - dy * s), pyround(cy + dx * s + dy * c)), pr);
  }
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

static void draw_setup(int count) {
  draw_felt();
  hints("roll", "roll", "more", "fewer");
  float xs[MAX_DICE];
  const int size = dice_layout(count, xs);
  for (int i = 0; i < count; i++) draw_die(xs[i], DICE_CY, size, i + 1);  // dice numbered 1, 2, 3...
  present();
}

struct Hand {
  int n = 0, cursor = 0;
  int values[MAX_DICE];
  bool held[MAX_DICE];

  void reset(int count) {
    n = count;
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
  for (int i = 0; i < h.n; i++) draw_die(xs[i], DICE_CY, size, h.values[i], h.held[i], i == h.cursor);
  present();
}

// Tumble every die that is not held, then show the result.
static void roll(Hand &h) {
  int final_[MAX_DICE], shown[MAX_DICE];
  float spin[MAX_DICE], hops[MAX_DICE], xs[MAX_DICE];
  for (int i = 0; i < h.n; i++) {
    if (h.held[i]) continue;
    final_[i] = randint(1, 6);
    shown[i] = randint(1, 6);
    // each die gets its own spin direction, amount and bounce rhythm
    spin[i] = (rnd() & 1 ? 1 : -1) * uniform(1.6f, 2.8f) * float(M_PI);
    hops[i] = uniform(1.5f, 2.5f);
  }
  const int size = dice_layout(h.n, xs);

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
        draw_die(xs[i], DICE_CY, size, h.values[i], true);
        continue;
      }
      if (t >= 0.7f) shown[i] = final_[i];
      else if (new_faces) shown[i] = randint(1, 6);
      const float bounce = 12 * fabsf(sinf(float(M_PI) * hops[i] * t)) * (1 - t);
      draw_tumbling_die(xs[i], DICE_CY - bounce, size, shown[i], spin[i] * ease);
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

  int count = load_count(), saved = count;
  bool setup = true;
  Hand hand;
  draw_setup(count);
  int backlight = BRIGHT;
  st7789.set_backlight(backlight);  // after the first frame, so no garbage shows
  uint32_t last_active = now_ms();

  while (true) {
    Event events[8];
    const int n = poll_events(events, 8);
    for (int e = 0; e < n; e++) {
      const char name = events[e].name;
      const bool hold = events[e].hold;
      // A hold only has its own meaning for A and B on the ROLL screen;
      // everywhere else it acts as a press, so a slow press is not lost.
      if (setup) {
        if (name == 'X' && count < MAX_DICE) {
          draw_setup(++count);
        } else if (name == 'Y' && count > MIN_DICE) {
          draw_setup(--count);
        } else if (name == 'A' || name == 'B') {
          if (count != saved) {
            save_count(count);
            saved = count;
          }
          setup = false;
          hand.reset(count);
          roll(hand);
        }
      } else if (hold && name == 'B') {
        setup = true;
        draw_setup(count);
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
