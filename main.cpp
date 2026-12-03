// dice - 3D dice roller (D2 to D100, Fate, rock-paper-scissors) for the
// Raspberry Pi Pico 2 (RP2350) + Pimoroni Pico Display, or the Pimoroni
// Explorer (RP2350B, DICE_EXPLORER).
// Started as a C++ port of dice/dice.py: same screens and controls.
//
//     A  +--------------+  X        Explorer:  A  +------+  X
//        |              |                      B  |      |  Y
//     B  +--------------+  Y                   C  +------+  Z
//
// Buttons below are named as on the Pico Display. On the Explorer, its B is Y
// and its Y is Z, and there are no long presses: B does the previous type /
// back to SETUP, C a new hand. There, 3 to 6 dice go in two rows.
// SETUP:  X / A more / fewer dice (1..6, D100: 1..3 pairs), B next die type
//         (hold: previous), Y roll.
// ROLL:   X / A next / previous die, B hold / release, Y reroll,
//         hold B back to SETUP, hold Y new hand.
// A long press on a button with no hold action counts as a normal press
// (Pico Display only).
// The backlight dims after DIM_MS without a press; any press brightens it.
// After SLEEP_MS the screen goes off (stand-by); a press only wakes it.
//
// How it is built
//   * Two framebuffers: one is sent to the display by DMA (SPI on the Pico
//     Display, an 8-bit parallel bus clocked by PIO on the Explorer) while
//     the next frame is drawn into the other.
//   * Dice are 3D solids (models.cpp) drawn by a small software renderer
//     (render3d.cpp) with face labels (glyphs.cpp). A roll draws the results
//     first, then each die tumbles and slows to rest on its result face; the
//     animation is timed (ROLL_MS).
//   * A D100 is a pair of dice (tens, units): one hand entry, two dice.
//   * The dice count and type are kept in one flash sector (SETTINGS_OFFSET).
//
// USB serial commands (debugging): a/b/x/y press, A/B/X/Y hold (Explorer:
// a/b/c/x/y/z, A/B/C/X/Y/Z),
// p dumps the screen (raw big-endian RGB565, base64, between BEGIN cap / END),
// f dumps one frame halfway through the next roll,
// r restarts. Opening the port at 1200 baud reboots into BOOTSEL (Pico SDK).

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "hardware/dma.h"
#include "hardware/flash.h"
#include "hardware/pio.h"
#include "hardware/spi.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "pico/flash.h"
#include "pico/multicore.h"
#include "pico/rand.h"
#include "pico/sem.h"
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
#if DICE_EXPLORER
constexpr bool LONG_PRESSES = false;  // every action has its own button
#else
constexpr bool LONG_PRESSES = true;   // four buttons: some actions are long presses
#endif
constexpr uint32_t ROLL_MS = 1000;  // tumbling time
constexpr int LIFT = 6;             // pixels a held die is raised
constexpr int MAX_DIE = WIDTH >= 320 ? 96 : 64;  // largest die (slot size) in pixels
constexpr uint32_t DIM_MS = 60000;  // idle time before the backlight dims
constexpr uint32_t SLEEP_MS = 5 * 60000;  // idle time before stand-by (backlight off, panel asleep)
constexpr int BRIGHT = 204, DIM = 60;  // backlight levels, 0..255 (gamma-corrected by the driver)
constexpr int FADE_STEP = 3;        // backlight steps per 10 ms loop when dimming

// ---------------------------------------------------------------------------
// Display: two framebuffers, the front one streamed to the panel by DMA.
// ---------------------------------------------------------------------------
static uint16_t fb_a[WIDTH * HEIGHT], fb_b[WIDTH * HEIGHT];
uint16_t *fb = fb_a;             // being drawn (gfx.hpp)
static uint16_t *front = fb_b;   // on screen (or being sent)

// The pimoroni-pico driver sets the bus up; frames go out through our own DMA
// channel, so drawing the next frame overlaps sending this one. bus_put()
// sends one byte, bus_drain() waits until the bus has sent it all.
#if DICE_EXPLORER
// Explorer: 8-bit parallel bus, clocked out by a PIO state machine on pio1.
// The driver doesn't get the backlight pin: it would switch the backlight on
// at the end of its set-up, showing whatever the panel memory holds.
static const ParallelPins PINS = {EXPLORER_LCD_CS_PIN, EXPLORER_LCD_RS_PIN, EXPLORER_LCD_WR_PIN,
                                  EXPLORER_LCD_RD_PIN, EXPLORER_LCD_DB0_PIN, PIN_UNUSED};
static ST7789 *make_display() { return new ST7789(WIDTH, HEIGHT, ROTATE_0, PINS); }
static uint bus_sm;

// Backlight PWM, gamma-corrected like the driver's set_backlight(); off until set.
static void backlight_init() {
  const uint slice = pwm_gpio_to_slice_num(EXPLORER_BACKLIGHT_PIN);
  pwm_config cfg = pwm_get_default_config();
  pwm_config_set_wrap(&cfg, 65535);
  pwm_init(slice, &cfg, true);
  pwm_set_gpio_level(EXPLORER_BACKLIGHT_PIN, 0);
  gpio_set_function(EXPLORER_BACKLIGHT_PIN, GPIO_FUNC_PWM);
}
static void set_backlight(uint8_t level) {
  pwm_set_gpio_level(EXPLORER_BACKLIGHT_PIN, uint16_t(powf(level / 255.0f, 2.8f) * 65535.0f + 0.5f));
}

// The driver keeps its state machine private; it is the only one it claims on pio1.
static void bus_init() {
  int sm = 0;
  while (sm < 4 && !pio_sm_is_claimed(pio1, sm)) sm++;
  hard_assert(sm < 4);
  bus_sm = uint(sm);
}
static volatile void *bus_fifo() { return &pio1->txf[bus_sm]; }
static uint bus_dreq() { return pio_get_dreq(pio1, bus_sm, true); }
static void bus_put(uint8_t b) { pio_sm_put_blocking(pio1, bus_sm, uint32_t(b) << 24); }  // shifts out MSB first
// The FIFO can be empty while the last byte is still being clocked out; the
// state machine stalls only once it has finished. The stall flag is set on
// every cycle it waits, so clear it only once the FIFO is empty: before that,
// a stall from just before the last write landed would end the wait early.
static void bus_drain() {
  const uint32_t stall = 1u << (PIO_FDEBUG_TXSTALL_LSB + bus_sm);
  while (!pio_sm_is_tx_fifo_empty(pio1, bus_sm)) tight_loop_contents();
  pio1->fdebug = stall;  // write 1 to clear; set again while it waits for data
  while (!(pio1->fdebug & stall)) tight_loop_contents();
}
#else
// Pico Display: SPI.
static const SPIPins PINS = get_spi_pins(BG_SPI_FRONT);
static ST7789 *make_display() { return new ST7789(WIDTH, HEIGHT, ROTATE_0, false, PINS); }
static ST7789 *st7789;
static void backlight_init() {}  // the driver has it, dark until set
static void panel_wait_settled() {}
static void set_backlight(uint8_t level) { st7789->set_backlight(level); }

static void bus_init() {}
static volatile void *bus_fifo() { return &spi_get_hw(PINS.spi)->dr; }
static uint bus_dreq() { return spi_get_dreq(PINS.spi, true); }
static void bus_put(uint8_t b) { spi_write_blocking(PINS.spi, &b, 1); }
static void bus_drain() {
  while (spi_is_busy(PINS.spi)) tight_loop_contents();
}
#endif
static PicoGraphics_PenRGB565 gfx(WIDTH, HEIGHT, fb_a);

// ---------------------------------------------------------------------------
// Second core: rolling frames are drawn in two bands of rows, the top one by
// core 0 and the bottom one by core 1. Every pixel belongs to one band, and
// each core draws everything in the same order, so the frame is exactly the
// one a single core would draw. Core 1 waits for a job and signals when it
// is done with two semaphores: the inter-core FIFO is not free, as the
// multicore lockout that flash_safe_execute() relies on drains it.
// ---------------------------------------------------------------------------
static Band bands[2] = {{0, HEIGHT}, {0, HEIGHT}};
Band current_band() { return bands[get_core_num()]; }

using Job = void (*)(const void *);
static Job job;
static const void *job_arg;
static semaphore_t job_ready, job_done;  // their spin locks also order memory

static void core1_main() {
  multicore_lockout_victim_init();  // lets flash_safe_execute() pause this core
  for (;;) {
    sem_acquire_blocking(&job_ready);
    job(job_arg);
    sem_release(&job_done);
  }
}

static void core1_start() {
  sem_init(&job_ready, 0, 1);
  sem_init(&job_done, 0, 1);
  multicore_launch_core1(core1_main);
}

// Draws one frame with both cores: rows above `split` here, the rest on core 1.
static void draw_split(Job fn, const void *arg, int split) {
  job = fn;
  job_arg = arg;
  bands[0] = {0, split};
  bands[1] = {split, HEIGHT};
  sem_release(&job_ready);
  fn(arg);
  sem_acquire_blocking(&job_done);
  bands[0] = {0, HEIGHT};
}

static int dma_ch = -1;
static bool sending = false;

static void flush_wait() {
  if (!sending) return;
  dma_channel_wait_for_finish_blocking(dma_ch);
  bus_drain();
  gpio_put(PINS.cs, 1);
  sending = false;
}

// Sends a command byte; the bus is left selected, in data mode.
static void command(uint8_t cmd) {
  gpio_put(PINS.dc, 0);
  gpio_put(PINS.cs, 0);
  bus_put(cmd);
  bus_drain();
  gpio_put(PINS.dc, 1);
}

#if DICE_EXPLORER
// A command with its parameters, then the bus is released.
static void command(uint8_t cmd, const char *data, size_t len) {
  command(cmd);
  for (size_t i = 0; i < len; i++) bus_put(uint8_t(data[i]));
  bus_drain();
  gpio_put(PINS.cs, 1);
}

// Just after the panel is switched on, it shows noise for a moment even once
// its memory holds a frame; the backlight waits until then. Measured: on at
// about 150 ms after DISPON flashed, 3 s didn't; the datasheet gives no figure.
constexpr uint32_t PANEL_SETTLE_MS = 500;
static absolute_time_t panel_settled_at;
static void panel_wait_settled() { sleep_until(panel_settled_at); }

// The driver's own set-up can lose commands on the parallel bus: it raises DC
// as soon as the PIO FIFO is empty, possibly before the command byte has been
// clocked out, so the panel can take it as data. After a reset the panel keeps
// the settings of an earlier boot, but from power-on it can stay in its
// defaults (portrait, wrong window: a shifted, garbled picture). So the same
// 320x240 set-up is sent again through command(), which waits for each byte.
static void panel_init() {
  command(0x01, nullptr, 0);  // SWRESET
  sleep_ms(150);
  command(0x35, nullptr, 0);  // TEON
  command(0x3A, "\x05", 1);  // COLMOD: 16 bits per pixel
  command(0xB2, "\x0c\x0c\x00\x33\x33", 5);  // PORCTRL
  command(0xC0, "\x2c", 1);  // LCMCTRL
  command(0xC2, "\x01", 1);  // VDVVRHEN
  command(0xC3, "\x12", 1);  // VRHS
  command(0xC4, "\x20", 1);  // VDVS
  command(0xD0, "\xa4\xa1", 2);  // PWCTRL1
  command(0xC6, "\x0f", 1);  // FRCTRL2
  command(0xB0, "\x00\xc0", 2);  // RAMCTRL
  command(0xB7, "\x35", 1);  // GCTRL
  command(0xBB, "\x1f", 1);  // VCOMS
  command(0xE0, "\xD0\x08\x11\x08\x0C\x15\x39\x33\x50\x36\x13\x14\x29\x2D", 14);  // GMCTRP1
  command(0xE1, "\xD0\x08\x10\x08\x06\x06\x39\x44\x51\x0B\x16\x14\x2F\x31", 14);  // GMCTRN1
  command(0x21, nullptr, 0);  // INVON
  command(0x11, nullptr, 0);  // SLPOUT
  command(0x29, nullptr, 0);  // DISPON
  panel_settled_at = make_timeout_time_ms(PANEL_SETTLE_MS);
  sleep_ms(100);
  command(0x2A, "\x00\x00\x01\x3f", 4);  // CASET 0..319
  command(0x2B, "\x00\x00\x00\xef", 4);  // RASET 0..239
  command(0x36, "\x70", 1);  // MADCTL: COL_ORDER | SWAP_XY | SCAN_ORDER
}
#endif

// The driver is created here rather than at static init, so that on the
// Explorer our set-up follows its own.
static void display_init() {
  backlight_init();
#if DICE_EXPLORER
  make_display();  // sets up pins, PIO and the panel; not used afterwards
#else
  st7789 = make_display();
#endif
  bus_init();
#if DICE_EXPLORER
  panel_init();
#endif
  dma_ch = dma_claim_unused_channel(true);
  dma_channel_config c = dma_channel_get_default_config(dma_ch);
  channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
  channel_config_set_dreq(&c, bus_dreq());
  dma_channel_configure(dma_ch, &c, bus_fifo(), nullptr, 0, false);
}

// Show the frame just drawn, and start drawing the next one in the other buffer.
static void present() {
  flush_wait();
  command(0x2C);  // RAMWR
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
  command(on ? 0x10 : 0x11);  // SLPIN, SLPOUT
  gpio_put(PINS.cs, 1);
  sleep_ms(5);
}

static void set_pen(uint16_t c) { gfx.set_pen(swap(c)); }

// ---------------------------------------------------------------------------
// Buttons: "press" on release (short), "hold" once when held long.
// ---------------------------------------------------------------------------
static uint32_t now_ms() { return to_ms_since_boot(get_absolute_time()); }

// What a button does. Setup and roll screens give each role a related job.
enum class Role : uint8_t {
  FEWER_PREV,  // fewer dice / previous die
  TYPE_HOLD,   // next die type (hold: previous) / hold the die (hold: back to setup)
  MORE_NEXT,   // more dice / next die
  ROLL,        // roll / reroll (hold: new hand)
};
struct Event { Role role; bool hold; };

struct Key {
  Role role;
  uint pin;
  bool as_hold = false;  // every press counts as a long press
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
      } else if (LONG_PRESSES && !held && now - down_at >= HOLD_MS) {
        held = true;
        ev = {role, true};
        return !ignore;
      }
    } else if (down) {
      down = false;
      const bool ignored = ignore;
      ignore = false;
      if (now - down_at >= DEBOUNCE_MS && !held && !ignored) {
        ev = {role, as_hold};
        return true;
      }
    }
    return false;
  }
};

// One button per screen corner, in order: top left, bottom left, top right,
// bottom right, then the Explorer's middle left and middle right. KEY_NAMES
// are their printed labels, also the serial commands (lower case: press,
// upper case: hold).
#if DICE_EXPLORER
// A B C down the left side, X Y Z down the right. Y has the type / hold role;
// B and C do what long presses do on the Pico Display: B the type / hold
// role's (previous type / back to setup), C the roll role's (new hand).
static Key keys[] = {{Role::FEWER_PREV, EXPLORER_SW_A_PIN}, {Role::ROLL, EXPLORER_SW_C_PIN, true},
                     {Role::MORE_NEXT, EXPLORER_SW_X_PIN}, {Role::ROLL, EXPLORER_SW_Z_PIN},
                     {Role::TYPE_HOLD, EXPLORER_SW_B_PIN, true}, {Role::TYPE_HOLD, EXPLORER_SW_Y_PIN}};
static const char KEY_NAMES[] = "ACXZBY", KEY_PRESS[] = "acxzby";
#else
static Key keys[] = {{Role::FEWER_PREV, PicoDisplay::A}, {Role::TYPE_HOLD, PicoDisplay::B},
                     {Role::MORE_NEXT, PicoDisplay::X}, {Role::ROLL, PicoDisplay::Y}};
static const char KEY_NAMES[] = "ABXY", KEY_PRESS[] = "abxy";
#endif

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
  // Core 1 runs from flash too, so it is paused while the sector is rewritten.
  flash_safe_execute([](void *p) {
    flash_range_erase(SETTINGS_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(SETTINGS_OFFSET, static_cast<const uint8_t *>(p), FLASH_PAGE_SIZE);
  }, page, 100);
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

// ---------------------------------------------------------------------------
// Screens
// ---------------------------------------------------------------------------
static void text_centered(const char *s, int y, uint16_t color) {
  const int w = gfx.measure_text(s, 1);
  set_pen(color);
  gfx.text(s, Point((WIDTH - w) / 2, y), WIDTH, 1);
}

// Dice area: below the title, above the bottom hints. MID_Y is its middle,
// where the Explorer's middle buttons have their hints.
constexpr int DICE_TOP = 24, DICE_BOTTOM = HEIGHT - 14;
constexpr int MID_Y = (DICE_TOP + DICE_BOTTOM) / 2;

// Small round key badge plus a label at a screen edge (row 0 top, 1 middle, 2 bottom).
static void hint(char name, const char *label, bool right, int row) {
  const char key[] = {name, 0};
  const int y = row == 0 ? 7 : (row == 1 ? MID_Y : HEIGHT - 8);
  const int bx = right ? WIDTH - 8 : 7;
  const int w = gfx.measure_text(label, 1);
  aa_circle(bx + 0.5f, y + 0.5f, 6, HINT_KEY);
  set_pen(TITLE);
  gfx.text(key, Point(bx - gfx.measure_text(key, 1) / 2 + 1, y - 3), WIDTH, 1);
  set_pen(HINT);
  gfx.text(label, Point(right ? bx - 10 - w : bx + 10, y - 3), WIDTH, 1);
}

// Hint labels in KEY_NAMES order; the middle ones only on the Explorer.
using Hints = const char *const[6];
#if DICE_EXPLORER
static Hints SETUP_HINTS = {"fewer", "new hand", "more", "roll", "prev type", "next type"};
static Hints ROLL_HINTS = {"prev", "new hand", "next", "roll", "setup", "hold"};
#else
static Hints SETUP_HINTS = {"fewer", "type", "more", "roll", nullptr, nullptr};
static Hints ROLL_HINTS = {"prev", "hold / setup", "next", "roll / new", nullptr, nullptr};
#endif

static void hints(Hints labels) {
  for (int i = 0; i < 6; i++)
    if (labels[i]) hint(KEY_NAMES[i], labels[i], i == 2 || i == 3 || i == 5, i < 4 ? (i % 2) * 2 : 1);
}

// Width taken at each side by the middle hints (badge, label, a margin); a
// single row of dice stays clear of it. Zero on the Pico Display.
static int side_hint_width() {
  static int w = -1;
  if (w < 0) {
    w = 0;
    for (const auto *labels : {&SETUP_HINTS, &ROLL_HINTS})
      for (int i = 4; i < 6; i++)
        if ((*labels)[i]) w = std::max(w, 17 + int(gfx.measure_text((*labels)[i], 1)) + 4);
  }
  return w;
}

constexpr float DICE_CY = 14 + (HEIGHT - 28) / 2.0f;  // vertical centre of a single row

// Two rows only on the Explorer: on the Pico Display they would be too small.
// The rows leave a MID_GAP band for the middle hints; a die reaches from
// 0.5 size (plus LIFT when held) above its centre to 0.56 size below (shadow).
#if DICE_EXPLORER
constexpr bool TWO_ROWS = true;
#else
constexpr bool TWO_ROWS = false;
#endif
constexpr int MID_GAP = 16;
constexpr int TWO_ROW_MAX = int((MID_Y - MID_GAP / 2 - LIFT - DICE_TOP) / 1.06f);

// Where the dice go: their size and centres.
// `split` is the row between the two cores' bands: between the rows, or
// through the middle of a single row.
struct Layout { int size, split; float x[MAX_DICE], y[MAX_DICE]; };

// Size of n dice in a row `width` pixels wide, and the gap between them.
static int row_size(int n, int width, int &gap) {
  gap = n == 5 ? 8 : (n == 6 ? 6 : 12);  // tighter gaps when space runs out
  return std::min(MAX_DIE, (width - 16 - (n - 1) * gap) / n);  // 8 px each side for the cursor ring
}

// Centres n dice, from die `first`, in a row at height cy.
static void place_row(Layout &l, int first, int n, int gap, float cy) {
  const int total_w = n * l.size + (n - 1) * gap;
  const float x0 = (WIDTH - total_w) / 2.0f + l.size / 2.0f;
  for (int i = 0; i < n; i++) {
    l.x[first + i] = x0 + i * (l.size + gap);
    l.y[first + i] = cy;
  }
}

// A D100 is a pair of dice (tens, units): one hand entry, two dice on screen.
static bool is_d100(int type) { return TYPES[type].label == label_tens; }
static int max_count(int type) { return is_d100(type) ? 3 : MAX_DICE; }
static int dice_count(int type, int count) { return is_d100(type) ? 2 * count : count; }
static int entry_of(int type, int die) { return is_d100(type) ? die / 2 : die; }

// Face labels of the current type (D100: tens and units), rebuilt when the type changes.
// The old labels are freed first: reusing their memory would keep room for the
// largest set (D20) on top of D100's second set, more than the Explorer's heap
// holds next to its two 150 KB framebuffers (D100 after D20: 167 KB, 128 KB
// when freed first, of about 159 KB).
static LabelSet labels, units_labels;
static int labels_type = -1;
static void free_labels(LabelSet &set) {  // in place: a whole LabelSet is too big for the stack
  for (LabelBitmap &b : set.by_value)
    for (std::vector<uint8_t> &px : b.px) std::vector<uint8_t>().swap(px);
}
static const LabelSet *labels_for(int type, int die = 0) {
  if (labels_type != type) {
    free_labels(labels);
    free_labels(units_labels);
    build_labels(labels, TYPES[type]);
    if (is_d100(type)) build_labels(units_labels, D100_UNITS);
    labels_type = type;
  }
  return is_d100(type) && die % 2 ? &units_labels : &labels;
}

// Face shown on setup: the highest face, or for symbol dice their faces in
// turn. A D100 pair shows 00 and 0, which reads as 100.
static int setup_value(const DieType &t, int i) {
  static const int FATE[] = {1, 5, 3};  // +, -, blank
  if (t.label == label_fate) return FATE[i % 3];
  if (t.label == label_rps) return i % 3 + 1;  // fist, hand, victory hand
  if (t.label == label_coin) return i % 2 + 1;  // thumbs up, down
  if (t.label == label_tens) return 1;         // 00 and 0
  return t.nfaces;
}

static DieView rest_view(int type, int die, int value, float cx, float cy, int size, bool held) {
  const DieType &t = TYPES[type];
  return {t.solid, rest_orientation(*face_with_value(model(t.solid), value)), cx, cy, float(size), held,
          labels_for(type, die)};
}

static float floor_y(const Layout &l, int die) { return l.y[die] + 0.45f * l.size; }

// Slots for the dice of `count` hand entries: one row, or two when that makes
// them bigger. The top row takes the extra entry, and the two dice of a D100
// pair sit closer and share a row.
static Layout layout(int type, int count) {
  const int per = is_d100(type) ? 2 : 1, dice = count * per;
  Layout l;
  int gap, top = 0, top_gap = 0, top_size = 0;
  l.size = row_size(dice, WIDTH - 2 * side_hint_width(), gap);
  if (TWO_ROWS && count > 1) {
    top = (count + 1) / 2 * per;
    top_size = std::min(row_size(top, WIDTH, top_gap), TWO_ROW_MAX);
  }
  if (top_size > l.size) {
    l.size = top_size;
    l.split = MID_Y;
    place_row(l, 0, top, top_gap, MID_Y - MID_GAP / 2.0f - 0.56f * l.size);
    place_row(l, top, dice - top, top_gap, MID_Y + MID_GAP / 2.0f + 0.5f * l.size + LIFT);
  } else {
    l.split = int(DICE_CY);
    place_row(l, 0, dice, gap, DICE_CY);
  }
  if (per == 2)
    for (int i = 0; i < count; i++) {
      l.x[2 * i] += 3;
      l.x[2 * i + 1] -= 3;
    }
  return l;
}

// Setup shows the type's name and every die at rest.
static void draw_setup(int count, int type) {
  draw_felt();
  hints(SETUP_HINTS);
  aa_text(TYPES[type].name, WIDTH / 2.0f, 12, 13, TITLE);
  const Layout l = layout(type, count);
  const int dice = dice_count(type, count);
  for (int d = 0; d < dice; d++) draw_shadow(l.x[d], floor_y(l, d), l.size, 0);
  for (int d = 0; d < dice; d++)
    draw_die3d(rest_view(type, d, setup_value(TYPES[type], is_d100(type) ? 0 : d), l.x[d], l.y[d], l.size, false));
  present();
}

// A hand: n entries (dice, or D100 pairs) with held flags, and the face value
// (1..nfaces of the type's solid) of every die on screen.
struct Hand {
  int n = 0, cursor = 0, type = D6;
  int values[MAX_DICE];  // per die on screen
  bool held[MAX_DICE];   // per entry

  void reset(int count, int die_type) {
    n = count;
    type = die_type;
    cursor = 0;
    for (int i = 0; i < MAX_DICE; i++) { values[i] = 1; held[i] = false; }
  }
  int dice() const { return dice_count(type, n); }
  bool die_held(int die) const { return held[entry_of(type, die)]; }
  bool all_held() const {
    for (int i = 0; i < n; i++) if (!held[i]) return false;
    return true;
  }
};

// A die at rest in its slot: held dice are raised and tinted.
static DieView hand_view(const Hand &h, int die, const Layout &l) {
  const bool held = h.die_held(die);
  return rest_view(h.type, die, h.values[die], l.x[die], l.y[die] - (held ? LIFT : 0), l.size, held);
}

static void draw_roll(const Hand &h, const char *message = nullptr) {
  draw_felt();
  hints(ROLL_HINTS);
  if (message) text_centered(message, 15, GOLD);
  const Layout l = layout(h.type, h.n);
  const int dice = h.dice();
  for (int d = 0; d < dice; d++) draw_shadow(l.x[d], floor_y(l, d), l.size, h.die_held(d) ? LIFT : 0);
  for (int d = 0; d < dice; d++)  // rings first, so a pair's second ring stays behind its first die
    if (entry_of(h.type, d) == h.cursor) draw_cursor3d(hand_view(h, d, l));
  for (int d = 0; d < dice; d++) draw_die3d(hand_view(h, d, l));
  present();
}

static void dump_screen();
static bool capture_mid_roll = false;  // set by the `f` debug command

// Random unit vector, uniform on the sphere.
static Vec3 random_axis() {
  for (;;) {
    const Vec3 v{uniform(-1, 1), uniform(-1, 1), uniform(-1, 1)};
    const float l = length(v);
    if (l > 0.1f && l <= 1) return v * (1 / l);
  }
}

// One frame of a roll, drawn by both cores (draw_split): only reads its inputs.
struct RollFrame {
  const Hand *h;
  const Layout *l;
  const Quat *rest;
  const Tumble *tumble;
  const float *bounce;
  const LabelSet *labels[2];  // even and odd dice (D100: tens, units)
  float time;
};

static void draw_roll_frame(const void *arg) {
  const RollFrame &f = *static_cast<const RollFrame *>(arg);
  const Hand &h = *f.h;
  const Layout &l = *f.l;
  const Solid solid = TYPES[h.type].solid;
  const int dice = h.dice();
  draw_felt();
  for (int d = 0; d < dice; d++) draw_shadow(l.x[d], floor_y(l, d), l.size, f.bounce[d]);
  for (int d = 0; d < dice; d++) {
    if (h.die_held(d)) draw_die3d(hand_view(h, d, l));
    else draw_die3d({solid, tumble_at(f.tumble[d], f.rest[d], f.time), l.x[d], l.y[d] - f.bounce[d], float(l.size),
                     false, f.labels[d % 2]});
  }
}

// Roll every die that is not held: the results are drawn first, then each die
// tumbles about a random axis and slows down to rest on its result face.
static void roll(Hand &h) {
  const DieType &t = TYPES[h.type];
  const Model &m = model(t.solid);
  const int dice = h.dice();
  Quat rest[MAX_DICE];
  Tumble tumble[MAX_DICE];
  float hops[MAX_DICE];
  for (int d = 0; d < dice; d++) {
    if (h.die_held(d)) continue;
    h.values[d] = randint(1, t.nfaces);
    rest[d] = rest_orientation(*face_with_value(m, h.values[d]));
    // a coin flips end over end; other dice spin about any axis
    const Vec3 axis = t.solid == Solid::Coin ? normalize(Vec3{1, uniform(-0.2f, 0.2f), uniform(-0.2f, 0.2f)}) : random_axis();
    tumble[d] = {axis, uniform(2.5f, 4.5f) * 2 * float(M_PI)};
    hops[d] = uniform(1.5f, 2.5f);  // bounce rhythm
  }
  const Layout l = layout(h.type, h.n);
  // Built here, on core 0: the frames only read them.
  prepare_solid(t.solid);
  RollFrame frame{&h, &l, rest, tumble, nullptr, {labels_for(h.type, 0), labels_for(h.type, 1)}, 0};

  const uint32_t start = now_ms();
  uint32_t frames = 0, draw_us = 0, max_us = 0;
  for (uint32_t now = start; now - start < ROLL_MS; now = now_ms()) {
    const float time = float(now - start) / ROLL_MS;
    const uint64_t t0 = time_us_64();
    float bounce[MAX_DICE];
    for (int d = 0; d < dice; d++)
      bounce[d] = h.die_held(d) ? LIFT : 12 * fabsf(sinf(float(M_PI) * hops[d] * time)) * (1 - time);
    frame.bounce = bounce;
    frame.time = time;
    draw_split(draw_roll_frame, &frame, l.split);
    const uint32_t us = uint32_t(time_us_64() - t0);
    draw_us += us;
    max_us = us > max_us ? us : max_us;
    present();
    frames++;
    if (capture_mid_roll && time >= 0.5f) {
      capture_mid_roll = false;
      dump_screen();
    }
  }
  printf("roll: %lu frames in %lu ms, drawing %lu us/frame (max %lu us)\n", (unsigned long)frames,
         (unsigned long)(now_ms() - start), (unsigned long)(draw_us / (frames ? frames : 1)), (unsigned long)max_us);
  if (is_d100(h.type)) {  // tens 00..90 plus units 0..9; 00 and 0 is 100
    printf("d100:");
    for (int e = 0; e < h.n; e++) {
      const int r = (h.values[2 * e] - 1) * 10 + (h.values[2 * e + 1] - 1);
      printf(" %d", r ? r : 100);
    }
    printf("\n");
  }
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
    if (c == 'p') dump_screen();  // not a button letter on either board
    else if (c == 'r') watchdog_reboot(0, 0, 0);
    else if (c == 'f') capture_mid_roll = true;
    else if (strchr(KEY_PRESS, c)) {
      const Key &k = keys[strchr(KEY_PRESS, c) - KEY_PRESS];
      out[n++] = {k.role, k.as_hold};
    } else if (LONG_PRESSES && strchr(KEY_NAMES, c)) out[n++] = {keys[strchr(KEY_NAMES, c) - KEY_NAMES].role, true};
  }
  return n;
}

// ---------------------------------------------------------------------------
// Main loop
// ---------------------------------------------------------------------------
int main() {
  stdio_init_all();
#if !DICE_EXPLORER  // the Explorer has no RGB LED
  static RGBLED led(PicoDisplay::LED_R, PicoDisplay::LED_G, PicoDisplay::LED_B);
  led.set_rgb(0, 0, 0);  // LED off for good
#endif
  for (Key &k : keys) k.init();
  rng_state = get_rand_32() | 1;

  display_init();
  core1_start();
  gfx.set_font("bitmap8");
  render_felt(FELT_TOP, FELT_BOTTOM, 1234);

  int count, type;
  load_settings(count, type);
  int saved_count = count, saved_type = type;
  bool setup = true;
  Hand hand;
  // `count` is the number the user chose; a D100 hand shows at most 3 pairs of
  // it, and switching back to another type restores it.
  auto shown = [&] { return std::min(count, max_count(type)); };
  draw_setup(shown(), type);
  int backlight = BRIGHT;
  flush_wait();
  panel_wait_settled();
  set_backlight(uint8_t(backlight));  // once the first frame is on the panel, so no garbage shows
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
      const Role role = events[e].role;
      const bool hold = events[e].hold;
      // A hold has its own meaning for TYPE_HOLD on SETUP and for TYPE_HOLD
      // and ROLL on ROLL; everywhere else it acts as a press, so a slow press
      // is not lost.
      if (setup) {
        if (role == Role::MORE_NEXT && shown() < max_count(type)) {
          count = shown() + 1;
          draw_setup(count, type);
        } else if (role == Role::FEWER_PREV && shown() > MIN_DICE) {
          count = shown() - 1;
          draw_setup(count, type);
        } else if (role == Role::TYPE_HOLD) {
          type = (type + (hold ? NUM_TYPES - 1 : 1)) % NUM_TYPES;
          draw_setup(shown(), type);
        } else if (role == Role::ROLL) {
          if (count != saved_count || type != saved_type) {
            save_settings(count, type);
            saved_count = count;
            saved_type = type;
          }
          setup = false;
          hand.reset(shown(), type);
          roll(hand);
        }
      } else if (hold && role == Role::TYPE_HOLD) {
        setup = true;
        draw_setup(shown(), type);
      } else if (hold && role == Role::ROLL) {
        for (int i = 0; i < hand.n; i++) hand.held[i] = false;
        hand.cursor = 0;
        roll(hand);
      } else if (role == Role::TYPE_HOLD) {
        hand.held[hand.cursor] = !hand.held[hand.cursor];
        draw_roll(hand);
      } else if (role == Role::ROLL) {
        if (hand.all_held()) draw_roll(hand, "All dice held");
        else roll(hand);
      } else if (role == Role::MORE_NEXT) {
        hand.cursor = (hand.cursor + 1) % hand.n;
        draw_roll(hand);
      } else if (role == Role::FEWER_PREV) {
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
      set_backlight(uint8_t(backlight));
    }
    if (!asleep && idle >= SLEEP_MS && backlight == 0) {
      panel_sleep(true);
      asleep = true;
    }
    sleep_ms(10);
  }
}
