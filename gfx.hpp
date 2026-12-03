// Framebuffer drawing shared by the screens and the dice: colours, felt and
// anti-aliased primitives. No Pico SDK dependency (the host tests build it).
#pragma once
#include <cmath>
#include <cstdint>
#include <vector>

#if DICE_EXPLORER  // Pimoroni Explorer: 2.8" 320x240
constexpr int WIDTH = 320, HEIGHT = 240;
constexpr int FELT_W = 64;  // felt rendered as a strip, tiled across the screen
#else  // Pico Display: 1.14" 240x135
constexpr int WIDTH = 240, HEIGHT = 135;
constexpr int FELT_W = 48;  // felt rendered as a strip, tiled across the screen
#endif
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

// The framebuffer being drawn (RGB565, byte-swapped), defined in main.cpp.
extern uint16_t *fb;

// Pixels that draw_felt, draw_shadow and draw_die3d write: x0 <= x < x1,
// y0 <= y < y1. The whole screen, or one core's band when both cores draw a
// frame, each writing only its own pixels. Defined by the program (main.cpp:
// per core).
struct Band { int x0, x1, y0, y1; };
Band current_band();

// Python's round(): ties to even, which rintf does in the default rounding mode.
inline int pyround(float v) { return int(rintf(v)); }


void render_felt(uint32_t top, uint32_t bottom, uint32_t seed);
void draw_felt();

struct MaskPx { int8_t dx, dy; uint8_t a; };  // a: coverage 0..16
using Mask = std::vector<MaskPx>;
int coverage(float dist, float radius);
void blend_mask(int x0, int y0, const Mask &mask, uint16_t color);
void fill_rect(int x, int y, int w, int h, uint16_t color);  // clipped
// Blends one pixel (clipped); alpha 0..256.
void blend_px(int x, int y, uint16_t color, int alpha);
// Anti-aliased convex polygon (screen coordinates, n <= MAX_VERTS) grown by
// `radius` pixels with rounded corners.
void aa_convex(const float *xs, const float *ys, int n, float radius, uint16_t color);
void aa_rrect(int x, int y, int w, int h, int r, uint16_t color);
void aa_circle(float cx, float cy, float radius, uint16_t color);
float seg_dist(float px, float py, float ax, float ay, float bx, float by);

constexpr int MAX_VERTS = 16;
// A rounded convex polygon is the set of points within r of its "core": the
// polygon with every edge moved inwards by r. core_polygon() returns that core
// (in pixels, centred on 0) and the outward edge normals.
struct Core { int n; float x[MAX_VERTS], y[MAX_VERTS], nx[MAX_VERTS], ny[MAX_VERTS], c[MAX_VERTS]; };  // edge i: nx*x + ny*y <= c
float core_dist(const Core &k, float px, float py, float far);

// Mask for large shapes: full rows as spans, partial pixels blended.
struct Span { int8_t dy, dx; uint8_t len; };
struct ShapeMask { std::vector<Span> spans; Mask edge; };
void fill_mask(int x0, int y0, const ShapeMask &m, uint16_t color);
