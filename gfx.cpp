#include "gfx.hpp"

#include <algorithm>
#include <cstring>
#include <map>

static uint16_t felt[FELT_W * HEIGHT];

// ---------------------------------------------------------------------------
// Felt: vertical gradient, ordered dither and faint noise, rendered once.
// ---------------------------------------------------------------------------
void render_felt(uint32_t top, uint32_t bottom, uint32_t seed) {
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

void draw_felt() {
  const Band band = current_band();
  for (int y = band.y0; y < band.y1; y++)
    for (int x = band.x0; x < band.x1;) {  // the strip repeats every FELT_W columns
      const int off = x % FELT_W, n = std::min(FELT_W - off, band.x1 - x);
      memcpy(&fb[y * WIDTH + x], &felt[y * FELT_W + off], n * sizeof(uint16_t));
      x += n;
    }
}

// ---------------------------------------------------------------------------
// Anti-aliasing with cached coverage masks.
// ---------------------------------------------------------------------------
int coverage(float dist, float radius) {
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

void blend_mask(int x0, int y0, const Mask &mask, uint16_t color) {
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

void fill_rect(int x, int y, int w, int h, uint16_t color) {
  const uint16_t solid = swap(color);
  const int x0 = x < 0 ? 0 : x, x1 = x + w > WIDTH ? WIDTH : x + w;
  const int y0 = y < 0 ? 0 : y, y1 = y + h > HEIGHT ? HEIGHT : y + h;
  for (int yy = y0; yy < y1; yy++)
    for (int xx = x0; xx < x1; xx++) fb[yy * WIDTH + xx] = solid;
}

// Anti-aliased rounded rectangle: straight edges filled, corners blended.
void aa_rrect(int x, int y, int w, int h, int r, uint16_t color) {
  fill_rect(x + r, y, w - 2 * r, h, color);
  fill_rect(x, y + r, r, h - 2 * r, color);
  fill_rect(x + w - r, y + r, r, h - 2 * r, color);
  const Corners &c = corner_masks(r);
  blend_mask(x, y, c.q[0], color);
  blend_mask(x + w - r, y, c.q[1], color);
  blend_mask(x, y + h - r, c.q[2], color);
  blend_mask(x + w - r, y + h - r, c.q[3], color);
}

// Anti-aliased disc; centre snapped to the half-pixel grid.
void aa_circle(float cx, float cy, float radius, uint16_t color) {
  int ix = int(floorf(cx)), iy = int(floorf(cy));
  float fx = rintf((cx - ix) * 2) / 2, fy = rintf((cy - iy) * 2) / 2;
  if (fx == 1) { ix++; fx = 0; }  // keep offsets in {0, 0.5}
  if (fy == 1) { iy++; fy = 0; }
  blend_mask(ix, iy, circle_mask(radius, fx, fy), color);
}

// Distance from p to the segment a-b.
float seg_dist(float px, float py, float ax, float ay, float bx, float by) {
  const float vx = bx - ax, vy = by - ay, wx = px - ax, wy = py - ay;
  const float len2 = vx * vx + vy * vy;
  float t = len2 > 0 ? (wx * vx + wy * vy) / len2 : 0;
  t = t < 0 ? 0 : (t > 1 ? 1 : t);
  const float dx = wx - t * vx, dy = wy - t * vy;
  return sqrtf(dx * dx + dy * dy);
}

// Distance from p to the core, or a value above `far` when p is clearly
// farther than that. The nearest point always lies on an edge whose half-plane
// p is outside of, so only those edges are measured.
float core_dist(const Core &k, float px, float py, float far) {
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

void fill_mask(int x0, int y0, const ShapeMask &m, uint16_t color) {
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


void blend_px(int x, int y, uint16_t color, int alpha) {
  if (x < 0 || y < 0 || x >= WIDTH || y >= HEIGHT || alpha <= 0) return;
  uint16_t &p = fb[y * WIDTH + x];
  if (alpha >= 256) {
    p = swap(color);
    return;
  }
  const uint16_t v = swap(p);
  const int r = (((color >> 11) & 31) * alpha + ((v >> 11) & 31) * (256 - alpha)) >> 8;
  const int g = (((color >> 5) & 63) * alpha + ((v >> 5) & 63) * (256 - alpha)) >> 8;
  const int b = ((color & 31) * alpha + (v & 31) * (256 - alpha)) >> 8;
  p = swap(uint16_t((r << 11) | (g << 5) | b));
}

void aa_convex(const float *xs, const float *ys, int n, float radius, uint16_t color) {
  if (n < 3 || n > MAX_VERTS) return;
  Core k;
  k.n = n;
  float cx = 0, cy = 0, x0 = xs[0], x1 = xs[0], y0 = ys[0], y1 = ys[0];
  for (int i = 0; i < n; i++) {
    cx += xs[i] / n;
    cy += ys[i] / n;
    x0 = fminf(x0, xs[i]); x1 = fmaxf(x1, xs[i]);
    y0 = fminf(y0, ys[i]); y1 = fmaxf(y1, ys[i]);
  }
  for (int i = 0; i < n; i++) {  // outward normals, whatever the winding
    const int j = (i + 1) % n;
    float nx = ys[j] - ys[i], ny = xs[i] - xs[j];
    const float len = sqrtf(nx * nx + ny * ny);
    if (len <= 0) return;
    nx /= len;
    ny /= len;
    if (nx * (xs[i] - cx) + ny * (ys[i] - cy) < 0) { nx = -nx; ny = -ny; }
    k.x[i] = xs[i];
    k.y[i] = ys[i];
    k.nx[i] = nx;
    k.ny[i] = ny;
    k.c[i] = nx * xs[i] + ny * ys[i];
  }
  const float far = radius + 1;
  for (int y = int(floorf(y0 - far)); y <= int(ceilf(y1 + far)); y++)
    for (int x = int(floorf(x0 - far)); x <= int(ceilf(x1 + far)); x++) {
      const int a = coverage(core_dist(k, x + 0.5f, y + 0.5f, far), radius);
      if (a) blend_px(x, y, color, a * 16);
    }
}
