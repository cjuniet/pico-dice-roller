#include "render3d.hpp"

#include <algorithm>
#include <cmath>

namespace {

uint16_t *fb_row(int y) { return fb + y * WIDTH; }

// Seen slightly from above and from the right, so a die resting face-on still
// shows the edges of its neighbouring faces.
const Quat VIEW = axis_angle({1, 0, 0}, 12 * 3.14159265f / 180) * axis_angle({0, 1, 0}, -10 * 3.14159265f / 180);
const Vec3 LIGHT = normalize(Vec3{-0.4f, 0.5f, 0.77f});
constexpr float AMBIENT = 0.55f, DIFFUSE = 0.45f;

float smoothstep(float e0, float e1, float x) {
  const float t = std::min(1.f, std::max(0.f, (x - e0) / (e1 - e0)));
  return t * t * (3 - 2 * t);
}

float light_of(Vec3 n) { return AMBIENT + DIFFUSE * std::max(0.f, dot(n, LIGHT)); }

// A face pointing at the viewer comes out at the base colour itself.
float front_light() {
  static const float l = light_of(rotate(VIEW, {0, 0, 1}));
  return l;
}

uint16_t shade(uint16_t base, float k) {
  k = std::min(1.f, k);
  const int r = int(((base >> 11) & 31) * k + 0.5f), g = int(((base >> 5) & 63) * k + 0.5f), b = int((base & 31) * k + 0.5f);
  return uint16_t((r << 11) | (g << 5) | b);
}

// Half-size of the resting die's silhouette, in model units (per solid).
float rest_extent(Solid s) {
  static float cache[7] = {};
  float &e = cache[int(s)];
  if (e == 0) {
    const Model &m = model(s);
    const Mat3 r = to_matrix(VIEW * rest_orientation(*face_with_value(m, 1)));
    for (int i = 0; i < m.nverts; i++) {
      const Vec3 w = r * m.verts[i];
      e = std::max(e, std::max(fabsf(w.x), fabsf(w.y)));
    }
  }
  return e;
}

float scale_of(const DieView &v) { return v.size / 2 / sqrtf(rest_extent(v.solid)); }

// For every face edge, the face on the other side (per solid).
struct Adjacency { int8_t other[20][16]; };
const Adjacency &adjacency(Solid s) {
  static Adjacency cache[7];
  static bool done[7];
  Adjacency &a = cache[int(s)];
  if (!done[int(s)]) {
    const Model &m = model(s);
    for (int f = 0; f < m.nfaces; f++)
      for (int i = 0; i < m.faces[f].n; i++) {
        const int va = m.faces[f].v[i], vb = m.faces[f].v[(i + 1) % m.faces[f].n];
        a.other[f][i] = -1;
        for (int g = 0; g < m.nfaces && a.other[f][i] < 0; g++)
          for (int j = 0; g != f && j < m.faces[g].n; j++)
            if (m.faces[g].v[j] == vb && m.faces[g].v[(j + 1) % m.faces[g].n] == va) a.other[f][i] = int8_t(g);
      }
    done[int(s)] = true;
  }
  return a;
}

struct Projected {
  const Model *m;
  Mat3 r;
  float s;
  float x[32], y[32];
  Vec3 n[20];
  bool visible[20];
};

Projected project(const DieView &v) {
  Projected p;
  p.m = &model(v.solid);
  p.r = to_matrix(VIEW * v.q);
  p.s = scale_of(v);
  for (int i = 0; i < p.m->nverts; i++) {
    const Vec3 w = p.r * p.m->verts[i];
    p.x[i] = v.cx + p.s * w.x;
    p.y[i] = v.cy - p.s * w.y;
  }
  for (int f = 0; f < p.m->nfaces; f++) {
    p.n[f] = p.r * p.m->faces[f].normal;
    p.visible[f] = p.n[f].z > 1e-4f;
  }
  return p;
}

// A projected face's edges as signed distances, positive inside: nx*x + ny*y - c.
struct FaceEdges {
  int n;
  float nx[16], ny[16], c[16];
  bool soft[16];  // on the silhouette: anti-aliased
  float x0, x1, y0, y1;
};

FaceEdges face_edges(const Projected &p, const Adjacency &adj, int f) {
  const Face &face = p.m->faces[f];
  FaceEdges e;
  e.n = face.n;
  float ex[16], ey[16], area = 0;
  e.x0 = e.y0 = 1e9f;
  e.x1 = e.y1 = -1e9f;
  for (int i = 0; i < e.n; i++) {
    ex[i] = p.x[face.v[i]];
    ey[i] = p.y[face.v[i]];
    e.x0 = std::min(e.x0, ex[i]); e.x1 = std::max(e.x1, ex[i]);
    e.y0 = std::min(e.y0, ey[i]); e.y1 = std::max(e.y1, ey[i]);
  }
  for (int i = 0; i < e.n; i++) {
    const int j = (i + 1) % e.n;
    area += ex[i] * ey[j] - ex[j] * ey[i];
  }
  const float sign = area > 0 ? 1.f : -1.f;
  for (int i = 0; i < e.n; i++) {
    const int j = (i + 1) % e.n;
    const float dx = ex[j] - ex[i], dy = ey[j] - ey[i], len = sqrtf(dx * dx + dy * dy);
    e.nx[i] = len > 0 ? -dy / len * sign : 0;
    e.ny[i] = len > 0 ? dx / len * sign : 0;
    e.c[i] = e.nx[i] * ex[i] + e.ny[i] * ey[i];
    const int other = adj.other[f][i];
    e.soft[i] = other < 0 || !p.visible[other];
  }
  return e;
}

// Coverage of the pixel centred on (px, py): silhouette edges ramp over about a
// pixel, edges shared with another visible face are hard, so no felt shows
// between faces.
float face_coverage(const FaceEdges &e, float px, float py) {
  float cov = 1;
  for (int i = 0; i < e.n && cov > 0; i++) {
    const float d = e.nx[i] * px + e.ny[i] * py - e.c[i];
    cov = std::min(cov, e.soft[i] ? std::min(1.f, std::max(0.f, d + 0.5f)) : (d >= -1e-3f ? 1.f : 0.f));
  }
  return cov;
}

// Row by row: a convex face covers one span per row. Each edge bounds the
// span on one side; pixels well inside every edge are written directly, and
// only those near a silhouette edge get the anti-aliasing calculation.
void fill_face(const FaceEdges &e, uint16_t color) {
  const uint16_t solid = swap(color);
  const Band band = current_band();
  const int ya = std::max(band.y0, int(floorf(e.y0)) - 1), yb = std::min(band.y1 - 1, int(ceilf(e.y1)) + 1);
  for (int y = ya; y <= yb; y++) {
    const float py = y + 0.5f;
    float lo = -1e9f, hi = 1e9f, full_lo = -1e9f, full_hi = 1e9f;  // pixel-centre x ranges
    bool any = true, full = true;
    for (int i = 0; i < e.n; i++) {
      // inside test for this edge: nx * x + b >= threshold
      const float b = e.ny[i] * py - e.c[i];
      const float t_any = e.soft[i] ? -0.5f : -1e-3f, t_full = e.soft[i] ? 0.5f : -1e-3f;
      if (fabsf(e.nx[i]) < 1e-6f) {
        any &= b >= t_any;
        full &= b >= t_full;
      } else if (e.nx[i] > 0) {
        lo = std::max(lo, (t_any - b) / e.nx[i]);
        full_lo = std::max(full_lo, (t_full - b) / e.nx[i]);
      } else {
        hi = std::min(hi, (t_any - b) / e.nx[i]);
        full_hi = std::min(full_hi, (t_full - b) / e.nx[i]);
      }
    }
    if (!any) continue;
    const int xa = std::max(band.x0, int(ceilf(lo - 0.5f))), xb = std::min(band.x1 - 1, int(floorf(hi - 0.5f)));
    int fa = int(ceilf(full_lo - 0.5f)), fb = int(floorf(full_hi - 0.5f));
    if (!full) fa = 1, fb = 0;  // empty
    uint16_t *row = fb_row(y);
    for (int x = xa; x <= xb; x++) {
      if (x >= fa && x <= fb) {
        row[x] = solid;
        continue;
      }
      const float cov = face_coverage(e, x + 0.5f, py);
      if (cov > 0) blend_px(x, y, color, int(cov * 256));
    }
  }
}

int sample(const LabelBitmap &b, int level, float x, float y) {  // bilinear, zero outside
  const int w = b.w[level], h = b.h[level];
  const int ix = int(floorf(x)), iy = int(floorf(y));
  const float fx = x - ix, fy = y - iy;
  auto at = [&](int xx, int yy) { return xx >= 0 && yy >= 0 && xx < w && yy < h ? float(b.px[level][yy * w + xx]) : 0.f; };
  const float top = at(ix, iy) * (1 - fx) + at(ix + 1, iy) * fx;
  const float bottom = at(ix, iy + 1) * (1 - fx) + at(ix + 1, iy + 1) * fx;
  return int(top * (1 - fy) + bottom * fy);
}

// The label bitmap mapped onto the face: bitmap (bx, by) lands at
// centre + right * (bx - w/2) * k + up * (h/2 - by) * k, k = model units per bitmap pixel.
void draw_label(const Projected &p, const FaceEdges &edges, const DieView &v, int f) {
  const Face &face = p.m->faces[f];
  if (!face.value) return;  // the coin's rim
  const LabelBitmap &b = v.labels->by_value[face.value];
  if (b.w[0] == 0) return;   // blank face
  const float fade = smoothstep(0.15f, 0.35f, p.n[f].z);
  if (fade <= 0) return;
  float k = p.m->label_scale * 2 * face.label_r / LABEL_H;  // model units per bitmap pixel
  // Wide labels (two digits on a triangle) shrink to fit inside the face, with a small margin.
  k *= fit_scale(*p.m, face, b.w[0] * k / 2 * 1.08f, b.h[0] * k / 2 * 1.08f);
  const Vec3 c = p.r * face.centre, u = p.r * face.up, rt = p.r * cross(face.up, face.normal);
  const float cx = v.cx + p.s * c.x, cy = v.cy - p.s * c.y;
  const float rx = p.s * rt.x * k, ry = -p.s * rt.y * k;  // screen pixels per bitmap pixel
  const float ux = p.s * u.x * k, uy = -p.s * u.y * k;
  const float det = rx * uy - ry * ux;
  if (fabsf(det) < 1e-6f) return;
  const float w0 = b.w[0], h0 = b.h[0];
  const float on_screen = h0 * sqrtf(ux * ux + uy * uy);
  const int level = on_screen <= 12 ? 2 : (on_screen <= 24 ? 1 : 0);
  const float to_level = 1.0f / float(1 << level);
  float x0 = 1e9f, x1 = -1e9f, y0 = 1e9f, y1 = -1e9f;
  for (int i = 0; i < 4; i++) {
    const float a = (i & 1 ? w0 : 0) - w0 / 2, bb = h0 / 2 - (i & 2 ? h0 : 0);
    const float sx = cx + rx * a + ux * bb, sy = cy + ry * a + uy * bb;
    x0 = std::min(x0, sx); x1 = std::max(x1, sx);
    y0 = std::min(y0, sy); y1 = std::max(y1, sy);
  }
  const Band band = current_band();
  const int ya = std::max(band.y0, int(floorf(y0))), yb = std::min(band.y1 - 1, int(ceilf(y1)));
  const int xa = std::max(band.x0, int(floorf(x0))), xb = std::min(band.x1 - 1, int(ceilf(x1)));
  for (int y = ya; y <= yb; y++)
    for (int x = xa; x <= xb; x++) {
      const float dx = x + 0.5f - cx, dy = y + 0.5f - cy;
      const float a = (dx * uy - dy * ux) / det, bb = (rx * dy - ry * dx) / det;
      const float bx = a + w0 / 2, by = h0 / 2 - bb;
      if (bx < -1 || by < -1 || bx > w0 + 1 || by > h0 + 1) continue;
      const int s = sample(b, level, bx * to_level - 0.5f, by * to_level - 0.5f);
      if (!s) continue;
      const float inside = face_coverage(edges, x + 0.5f, y + 0.5f);  // labels stay on their face
      if (inside > 0) blend_px(x, y, b.color, int(s * fade * inside * 256 / 255));
    }
}

}  // namespace

void draw_shadow(float cx, float floor_y, float size, float height_above) {
  const float f = 1 - 0.4f * std::min(1.f, std::max(0.f, height_above) / size);
  const float rx = 0.4f * size * f, ry = 0.11f * size * f, alpha = 0.5f * f;
  const Band band = current_band();
  const int ya = std::max(band.y0, int(floor_y - ry) - 1), yb = std::min(band.y1 - 1, int(floor_y + ry) + 1);
  const int xa = std::max(band.x0, int(cx - rx) - 1), xb = std::min(band.x1 - 1, int(cx + rx) + 1);
  for (int y = ya; y <= yb; y++)
    for (int x = xa; x <= xb; x++) {
      const float dx = (x + 0.5f - cx) / rx, dy = (y + 0.5f - floor_y) / ry;
      const float a = alpha * smoothstep(1.0f, 0.4f, sqrtf(dx * dx + dy * dy));
      if (a > 0) blend_px(x, y, SHADOW, int(a * 256));
    }
}

void prepare_solid(Solid s) {
  model(s);
  rest_extent(s);
  adjacency(s);
  front_light();
}

void draw_die3d(const DieView &v) {
  const Projected p = project(v);
  const Adjacency &adj = adjacency(v.solid);
  const uint16_t base = v.held ? HELD_FACE : FACE;
  const float front = front_light();
  for (int f = 0; f < p.m->nfaces; f++) {
    if (!p.visible[f]) continue;
    const FaceEdges e = face_edges(p, adj, f);
    fill_face(e, shade(base, light_of(p.n[f]) / front));
    if (v.labels) draw_label(p, e, v, f);
  }
}

int silhouette(const DieView &v, float xs[16], float ys[16]) {
  const Projected p = project(v);
  struct Pt { float x, y; };
  Pt pts[32], hull[64];
  const int n = p.m->nverts;
  for (int i = 0; i < n; i++) pts[i] = {p.x[i], p.y[i]};
  std::sort(pts, pts + n, [](Pt a, Pt b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
  auto turn = [](Pt o, Pt a, Pt b) { return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x); };
  int h = 0;  // Andrew's monotone chain
  for (int i = 0; i < n; i++) {
    while (h >= 2 && turn(hull[h - 2], hull[h - 1], pts[i]) <= 1e-4f) h--;
    hull[h++] = pts[i];
  }
  for (int i = n - 2, lower = h + 1; i >= 0; i--) {
    while (h >= lower && turn(hull[h - 2], hull[h - 1], pts[i]) <= 1e-4f) h--;
    hull[h++] = pts[i];
  }
  h--;  // last point repeats the first
  int step = 1;
  while ((h + step - 1) / step > 16) step++;  // the coin's hull can exceed 16 points
  int out = 0;
  for (int i = 0; i < h; i += step) {
    xs[out] = hull[i].x;
    ys[out] = hull[i].y;
    out++;
  }
  return out;
}

void draw_cursor3d(const DieView &v) {
  float xs[16], ys[16];
  const int n = silhouette(v, xs, ys);
  aa_convex(xs, ys, n, 4, CURSOR);
}
