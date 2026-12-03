// Software 3D renderer for the dice: one convex die at a time, orthographic,
// flat-shaded, anti-aliased silhouette, face labels mapped from LabelSet bitmaps.
#pragma once
#include "glyphs.hpp"
#include "models.hpp"

struct DieView {
  Solid solid;
  Quat q;               // orientation (model to world)
  float cx, cy, size;   // centre on screen and slot size in pixels
  bool held;            // HELD_FACE instead of FACE
  const LabelSet *labels;  // nullptr: faces without labels
};

// Soft shadow on the felt below a die; it shrinks and fades as the die rises.
void draw_shadow(float cx, float floor_y, float size, float height_above);
void draw_die3d(const DieView &v);
// Fills the lazily built per-solid caches (and the light), so that both cores
// can then draw the solid without either one building them.
void prepare_solid(Solid s);
// Convex hull of the projected die (at most 16 points); returns the count.
int silhouette(const DieView &v, float xs[16], float ys[16]);
// Cursor ring: the silhouette grown by 4 px, drawn before the die.
void draw_cursor3d(const DieView &v);
