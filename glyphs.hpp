// Text: Hershey "sans" strokes and emoji bitmaps, anti-aliased, cached per
// character and height. No Pico SDK dependency (the host tests build it).
#pragma once
#include <cstdint>
#include <vector>

#include "dice.hpp"
#include "gfx.hpp"

// width: ink width; ink_mid: ink centre below the top of the capitals (pixels)
struct Glyph { Mask mask; float width, ink_mid; int pad; };

float stroke_halfwidth(int height);
int glyph_cache_size();
void clear_glyph_cache();
const Glyph &glyph(char c, int height);
void aa_text(const char *str, float cx, float cy, int height, uint16_t color, bool symbol = false);

// Dense 8-bit coverage image of a face label, 48 px tall at level 0 with mip
// levels of 24 and 12 px, for mapping onto 3D faces. Empty for a blank face.
struct LabelBitmap {
  uint16_t w[3], h[3];
  std::vector<uint8_t> px[3];
  uint16_t color;
};
constexpr int LABEL_H = 48;

// Labels of every face value of one die type (index = face value).
struct LabelSet { LabelBitmap by_value[21]; };

// Replaces the set's contents; reuses its memory, so switching types doesn't grow it.
void build_labels(LabelSet &set, const DieType &t);
