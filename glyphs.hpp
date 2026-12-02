// Text: Hershey "sans" strokes and emoji bitmaps, anti-aliased, cached per
// character and height. No Pico SDK dependency (the host tests build it).
#pragma once
#include "gfx.hpp"

// width: ink width; ink_mid: ink centre below the top of the capitals (pixels)
struct Glyph { Mask mask; float width, ink_mid; int pad; };

float stroke_halfwidth(int height);
int glyph_cache_size();
void clear_glyph_cache();
const Glyph &glyph(char c, int height);
void aa_text(const char *str, float cx, float cy, int height, uint16_t color, bool symbol = false);
