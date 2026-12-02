// Die types: names, sides, shapes and face labels.
#pragma once
#include <cstdint>
#include <cstdio>

#include "gfx.hpp"
#include "models.hpp"

// Die types: the solid, its number of labelled faces, the label text of a face
// value (nullptr for the D6, whose faces are pips) and its ink colour. `id`
// identifies the type in flash: never reuse one.
struct DieType {
  uint8_t id;
  const char *name;
  Solid solid;
  int nfaces;
  const char *(*label)(int value, char *buf);  // buf: at least 8 chars
  uint16_t (*ink)(int value);
};

// Face labels. Hand emoji (characters below ' ', bitmaps in emoji.h) keep the
// coin and rock-paper-scissors free of words. Opposite faces of the cube are
// values (1, 6), (2, 5), (3, 4), so DF and RPS give each symbol a pair of
// opposite faces.
inline const char *label_number(int v, char *buf) { return snprintf(buf, 8, "%d", v), buf; }
inline const char *label_dotted(int v, char *buf) {  // 6 and 9 dotted, as on real dice
  return snprintf(buf, 8, v == 6 || v == 9 ? "%d." : "%d", v), buf;
}
inline const char *label_coin(int v, char *) { return v == 1 ? "\x06" : "\x07"; }  // thumbs up, down
inline const char *label_fate(int v, char *) { return v == 1 || v == 2 ? "+" : (v == 5 || v == 6 ? "-" : ""); }
inline const char *label_rps(int v, char *) {
  const int pair = v <= 3 ? v : 7 - v;  // 1 fist, 2 hand, 3 victory hand
  return pair == 1 ? "\x03" : (pair == 2 ? "\x04" : "\x05");
}
inline const char *label_tens(int v, char *buf) { return snprintf(buf, 8, "%02d", (v - 1) * 10), buf; }
inline const char *label_units(int v, char *buf) { return label_dotted(v - 1, buf); }
inline uint16_t ink_dark(int) { return PIP_ODD; }
template <int MAX> uint16_t ink_max(int v) { return v == MAX ? PIP_EVEN : PIP_ODD; }
inline uint16_t ink_tens(int v) { return v == 1 ? PIP_EVEN : PIP_ODD; }  // 00: with 0, reads 100
inline uint16_t ink_pips(int v) { return v % 2 == 0 ? PIP_EVEN : PIP_ODD; }

static const DieType TYPES[] = {
    {1, "D2", Solid::Coin, 2, label_coin, ink_dark},
    {2, "D4", Solid::Tetra, 4, label_number, ink_max<4>},
    {3, "D6", Solid::Cube, 6, nullptr, ink_pips},
    {4, "D8", Solid::Octa, 8, label_dotted, ink_max<8>},
    {5, "D10", Solid::Trapezo, 10, label_dotted, ink_max<10>},
    {6, "D12", Solid::Dodeca, 12, label_dotted, ink_max<12>},
    {7, "D20", Solid::Icosa, 20, label_dotted, ink_max<20>},
    {8, "D100", Solid::Trapezo, 10, label_tens, ink_tens},
    {9, "DF", Solid::Cube, 6, label_fate, ink_dark},
    {10, "\x03\x04\x05", Solid::Cube, 6, label_rps, ink_dark},
};
// The two dice of a D100 pair (not in the setup cycle; ids unused in flash).
static const DieType D100_TENS = {0, "D100", Solid::Trapezo, 10, label_tens, ink_tens};
static const DieType D100_UNITS = {0, "D100", Solid::Trapezo, 10, label_units, ink_dark};
constexpr int NUM_TYPES = sizeof(TYPES) / sizeof(TYPES[0]);
constexpr int D6 = 2;  // default type, index in TYPES

