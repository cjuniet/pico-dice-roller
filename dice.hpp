// Die types: names, sides, shapes and face labels.
#pragma once
#include <cstdint>

// Die types. The D6 is a rounded square with pips; the others are flat
// rounded shapes showing their number, or a label per face when `faces` is set
// (face 1 first). `id` identifies the type in flash: never reuse one.
enum Shape : uint8_t { SQUARE, TRIANGLE, DIAMOND, KITE, PENTAGON, HEXAGON, CIRCLE };
struct DieType { uint8_t id; const char *name; int sides; Shape shape; const char *const *faces; };

// Hand emoji (characters below ' ', bitmaps in emoji.h) keep the coin and
// rock-paper-scissors free of words. A Fate die has two faces of each kind, so three are enough.
static const char *const COIN_FACES[] = {"\x06", "\x07"};          // thumbs up, thumbs down
static const char *const FATE_FACES[] = {"+", "-", ""};
static const char *const RPS_FACES[] = {"\x03", "\x04", "\x05"};  // fist, hand, victory hand

static const DieType TYPES[] = {
    {1, "D2", 2, CIRCLE, COIN_FACES}, {2, "D4", 4, TRIANGLE},       {3, "D6", 6, SQUARE},
    {4, "D8", 8, DIAMOND},            {5, "D10", 10, KITE},         {6, "D12", 12, PENTAGON},
    {7, "D20", 20, HEXAGON},          {8, "D100", 100, KITE},       {9, "DF", 3, SQUARE, FATE_FACES},
    {10, "\x03\x04\x05", 3, SQUARE, RPS_FACES},
};
constexpr int NUM_TYPES = sizeof(TYPES) / sizeof(TYPES[0]);
constexpr int D6 = 2;  // default type, index in TYPES

