# 3D dice: design

Date: 2 December 2026. Status: draft for review.

## Goal

Replace the flat dice with real 3D dice that tumble during a roll and settle
with the rolled face pointing at the viewer. The result must stay as readable
as today at every dice count (1 to 6 dice, about 33 to 64 px each), and a roll
must keep its current feel: about one second, at least 60 fps, same controls.

## Decisions already made

- **At rest, face-on.** A die tumbles in full 3D, and the last part of the
  roll turns it so the result face points straight at the viewer, upright.
  The neighbouring faces stay visible as shaded facets around it.
- **Pico 2 only.** 3D replaces the flat renderer; the project targets RP2350
  boards. The current flat version is tagged `v1-flat` before the change, as
  the release for the original Pico. Configuring for an RP2040 board
  (`-DPICO_BOARD=pico`) then stops with an error message pointing to
  `v1-flat`, and the README says so.
- **D100 is a percentile pair.** A tens die (00, 10 … 90) and a units die
  (0 … 9) roll together; the result is their sum, with 00 + 0 read as 100.
- **Approach: a real-time software 3D renderer** (not pre-rendered animations,
  not a 3D tumble that cuts to the flat drawing). The resting pose is simply
  the last frame of the same renderer.

## Code structure

`main.cpp` is about 1,100 lines and would grow substantially, so it is split:

| File | Responsibility | Depends on |
|---|---|---|
| `models.hpp/.cpp` | Die models: vertices, faces, face labels, face "up" vectors; quaternion and vector maths; the resting orientation for a face; the tumble path. | Nothing Pico-specific (host-testable) |
| `glyphs.hpp/.cpp` | Hershey and emoji glyphs (moved from `main.cpp`), plus dense coverage bitmaps with mip levels for mapping onto faces. | `emoji.h`, Hershey data |
| `render3d.hpp/.cpp` | Draws one die (model, orientation, position, size, tint, labels) and its shadow into the framebuffer; cursor ring around a resting die. | `models`, `glyphs`, framebuffer access |
| `main.cpp` | Display and DMA, buttons, settings, felt, screens, roll timing, serial debug. | All of the above |

The framebuffer, blending helpers (`blend_mask`, coverage) and colour
constants move to a small shared header (`gfx.hpp`) so `render3d` and
`main.cpp` both use them.

## Die models

Coordinates: model space is centred on the die, with unit circumradius.
World space: x right, y up, z towards the viewer; the screen's y axis points
down, so screen y = −world y.

| Type | Solid | Faces | Labels |
|---|---|---|---|
| D2 | Coin: thin 16-sided cylinder | 2 caps + 16 rim quads | 👍 / 👎 on the caps; rim unlabelled |
| D4 | Tetrahedron | 4 triangles | 1–4, one number in the centre of each face (the "face-numbered" D4 style, which reads face-on) |
| D6 | Cube | 6 squares | Pips, today's layout and colours |
| D8 | Octahedron | 8 triangles | 1–8 |
| D10 | Pentagonal trapezohedron | 10 kites | 1–10 |
| D12 | Dodecahedron | 12 pentagons | 1–12 |
| D20 | Icosahedron | 20 triangles | 1–20 |
| D100 | Two pentagonal trapezohedra | 10 kites each | Tens: 00, 10 … 90; units: 0 … 9 |
| DF | Cube | 6 squares | +, +, −, −, blank, blank; + opposite −, blank opposite blank |
| RPS | Cube | 6 squares | ✊ ✋ ✌, each twice, on opposite faces |

Numbering follows real dice: opposite faces sum to n + 1 on the D6, D8, D10
(1–10), D12 and D20. On the percentile pair they sum to 9 on the units die
(0–9) and to 90 on the tens die (00–90). 6 and 9 get a dot underneath from
the D8 upwards (they can be seen upside down while tumbling). The highest
face of a number die stays red; D6 pips keep red for even faces and dark for
odd ones; everything else is dark ink.

Each face stores: its vertex indices (convex, counter-clockwise seen from
outside), its outward unit normal, its label centre and its label "up" unit
vector (perpendicular to the normal; on the D6 the pip layout's up). The
label size is a per-model constant relative to the face's inscribed circle.

## Rendering

For each die, every frame:

1. **Orientation** is a unit quaternion, converted to a 3×3 matrix.
2. **Projection** is orthographic: screen = centre + scale × (x, −y), with
   scale = die size / 2 (circumradius 1 → half the slot size).
3. **Back faces** are skipped: a face is visible when its rotated normal has
   z > 0. Every solid is convex, so visible faces never overlap: no depth
   buffer and no sorting.
4. **Shading** is flat per face: base colour × (ambient + diffuse × max(0,
   n·L)), with ambient ≈ 0.55, diffuse ≈ 0.45 and the light L coming from the
   upper left and the viewer (normalised (−0.4, 0.5, 0.77)). A face pointing
   straight at the viewer comes out at today's ivory (`FACE`); held dice use
   today's yellow (`HELD_FACE`) as the base colour.
5. **Rasterising** each visible face is a scanline fill of a convex polygon.
   Edges on the die's silhouette (an edge whose other face is a back face)
   are anti-aliased with a coverage ramp of about one pixel, blended over the
   felt. Edges between two visible faces are not anti-aliased: blending both
   sides would let the felt show through as a seam, and the contrast between
   two shades of ivory is low.
6. **Labels** are dense greyscale coverage bitmaps (see Glyphs), mapped onto
   the face with the affine transform given by the face's projected label
   centre, up and right vectors. For each pixel inside the face's projected
   label rectangle, the inverse transform gives a bitmap coordinate, sampled
   bilinearly from the mip level closest above the on-screen size, and the
   ink colour is blended with that coverage. Labels fade out as the face
   turns away (coverage × smoothstep of the normal's z between 0.15 and
   0.35), so grazing faces show no smeared ink.
7. **Shadow**: before the die, a soft dark ellipse on the felt below the
   slot, its size and darkness reduced as the die bounces higher (replacing
   today's offset silhouette shadow).

**Cursor**: at rest (the only time it is drawn), the die's silhouette is the
convex hull of its projected vertices; the existing rounded-polygon mask
code draws it grown by 4 px in `CURSOR` behind the die. The hull is limited
to 16 vertices (the coin's 16-gon is the largest).

## Glyphs

The existing glyph code moves to `glyphs.cpp` unchanged in behaviour (setup
title and hints still use it). New: a **label bitmap** is a dense 8-bit
coverage image at a reference height of 48 px, with mip levels at 24 and
12 px (box-filtered). Label bitmaps are built when a die type is selected,
one per distinct face label of the current type (D100: both dice; at most
20 labels), and dropped when the type changes:

- numbers: Hershey digits drawn with the existing stroke code into the dense
  image, composed into one bitmap per label ("20", "6." with the dot);
- emoji: scaled from `emoji.h`;
- +, −: Hershey glyphs;
- D6 pips: drawn as anti-aliased discs in the 3×3 layout, one bitmap per
  face value, with its colour stored per label.

Memory: about 3 KB per label with mips, so at most about 60 KB.

## Roll animation

The result is drawn exactly as today (`randint`), before the animation. The
animation is then computed backwards from that result, so the display never
influences the outcome.

- **Resting orientation** `q_rest(face)`: the rotation that maps the face's
  normal to the viewer (+z) and its label up to screen up (+y). It is built
  from the orthonormal basis (right = up × normal, up, normal).
- **Tumble**: each rolling die gets a random unit axis `a` and a total angle
  `θ` of 2.5 to 4.5 turns. Its orientation at time t ∈ [0, 1] is
  `q(t) = rotation(a, θ × (1 − t)²) × q_rest(face)`. It starts fast and
  slows smoothly to exactly `q_rest(face)` at t = 1. Numbers on the faces
  move with the die, so the faces seen during the tumble are the die's real
  faces.
- **Bounce**: the existing per-die bounce height (`hops`, decaying) moves
  the die up; the shadow shrinks accordingly.
- **Coin**: the axis is drawn close to the horizontal x axis, so the coin
  flips end over end like a tossed coin rather than spinning flat.
- **Duration**: `ROLL_MS` (1 s) as today; held dice stay at rest, raised
  (`LIFT`) and tinted.

## Screens and controls

Controls are unchanged. Setup shows each die at rest showing its highest
face (labelled types: faces in turn), as today. Selecting a die type builds
its label bitmaps.

**D100**: on setup each pair shows 00 and 0, which reads as 100, so the tens
die's 00 is its red "highest" face. One hand entry is a pair (tens die and units die side by side,
with a smaller gap between them than between pairs). It occupies two layout
slots, so the D100 count is limited to 1–3: X stops at 3, and a saved count
above 3 loads as 3 for the D100. Holding and the cursor act on the pair.

## Performance and memory

- Target: at least 60 fps for every type at its maximum count (six dice,
  three D100 pairs). Drawing overlaps the display transfer (about 8 ms), so
  the budget is about 16 ms of drawing per frame. Frames are not capped: when
  drawing is faster, the frame rate is simply higher. Rolls print their
  average and maximum drawing time per frame over serial, as today plus the
  maximum.
- If a type misses the target: first reduce the rasterised area (bounding
  boxes, skip label sampling for faces whose label has faded out), then
  split drawing across both cores.
- RAM: framebuffers 130 KB, label bitmaps up to about 60 KB, models a few KB:
  well within 520 KB.
- Flash: the models are small; the firmware must stay below the settings
  sector at 256 KB (about 44 KB of headroom today). If it would not, the
  settings move to the end of the 4 MB flash.

## Testing

- **Host unit tests** (`tests/`, built with the Mac's compiler, run by
  `ctest`) for `models`:
  - every solid is closed and convex (V − E + F = 2; every vertex is behind
    or on every face plane), normals point outwards;
  - every face's label up is a unit vector perpendicular to its normal;
  - opposite faces sum as specified, and every value appears exactly once
    (twice for DF and RPS);
  - for every face, `q_rest(face)` turns its normal to +z and its label up
    to +y (within 1e-5);
  - the tumble path is continuous and ends exactly at `q_rest(face)`.
- **On the board**, over serial as before: setup and roll captures of every
  type at 1, 3 and 6 dice (D100: 1 and 3 pairs), held dice and the cursor; a
  new permanent debug command `f` that captures one frame halfway through the
  next roll (a flag checked by `roll()`, so no input is read during the
  roll); roll timings for every type at the maximum count.

## Out of scope

Dice moving across the felt or colliding (physics), animation on the setup
screen, perspective projection, Wi-Fi or Bluetooth features.
