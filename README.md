# Pico Dice Roller

A dice roller for the Raspberry Pi Pico 2 W (RP2350) with a Pimoroni
[Pico Display](https://shop.pimoroni.com/products/pico-display-pack)
(240×135 ST7789). It rolls one to six D2 (coin), D4, D6, D8, D10, D12, D20,
D100, Fate dice or rock-paper-scissors as real 3D dice: they tumble, then come
to rest with the rolled face towards you. You can hold some dice and reroll
the rest.

For the original Pico (RP2040), use the `v1-flat` tag: the same dice drawn
flat, without 3D.

| Setup (four D20) | Roll (one die held, cursor on the last) |
|---|---|
| ![Setup screen](docs/setup.png) | ![Roll screen](docs/roll.png) |

All the dice at rest, as drawn on the display. D8 and up show their lowest and
highest faces, and Fate and rock-paper-scissors one face per symbol (each
symbol is on two faces of the cube). The highest face of a number die is red:

![All dice types and their faces](docs/dice.png)

## Controls

```
A  +--------------+  X
   |              |
B  +--------------+  Y
```

| Screen | A | B | X | Y |
|---|---|---|---|---|
| Setup | next die type | roll | more dice | fewer dice |
| Setup (long press) | previous die type | | | |
| Roll | hold / release the selected die | reroll the dice that aren't held | next die | previous die |
| Roll (long press) | new hand: release all dice and roll them all | back to setup | | |

Each type is its real solid: a tetrahedron for the D4, a cube with pips for
the D6, an octahedron for the D8, a pentagonal trapezohedron for the D10, a
dodecahedron for the D12 and an icosahedron for the D20. They are numbered like
real dice: opposite faces add up to the number of faces plus one, and 6 and 9
are dotted from the D8 up. The highest face is shown in red, and setup shows
every die on it.

A D100 is a pair, as at the table: a tens die (00 to 90) and a units die (0 to
9), with 00 and 0 reading as 100. Each pair takes two places, so a hand has up
to three D100s; holding and the cursor act on the whole pair.

The other types use symbols, so nothing depends on a language. The D2 is a coin
showing 👍 or 👎, and it flips end over end. A Fate die (DF) is a cube with two
+, two − and two blank faces. The rock-paper-scissors die is a cube with each
of the hand gestures ✊ ✋ ✌ (rock, paper, scissors) on two faces. For these,
setup shows the faces in turn.

The dice count and type are kept in flash and survive a power cycle. The backlight
dims after a minute without a button press, and the next press brightens it
again. After five minutes the screen goes off (stand-by: backlight off, panel
asleep). The next press only wakes it, so nothing changes while the screen was
dark.

## Building

You need:

- [Pico SDK](https://github.com/raspberrypi/pico-sdk) 2.x (tested with 2.3.1),
  with its `lib/tinyusb` submodule; the wireless submodules aren't needed
- [pimoroni-pico](https://github.com/pimoroni/pimoroni-pico)
- CMake, Ninja and the Arm GNU toolchain (`arm-none-eabi-gcc`)
- [picotool](https://github.com/raspberrypi/picotool), optional, for flashing
  from the command line

The SDK is looked up at `~/.pico-sdk/sdk`, or wherever `PICO_SDK_PATH` points.
pimoroni-pico is looked up next to the SDK (`~/.pico-sdk/pimoroni-pico`), or
wherever `PIMORONI_PICO_PATH` points.

On macOS with Homebrew:

```sh
brew install cmake ninja picotool
brew install --cask gcc-arm-embedded
```

Then build:

```sh
cmake -B build -G Ninja
cmake --build build
```

The firmware is written to `build/dice.uf2`. It is built for the Pico 2 W by
default; for a Pico 2 without wireless, configure with `-DPICO_BOARD=pico2`.
The wireless chip of the W boards isn't used. Configuring for the original
Pico stops with an error pointing to the `v1-flat` tag, and the build fails if
the firmware would grow into the sector where settings are saved.

The 3D maths, the die models, the face labels and the renderer have tests that
run on the computer, not the Pico (they need a C++17 compiler and pimoroni-pico
for the font data):

```sh
cmake -S tests -B build-tests -G Ninja
cmake --build build-tests
ctest --test-dir build-tests
```

## Flashing

Hold BOOTSEL while plugging the Pico in, then copy `build/dice.uf2` to the
drive that appears (`RP2350`). A new board with nothing on it starts in
BOOTSEL mode by itself. Or use
picotool:

```sh
picotool load -x build/dice.uf2
```

Once the firmware is running, you don't need the BOOTSEL button again.
Opening the USB serial port at 1200 baud reboots the Pico into BOOTSEL mode,
which is a Pico SDK feature.

## Serial debug commands

The firmware listens on USB serial (115200 baud) for one-character commands:

| Command | Action |
|---|---|
| `a` `b` `x` `y` | press a button |
| `A` `B` `X` `Y` | long-press a button |
| `c` | dump the screen as big-endian RGB565, base64-encoded, between `BEGIN cap` and `END` |
| `f` | dump one frame halfway through the next roll, in the same format |
| `r` | restart |

After each roll, it prints the frame count and the average and maximum drawing
time per frame, and for D100 the results (`d100: 37 100 4`).

## How it works

- **Double-buffered DMA.** DMA sends one framebuffer to the display over SPI
  while the next frame is drawn into the other one. Sending takes about 8 ms,
  so a roll runs at up to about 120 fps; with six dice it runs at 85 to 120 fps
  depending on the type (drawing a frame takes 4.5 to 12 ms).
- **Fair rolls.** The results are drawn at random first. Each die then gets a
  random spin axis and amount, and its orientation is worked out backwards
  from its result: it slows smoothly to rest with that face towards you, so
  the animation never affects the outcome (`models.cpp`: `rest_orientation`,
  `tumble_at`).
- **3D renderer** (`render3d.cpp`). Every die is convex and drawn without
  perspective, so drawing only the faces that point towards the viewer is
  enough: no depth buffer, no sorting. Each face is flat-shaded by a fixed light
  and filled row by row; the die's outline is anti-aliased, while edges between
  two visible faces are not, so no felt shows through. The view is tilted
  slightly, so a die at rest still shows the edges of its neighbouring faces.
- **Face labels.** Numbers, pips, +, − and the hands are drawn once per die
  type into greyscale images (48, 24 and 12 px tall) and mapped onto each face
  with its position and rotation, smoothed, clipped to the face, and faded out
  as the face turns away.
- **Numbers and symbols.** Digits come from the Hershey "sans" stroke font
  bundled with pimoroni-pico, drawn as thick round-ended strokes with
  anti-aliasing. The coin and rock-paper-scissors hands are bitmaps in
  `emoji.h`.
- **Emoji bitmaps.** `emoji.h` is generated, and committed so building needs
  neither Python nor the font. To regenerate it, download `NotoEmoji[wght].ttf`
  from [google/fonts](https://github.com/google/fonts/tree/main/ofl/notoemoji)
  and run `python3 tools/gen_emoji.py path/to/NotoEmoji[wght].ttf > emoji.h`
  (needs Pillow).
- **Felt background.** A dithered vertical gradient with a little noise,
  rendered once at startup.
- **Settings.** The dice count and type are stored in the flash sector at
  offset 256 KB, with a magic word and check words. Each type has a fixed id,
  so adding types never changes what a saved setting means. A record from
  before die types existed loads as D6 with its count, and a saved D100 count
  above 3 loads as 3. The build fails if the firmware would grow into that
  sector, and the write is refused if it ever did.
- **No tearing control.** The Pico Display doesn't connect the panel's sync
  signal, so frames can't be synchronised with the panel's refresh.

## Credits

The coin and rock-paper-scissors hands are rendered from
[Noto Emoji](https://github.com/googlefonts/noto-emoji), Copyright 2013 Google
LLC, licensed under the
[SIL Open Font License 1.1](https://openfontlicense.org).
