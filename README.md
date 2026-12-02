# Pico Dice Roller

A dice roller for the Raspberry Pi Pico 2 W (RP2350), or the original Pico
(RP2040), with a Pimoroni
[Pico Display](https://shop.pimoroni.com/products/pico-display-pack)
(240×135 ST7789). It rolls one to six D2 (coin), D4, D6, D8, D10, D12, D20,
D100, Fate dice or rock-paper-scissors, with a short tumbling animation and
anti-aliased rendering. You can hold some dice and reroll the rest.

| Setup (four D12) | Roll (one die held, cursor on the last) |
|---|---|
| ![Setup screen](docs/setup.png) | ![Roll screen](docs/roll.png) |

All the dice, as drawn on the display (D8 and up show their lowest and highest
faces; the highest face of a number die is red):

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

The D6 is a rounded square with pips. The numbered types are flat shapes: a
triangle for the D4, a diamond for the D8, a kite for the D10 and D100, a
pentagon for the D12 and a hexagon for the D20. Their highest face is shown in
red, and setup shows every die on it. A D100 rolls a single number from 1 to
100.

The other types use symbols, so nothing depends on a language. The D2 is a coin
showing 👍 or 👎. A Fate die (DF) shows +, − or a blank face, each a
third of the time. The rock-paper-scissors die shows the hand gestures ✊ ✋ ✌
(rock, paper, scissors). For these, setup shows the faces in turn.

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
default, and only runs on the chip it was built for. For another board, set
`PICO_BOARD` when configuring a new build directory, for example for the
original Pico:

```sh
cmake -B build-pico -G Ninja -DPICO_BOARD=pico
cmake --build build-pico
```

Use `pico2` for a Pico 2 without wireless. The wireless chip of the W boards
isn't used.

## Flashing

Hold BOOTSEL while plugging the Pico in, then copy `build/dice.uf2` to the
drive that appears (`RP2350` on a Pico 2, `RPI-RP2` on the original Pico). A
new board with nothing on it starts in BOOTSEL mode by itself. Or use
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
| `r` | restart |

After each roll, it prints the frame count and the drawing time per frame.

## How it works

- **Double-buffered DMA.** DMA sends one framebuffer to the display over SPI
  while the next frame is drawn into the other one. On the Pico 2 W a roll runs
  at about 120 fps: drawing a frame takes 3–4 ms, and sending it to the
  display is the limit. On the original Pico it runs at 65–90 fps, and drawing
  is the limit.
- **Anti-aliasing.** Rounded corners, pips and polygon dice are blended from
  coverage masks, which are computed once and cached. Polygon masks store full
  rows as spans, so only edge pixels are blended.
- **Numbers and symbols.** Digits come from the Hershey "sans" stroke font
  bundled with pimoroni-pico, drawn as thick round-ended strokes with
  anti-aliasing. The coin and rock-paper-scissors hands are bitmaps in
  `emoji.h`, scaled down to the die size on the Pico. All of these are built before the dice
  start tumbling.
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
  before die types existed loads as D6 with its count. The write is refused if the firmware
  ever grows into that sector.
- **No tearing control.** The Pico Display doesn't connect the panel's sync
  signal, so frames can't be synchronised with the panel's refresh.

## Credits

The coin and rock-paper-scissors hands are rendered from
[Noto Emoji](https://github.com/googlefonts/noto-emoji), Copyright 2013 Google
LLC, licensed under the
[SIL Open Font License 1.1](https://openfontlicense.org).
