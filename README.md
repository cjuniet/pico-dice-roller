# Pico Dice Roller

A dice roller for the Raspberry Pi Pico (RP2040) with a Pimoroni
[Pico Display](https://shop.pimoroni.com/products/pico-display-pack)
(240×135 ST7789). It rolls one to six dice with a short tumbling animation
and anti-aliased rendering. You can hold some dice and reroll the rest.

| Setup | Roll (one die held, cursor on the last) |
|---|---|
| ![Setup screen](docs/setup.png) | ![Roll screen](docs/roll.png) |

## Controls

```
A  +--------------+  X
   |              |
B  +--------------+  Y
```

| Screen | A | B | X | Y |
|---|---|---|---|---|
| Setup | roll | roll | more dice | fewer dice |
| Roll | hold / release the selected die | reroll the dice that aren't held | next die | previous die |
| Roll (long press) | new hand: release all dice and roll them all | back to setup | | |

The dice count is kept in flash and survives a power cycle. The backlight
dims after 10 seconds without a button press, and the next press brightens it
again.

## Building

You need:

- [Pico SDK](https://github.com/raspberrypi/pico-sdk) 2.x, with its submodules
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

The firmware is written to `build/dice.uf2`.

## Flashing

Hold BOOTSEL while plugging the Pico in, then copy `build/dice.uf2` to the
`RPI-RP2` drive. Or use picotool:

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
  while the next frame is drawn into the other one. A roll runs at roughly
  65–90 fps, and drawing is the limit.
- **Anti-aliasing.** Rounded corners and pips are blended from 4×4-supersampled
  coverage masks, which are computed once and cached.
- **Felt background.** A dithered vertical gradient with a little noise,
  rendered once at startup.
- **Settings.** The dice count is stored in the flash sector at offset 256 KB,
  with a magic word and a check word. The write is refused if the firmware
  ever grows into that sector.
- **No tearing control.** The Pico Display doesn't connect the panel's sync
  signal, so frames can't be synchronised with the panel's refresh.
