# renode-nanovna-bench

A window on the [Renode](https://renode.io) simulation of the NanoVNA-H4: the firmware exactly as
built for the unit runs on an emulated STM32F303, and the window shows its screen, gives it a jog
and a touch panel, and puts parts on its ports: a calibration kit, a piece of coax, an attenuator
or a filter.

The simulation itself is not here. It is the folder `nanovna-h4/` of a patched Renode,
[Elwimen/renode](https://github.com/Elwimen/renode) branch `nanovna-h4`: the Renode models of the
H4's chips (LCD, touch panel, Si5351, codec and what is on the ports, SD card, USB, flash), the
platform and `h4.resc`. [GrimoireVNA](https://github.com/Elwimen/GrimoireVNA), the firmware, has
that Renode as its submodule `third_party/renode`. This repository is only the window.

## Setup

With GrimoireVNA (its firmware, and Renode as its submodule):

```
git clone --recursive https://github.com/Elwimen/GrimoireVNA
git clone https://github.com/Elwimen/renode-nanovna-bench
(cd GrimoireVNA/third_party/renode && ./build.sh)      # needs the .NET 10 SDK, CMake, a C compiler
make -C GrimoireVNA/firmware                           # the firmware, as for the unit (arm-none-eabi-gcc)
pip install -r renode-nanovna-bench/requirements.txt
```

Or with Renode alone, for any NanoVNA-H4 firmware:

```
git clone --recursive -b nanovna-h4 https://github.com/Elwimen/renode
(cd renode && ./build.sh)
```

## Run

```
renode-nanovna-bench/bench.py                          # finds ../renode or ../GrimoireVNA/third_party/renode
renode-nanovna-bench/bench.py --renode-dir path/to/renode --elf firmware.elf --landscape --scale 2
```

`--elf` defaults to GrimoireVNA's `firmware/build/grimoire.elf` when the Renode checkout is its
submodule. `--landscape` is for firmware drawn landscape (NanoVNA-D and most others); GrimoireVNA is
portrait. `$RENODE_DIR` works as well as `--renode-dir`.

| Input | Does |
|---|---|
| left button on the screen | touch: press, drag, release |
| mouse wheel anywhere in the window, Up / Down | the jog's lever, one step per notch ("Reverse wheel" swaps it) |
| middle button, Enter, Space | the jog's push; hold for a long push (500 ms) |

The side panel:

- **PORT 1**: open, short, 50 / 75 / 100 ohm loads, or anything the port model takes, typed (`z 25 10`,
  `rlc 50 1e-6 100e-12`, `gamma 0.5 90`).
- **Between PORT 1 and PORT 2**: nothing, the coax as the thru, an attenuator, or a low pass, high
  pass or band pass filter (frequency, bandwidth, order 1 to 9, insertion loss). The filters are
  Butterworth LC ladders on 50 ohm, so S11 and S21 come with their phase.
- **Coax 15 cm**: on PORT 1 (the part at its far end) or on PORT 2.
- Zoom 1x to 3x, with a choice of scaler: Sharp (default), Scale2x (EPX), Smooth (Lanczos), Nearest.
- Pause, faster than real time, screenshot.

## How it works

Renode runs headless with its monitor on a local TCP port. The window drives it in 40 ms slices of
virtual time (`emulation RunFor`) and reads the screen between them (`spi1.bus.lcd DumpPicture`,
RGB565), so a jog push or a touch lasts a known virtual time however fast the host is. It is paced
to real time unless asked otherwise. The parts are set through the codec model
(`i2c1.codec Port0 / Between / BetweenLoss / Coax`). The flash storage and the SD card image are
`nanovna-h4/out/flash_storage.bin` and `out/sd.img` in the Renode checkout, kept between runs as on a
unit; Renode's log goes to `nanovna-h4/out/bench.log`.

## Licence

GPL v3 or later (see LICENSE).
