# external/

Third-party code and references. Check out the submodules with:

```bash
git submodule update --init --recursive
```

## Submodules

- `INSLIB`: the navigation filter, from our fork of `jnz/INSLIB` (branch `body-vel`). The fork adds one feature, the body-frame velocity input REQ-NAV-096 for optical flow and wheel odometry, and stays a fork with no pull request upstream; how to rebase it on a new upstream release is in `plans/inslib-nav-suite.md`, "Forked INSLIB". It has its own `Makefile`, tests, `coding_style.md` and requirement docs (`requirements/`). Plans cite its headers (`src/nav_suite.h`, `src/ins.h`) as the source of truth.
- `BMP5_SensorAPI`: Bosch BMP5 driver.
- `Adafruit_BMP5xx`: Adafruit's Arduino library for the BMP580/581/585, kept only as a usage reference for `firmware/drivers/bmp581` (setup order, oversampling/ODR/IIR settings, interrupt config in `src/Adafruit_BMP5xx.cpp` and `examples/`). It is not compiled: its `src/` carries its own copy of Bosch's `bmp5.c`, which would clash with `BMP5_SensorAPI`.
- `ioLibrary_Driver`: WIZnet's driver for the W5500 and its other Ethernet chips (MIT licence), kept as a reference for `firmware/drivers/w5500` (register access, socket commands, MACRAW frame read and write in `Ethernet/socket.c` and `Ethernet/W5500/`) and for the lwIP glue in `plans/pico-variants-and-options.md`. Not compiled: the firmware uses its own register driver.
- `CAM-OV9281RAW-V2`: INNO-MAKER's repo for the CAM-MIPI9281RAW-V2 (OV9281 global-shutter camera for the Raspberry Pi, bought for optical flow, `plans/optical-flow-aiding.md`): user manual PDF, trigger tools in `ov9281_libcamera/`, old drivers in `Legacy/`. Reference only, nothing here builds it.

## Vendored, not submodules

- `syd_dynamics`: a plain copy of SYD Dynamics' TransducerM examples and the TM210 and TM171 3D models (STEP; the TM171's core and baseboard also combined into one, by `hardware/front_unit/tm171_combine.py`). It is the EasyProfile protocol reference for the TM210 (see its `README.md`), and it is not compiled.
- `electrokit`, `raspberrypi`: vendor models and drawings used for the parts in `hardware/`.

The public repo (OpenGINS) leaves out `syd_dynamics`, `electrokit` and `raspberrypi` (`docs/NOT_INCLUDED.md`).
- `fatfs`: ChaN's FatFs R0.15a (BSD-style 1-clause licence, `LICENSE.txt`), from elm-chan.org (`ff15a.zip`, 2026-12-09), vendored rather than a submodule (no official git repository): `ff.c`, `ff.h`, `diskio.h`, `ffunicode.c`. Compiled into `firmware/drivers/sd_card`, which holds its `ffconf.h` and `diskio.c`. For the SD card log (`plans/sd-card-logging.md`).
