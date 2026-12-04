# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

GNSS + IMU fusion firmware for a navigation unit meant to be universal: agricultural (AgOpenGPS / AgOpenWeb) on a tractor, a GNSS survey pole, and a UAV. Don't design for the tractor only. `plans/` holds the design. `firmware/` holds a first demo (sensor bring-up and INSLIB fused output, status on USB, Bluetooth LE to SW Maps on the survey pole, not yet tried with SW Maps). It builds and its parts have been tested on the bench, but not yet end to end in a vehicle. Host tests for the calibration, pole, speed, ground-point, `$PAOGI`, GGA / RMC / GST, RTCM, AgOpenGPS PGN, clock sync, front link, geoid, flow-link, front-IMU and JSON-writer code are in `firmware/tools/test_*.c`; `BUILDING.md` lists the commands.

The target system (see `plans/README.md` for the index):
- **MCU:** Raspberry Pi Pico 2 W (RP2350 + CYW43439), Pico SDK, bare metal, clocked at 266 MHz instead of the rated 150 MHz (core at 1.20 V, CYW43 PIO divider 3; the defines and their reasons are in `firmware/CMakeLists.txt`). FreeRTOS may come later on core 0 only (`plans/rtos-decision.md`). A plain Pico 2 (no radio) is a build option (`-DPICO_BOARD=pico2`) with the W5500 required and always on, serving the web pages over lwIP on the W5500 (`plans/pico-variants-and-options.md`).
- **The unit works standalone:** the basic configuration is the IMU and the GNSS receiver (plus the W5500 on a plain Pico 2). The barometer, the W5500 on a Pico 2 W, the front camera unit and wheel speed are options that may be missing at boot or at run time; configuration is over the web page only.
- **Sensors:** Unicore UM980 or UM982 GNSS on a ready-made module (USB-C = COM3 for a PC, COM1/COM2 UART pins, PPS, 5 V; 20 Hz binary logs on UART1 → COM1, PPS on a GPIO). The model is detected at boot; the antenna mode (single, or dual with GNSS heading on a UM982) is a compile-time default the web page can override, applied after a reboot (`plans/gnss-um98x-config.md`). Also a TM210 IMU (800 Hz raw data only on UART0 at 921600; the MCU configures it at boot, `plans/imu-tm210-config.md`, and never sends TM210 calibration commands), BMP581 barometer (100 Hz on I2C1, optional).
- **Filter:** INSLIB `nav_suite` (`external/INSLIB`). It needs no heap, all its state sits in `nav_suite_t`, and its worst-case stack is about 13 KB (`plans/inslib-nav-suite.md`).
- **Links:** BLE NUS to SW Maps on Android carries NMEA out (`$GNGGA` / `$GNRMC` / `$GNGST` of the pole tip at 10 Hz, the receiver's own GSA / GSV passed through at 1 Hz) and RTCM in; built on a Pico 2 W (`-DBLUETOOTH=on`, the default) and started at boot only on the survey pole platform. The web setting "NMEA on USB" (pole only) puts the same NMEA on the USB port instead of the status text, with RTCM from USB as a third correction source. Classic SPP is the fallback if SW Maps does not write RTCM to NUS (not written). Each CRC-checked RTCM frame goes to the receiver's COM1 on UART1, the same port that carries commands and logs (`plans/rtcm-over-bluetooth.md`). The Pico uses only COM1 (COM3 is the module's USB-C, left for a PC; COM2 goes to the Zero 2 W companion if fitted), and no receiver port is ever locked (`CONFIG RXTYPE` risks bricking it). The MCU configures the receiver itself at boot (`plans/gnss-um98x-config.md`).
- **Wi-Fi web server** for diagnostics and configuration (`plans/web-config-server.md`). During development it is always on and joins the network set by `-DWIFI_STA_SSID` as a station, falling back to the open access point `OpenGINS`; a production build (`-DWEB_MODE=switch`) starts Wi-Fi only when GPIO22 is pulled to GND at boot.
- **`$PAOGI` on USB:** on the tractor platform the USB port carries `$PAOGI` at 10 Hz for AgOpenGPS / AgOpenWeb, mixed in with the status text.
- **W5500 Ethernet** (code written, not yet tested with a module): the UDP channel for `$PAOGI` and RTCM from AgOpenWeb, on SPI0 (GP16–21), turned on with "Ethernet fitted" on the web config page (`plans/ethernet-w5500-agopenweb.md`). Don't assign those pins to anything else.

## Core split (applies to all firmware code)

- **Core 1:** only the INSLIB filter, in a plain loop with nothing that preempts it. It pops samples from a core 0 queue and makes one `nav_suite_update()` call per IMU sample (800/s); when no IMU sample has come for 50 ms it also runs an epoch without IMU every 50 ms, so INSLIB sees an IMU loss and stops (mode NONE) instead of its last solution staying published. While the filter is down the outputs take the receiver's position (`best_position()` in `main.c`). Every 100 ms it publishes its outputs for core 0 to read.
- **Core 0:** UART DMA, the sensor parsers, the BMP581 driver, Bluetooth (BTstack via `pico_cyw43_arch_threadsafe_background`) and the RTCM forwarder. Write this code as separate modules with queues between them, so a later move to FreeRTOS stays small.
- Take sample timestamps (`time_us_64()`) in the ISR or DMA-complete handler, not when the sample is processed. INSLIB handles measurement delay but needs accurate capture times.
- Put the filter's hot path and the timestamping ISRs in SRAM (`__not_in_flash_func` or RAM section placement) for deterministic timing. A whole-image `copy_to_ram` build won't fit once Wi-Fi is linked in (`plans/web-config-server.md`, "Memory layout").

## Firmware layout and build

- `firmware/CMakeLists.txt` is the project (board `pico2_w`, flash binary with the core 1 path in SRAM through the linker override in `firmware/link/`; stdio on USB only, because UART0 is the TM210). After a build, `python firmware/tools/check_ram_path.py firmware/build/app.dis` (run from the repo root; it defaults to `build/app.dis`, relative to `firmware/`) must report nothing reachable from core 1 or the ISRs in flash; when core 1 starts calling a new SDK or libc function, add its file to `firmware/link/default_text_excludes.incl`.
- `firmware/app/` holds the application (`main.c` is core 0, `nav_core1.c` the filter on core 1) and `firmware/drivers/` the drivers, one static library each. `firmware/CLAUDE.md` describes every module and driver and the driver pattern; read it before adding or changing a module if it hasn't loaded yet.
- For barometer / height work on a field log, use the tools in `BUILDING.md`, "Log tools", rather than writing new scripts: `field_log_1s.py` (1 s rows), `baro_night_plot.py`, and the INSLIB replay (`inslib_replay.c` / `.sh` / `_plot.py`).
- **Every pin, bus instance and baud rate is in `firmware/app/board_pins.h`.** No other file names a GPIO number; drivers get their pins through their config structs.

Build on the Windows PC (reload `Path`, `PICO_SDK_PATH`, `picotool_DIR` and `pioasm_DIR` from the User environment first if the shell is stale):

```bash
cmake -S firmware -B firmware/build -G Ninja
ninja -C firmware/build
```

The output is `firmware/build/app.uf2` (and `app.elf` for SWD). `-DPICO_BOARD=pico2` builds for a plain Pico 2 (no CYW43, Ethernet always on, the web pages on the W5500 through lwIP; use its own build folder such as `firmware/build-pico2`). The GNSS antenna mode defaults to single; add `-DGNSS_ANTENNA_MODE=dual` to the cmake line for a UM982 with two antennas. `-DPLATFORM=pole` (default, with an antenna height of 2 m, `APP_ANT_HEIGHT_M`), `tractor`, `multirotor` or `fixed_wing` sets when the GNSS course counts as a heading for the magnetometer calibration; the web page can override it (at reboot). The web server is on by default (`-DWEB_MODE=always`, joins the network named by `-DWIFI_STA_SSID`, open unless `-DWIFI_STA_PASSWORD` is set); `-DWEB_MODE=switch` starts it only when GPIO22 is pulled to GND at boot; `-DWEB_MODE=off` builds without Wi-Fi (Bluetooth still starts on the pole; `-DBLUETOOTH=off` leaves it out). `-DWIFI_MODE=auto` (default) falls back to the open AP `OpenGINS` (192.168.4.1) when the station hasn't joined within 30 s of boot and stays there until reboot; `sta` never starts the AP, `ap` runs it from boot. Its code is in `firmware/app/web/` with `firmware/app/lwipopts.h`; the AP's DHCP/DNS servers are vendored in `firmware/drivers/ap_servers/`. Flashing, debugging, the host tests and builds on small hosts are in `BUILDING.md`.

## Pi-side code and shared headers

- `pi/flow/`: optical flow on a Raspberry Pi with the OV9281 camera, sent to the Pico (`pi/flow/README.md`, `plans/optical-flow-aiding.md`). C++17 with CMake; OpenCV and libcamera come from the OS packages (`libopencv-dev`, `libcamera-dev`), never as submodules. Build with `cmake -S pi/flow -B pi/flow/build -G Ninja` and `ninja -C pi/flow/build`, test with `pi/flow/build/test_flow`, `pi/flow/build/test_tfluna` (the TF-Luna rangefinder's reader) and `pi/flow/build/test_tm171` (the TM171 reader and the de-rotation on the front camera unit), all in `pi/flow/`. `pi/flow/python/` is the first Python version, kept as the reference. Linux code for the Pi goes under `pi/`, one folder per program. Clone on the Pi without `--recursive`; it needs no submodule.
- `common/`: headers shared by the Pico firmware and the Pi code. `common/flow_link.h` is the flow link format (flow from the Pi; over UDP also the Pico's clock sync requests and the unit's replies), used by the C++ program directly; `pi/flow/python/flow_link.py` mirrors it, and `firmware/tools/test_flow_link.c`, `pi/flow/tests/test_flow.cpp` and `pi/flow/python/test_flow_link.py` all check the same example frames, so change both sides in one commit.
- `hardware/`: 3D-printed parts in OpenSCAD (2021.01 on the PC, `winget install OpenSCAD.OpenSCAD`), one folder per part, all dimensions in its `dims.scad` with their sources. `hardware/front_unit/` is the front camera unit's bench box (ROCK 4SE), `hardware/front_unit_pi5/` the closed v2 box for the Raspberry Pi 5 with the EKM002 power HAT, stacked above the sensors; both include the sensor dimensions in `hardware/parts/sensors.scad`. Run a folder's `check.sh` (clearances) and `export.sh` (STLs, STEP copies through `hardware/tools/stl2step.py` when Python has OCP, and pictures) from Git Bash after a change. Vendor models and drawings used for them are in `external/electrokit/` and `external/raspberrypi/` (not in the public export).

## Submodules

```bash
git submodule update --init --recursive
```

- `external/INSLIB`: the navigation filter, from our fork of `jnz/INSLIB` (branch `body-vel`). The fork adds one feature, the body-frame velocity input REQ-NAV-096 for optical flow and wheel odometry, and stays a fork with no pull request upstream; how to rebase it on a new upstream release is in `plans/inslib-nav-suite.md`, "Forked INSLIB". It has its own `Makefile`, tests, `coding_style.md` and requirement docs (`requirements/`). Plans cite its headers (`src/nav_suite.h`, `src/ins.h`) as the source of truth.
- `external/BMP5_SensorAPI`: Bosch BMP5 driver.
- `external/Adafruit_BMP5xx`: Adafruit's Arduino library for the BMP580/581/585, kept only as a usage reference for `firmware/drivers/bmp581` (setup order, oversampling/ODR/IIR settings, interrupt config in `src/Adafruit_BMP5xx.cpp` and `examples/`). It is not compiled: its `src/` carries its own copy of Bosch's `bmp5.c`, which would clash with `external/BMP5_SensorAPI`.

- `external/ioLibrary_Driver`: WIZnet's driver for the W5500 and its other Ethernet chips (MIT licence), kept as a reference for `firmware/drivers/w5500` (register access, socket commands, MACRAW frame read and write in `Ethernet/socket.c` and `Ethernet/W5500/`) and for the lwIP glue planned in `plans/pico-variants-and-options.md`. Not compiled: the firmware uses its own register driver.
- `external/CAM-OV9281RAW-V2`: INNO-MAKER's repo for the CAM-MIPI9281RAW-V2 (OV9281 global-shutter camera for the Raspberry Pi, bought for optical flow, `plans/optical-flow-aiding.md`): user manual PDF, trigger tools in `ov9281_libcamera/`, old drivers in `Legacy/`. Reference only, nothing here builds it.

Not a submodule: `external/syd_dynamics` is a plain vendored copy of SYD Dynamics' TransducerM examples and the TM210 and TM171 3D models (STEP; the TM171's core and baseboard also combined into one, by `hardware/front_unit/tm171_combine.py`). It is the EasyProfile protocol reference for the TM210 (see its `README.md`), and it is not compiled. `temp/` is git-ignored scratch space.

## Plans and docs

- Each plan in `plans/` starts with a **Context** section, cites datasheets by their path in `docs/`, and links related plans by relative link. When adding, renaming or shelving a plan, update the table in `plans/README.md` (shelved plans go under "On hold").
- A hardware or architecture decision usually touches several plans (for example, the pin/UART table in `rp2350-feasibility.md`, the core split in `rtos-decision.md` and the companion plans). Keep them consistent.
- PDFs live in `docs/datasheets/` (component datasheets) and `docs/` (manuals and guides, e.g. the Unicore N4 commands manual). Grep `plans/` for a PDF's path when moving it.
- `docs/firmware/unicore/` holds UM980 / UM982 receiver firmware (`.pkg`, latest build per model) with release notes and English translations in its `README.md`. It is flashed with UPrecise over the module's USB-C (COM3), never from the Pico.
- Open work items are kept in `TODO.md` at the repo root, each linking to the plan that holds the details.
- Figures marked "estimate, not yet measured" in the plans are unverified. Don't present them as measured.
- The public repo (OpenGINS) does not carry the vendor PDFs, the receiver firmware images, the bench records in `docs/` or `external/syd_dynamics`; `docs/NOT_INCLUDED.md` lists what the plans cite. Don't assume those paths exist there.
