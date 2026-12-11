# CLAUDE.md

Guidance for Claude Code in this repository. Keep it short: it loads in every session. Detail belongs in `BUILDING.md`, `plans/`, `firmware/CLAUDE.md` and the READMEs, linked from here.

## What this is

GNSS + IMU fusion firmware for a universal navigation unit: agriculture (AgOpenGPS / AgOpenWeb on a tractor), a GNSS survey pole, and a UAV. Don't design for the tractor only. `plans/` holds the design (index: `plans/README.md`), `firmware/` a first demo, tested on the bench but not yet end to end in a vehicle. Open work is in `TODO.md`, each item linking its plan.

- **MCU:** Raspberry Pi Pico 2 W (RP2350 + CYW43439), Pico SDK, bare metal on both cores (no RTOS, `plans/rtos-decision.md`), overclocked to 266 MHz (reasons in `firmware/CMakeLists.txt`). A plain Pico 2 is a build option with the W5500 always on (`plans/pico-variants-and-options.md`).
- **Standalone basics:** IMU (TM210, UART0, `plans/imu-tm210-config.md`; never send it calibration commands; or an ISM330DHCX on I2C0 on the same pins, found at boot, `plans/imu-ism330dhcx.md`) and GNSS (UM980 / UM982 or u-blox ZED-F9P, detected at boot on UART1 = the receiver's COM1, `plans/gnss-um98x-config.md`, `plans/gnss-ublox-f9p.md`). Barometer (BMP581), W5500 Ethernet, front camera unit, wheel speed and the pole's TF-Luna lidar are optional and may be missing at boot or run time. Configuration is over the web page only (`plans/web-config-server.md`).
- **Receiver rule:** the Pico uses only COM1 (commands, logs and RTCM in); never lock a receiver port (`CONFIG RXTYPE` risks bricking it). The MCU configures the receiver itself at boot.
- **Filter:** INSLIB `nav_suite` (`external/INSLIB`, our fork; `plans/inslib-nav-suite.md`). No heap, ~13 KB worst-case stack.
- **Outputs and links:** BLE NUS to SW Maps on the pole (`plans/rtcm-over-bluetooth.md`), `$PAOGI` on USB / UDP for AgOpenGPS, W5500 UDP (`plans/ethernet-w5500-agopenweb.md`; SPI0 GP16–21 are reserved for it), Wi-Fi web server (station, falling back to the open AP `OpenGINS`), and the unit's own NTRIP client over Wi-Fi or the W5500 (`plans/ntrip-client.md`).

## Core split (all firmware code)

- **Core 1:** only the INSLIB filter, in a plain loop that nothing preempts: one `nav_suite_update()` per IMU sample (800/s) popped from a core 0 queue; with no IMU sample for 50 ms it runs an IMU-less epoch every 50 ms so INSLIB drops to mode NONE (outputs then take `position_best()` in `firmware/core/position.c`). Publishes its outputs every 100 ms (20 or 50 ms while the NMEA stream runs faster than 10 Hz).
- **Core 0:** UART DMA, sensor parsers, BMP581, Bluetooth, Wi-Fi, RTCM forwarder. Separate non-blocking modules polled from the main loop, with queues or snapshots between them (shared with the Teensy port), not shaped for an RTOS.
- Take sample timestamps (`time_us_64()`) in the ISR / DMA-complete handler, not when processing.
- Filter hot path and timestamping ISRs live in SRAM (`__not_in_flash_func` or RAM sections); a whole-image `copy_to_ram` won't fit with Wi-Fi.

## Firmware rules

- `firmware/core/` is platform-free (shared with the Teensy 4.1 port, `plans/teensy41-aio-port.md`) and reaches hardware only through `core/port/`; no file there includes a Pico SDK, lwIP, TinyUSB or CYW43 header. `firmware/app/` is the Pico application (`main.c` core 0, `nav_core1.c` core 1), `firmware/drivers/` the Pico drivers. Read `firmware/CLAUDE.md` before adding or changing a module.
- **Every pin, bus instance and baud rate is in `firmware/app/board_pins.h`.** No other file names a GPIO number.
- After a build, `python firmware/tools/check_ram_path.py firmware/build/app.dis` must report nothing reachable from core 1 or the ISRs in flash. A new SDK/libc function on that path goes in `firmware/link/default_text_excludes.incl`; a new core 1 file in `APP_CORE1_SOURCES`. Core 0 builds at `-O2` (`APP_CORE0_OPT`), the core 1 path at `-O3`.
- Host tests: `wsl -d Ubuntu -- sh firmware/tools/run_host_tests.sh` (list and details in `BUILDING.md`, "Host tests").
- Field-log analysis: use the tools in `BUILDING.md`, "Log tools", rather than new scripts.

## Build (Windows PC)

Reload `Path`, `PICO_SDK_PATH`, `picotool_DIR`, `pioasm_DIR` from the User environment if the shell is stale.

```bash
cmake -S firmware -B firmware/build -G Ninja
ninja -C firmware/build
```

Output `firmware/build/app.uf2` / `app.elf`. All `-D` options (`PICO_BOARD`, `PLATFORM`, `GNSS_ANTENNA_MODE`, `WEB_MODE`, `WIFI_MODE`, `ETH_STACK`, `BLUETOOTH`, …) are in `BUILDING.md`, "Build options"; use a separate build folder per board. Flashing and debugging: `BUILDING.md`.

## Other parts of the repo

- `pi/`: Linux programs for the Pi, one folder each; `pi/flow/` is the optical-flow program (C++17, OpenCV / libcamera from OS packages, never submodules; `pi/flow/README.md`, `BUILDING.md`).
- `firmware/esp32p4_flow/`: optical flow on an ESP32-P4 (Waveshare ESP32-P4-ETH, OV9281 over MIPI CSI, PIE SIMD, `flow_link` over its Ethernet), a possible replacement for the front unit's SBC. Two ESP-IDF projects outside the Pico build; the Pico rules don't apply there. Read `firmware/esp32p4_flow/CLAUDE.md` first.
- `common/`: headers shared by firmware and Pi. `common/flow_link.h` is mirrored in `pi/flow/python/flow_link.py` and checked by tests on both sides: change both in one commit.
- `hardware/`: OpenSCAD parts, one folder each, dimensions in its `dims.scad` (shared sensors in `hardware/parts/sensors.scad`). After a change run the folder's `check.sh` and `export.sh` from Git Bash.
- `external/`: submodules and vendored references (`external/README.md`). `git submodule update --init --recursive` after checkout.

## Plans and docs

- Each plan starts with a **Context** section, cites datasheets by their `docs/` path, and links related plans. Update the table in `plans/README.md` when adding, renaming or shelving one.
- A hardware or architecture decision usually touches several plans (pin table in `rp2350-feasibility.md`, core split in `rtos-decision.md`, …): keep them consistent.
- Grep `plans/` for a PDF's path when moving it. Receiver firmware in `docs/firmware/unicore/` is flashed with UPrecise over COM3, never from the Pico.
- Figures marked "estimate, not yet measured" are unverified; don't present them as measured.
- The public repo (OpenGINS) lacks vendor PDFs, firmware images, bench records and some `external/` folders (`docs/NOT_INCLUDED.md`).

## Working cheaply

- Grep before reading; read large files by section (Grep the heading, then Read with offset/limit): `TODO.md`, `BUILDING.md`, `BUILD_HOSTS.private.md`, `firmware/MODULES.md` and the plans are long.
- No Explore / Plan subagents for work confined to files you can name; one Explore agent at most otherwise.
- Trim command output: `ninja ... | tail -30`, grep logs for errors, don't dump whole serial captures.
- Don't re-read a file after editing it; don't restate plans or diffs in replies.
