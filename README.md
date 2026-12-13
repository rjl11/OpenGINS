# OpenGINS

[![build](https://github.com/rjl11/OpenGINS/actions/workflows/build.yml/badge.svg)](https://github.com/rjl11/OpenGINS/actions/workflows/build.yml)

**Open GNSS and Inertial Navigation System.**

OpenGINS is GNSS and IMU fusion firmware for a navigation unit meant to be universal: an agricultural unit for a tractor (AgOpenGPS / AgOpenWeb), a GNSS survey pole, and a UAV. The design is one hardware set and one filter for all three; the platform setting picks how the sensors are used.

The unit combines a Unicore UM980 / UM982 or u-blox ZED-F9P GNSS receiver, a TM210 IMU (or an ISM330DHCX), a BMP581 barometer and optional optical-flow speed in the [INSLIB](https://github.com/jnz/INSLIB) `nav_suite` filter. Wheel speed pulses are captured and logged but not fused yet (see [plans/wheel-odometry-aiding.md](plans/wheel-odometry-aiding.md)). It runs on two RP2350 boards in bare metal, joined by a UART link ([plans/coprocessor-split.md](plans/coprocessor-split.md)):

- **Main unit, a plain Raspberry Pi Pico 2:** the sensors, the filter (core 1), the SD card log and the USB port (core 0).
- **Network coprocessor, a Pico 2 W:** the web page, Wi-Fi, the optional W5500 Ethernet, Bluetooth LE, the NTRIP client, the NTP server, the network console and the firmware update of both boards. The main unit has no network code; the coprocessor passes the outputs, corrections and pages across the link.

The firmware also reports the height above sea level (RH 2000) next to the ellipsoid height, using Lantmäteriet's SWEN17_RH2000 geoid model cut to an area around the RTK base, so this works in Sweden only; elsewhere the receiver's own geoid is used. See [Geoid heights](#geoid-heights).

## Status

Work in progress. The pair of boards is the one build. It builds and passes the host tests, including the link protocol's, but has not yet run on the bench; the bench results below and in the plans are from the earlier one-board unit, a single Pico 2 W that did everything. On that unit these parts were tested on the bench: sensor bring-up, the filter's output, the web page, and the wheel-speed pulse capture. The optical-flow path has run live with a camera on the bench (the front camera unit's velocity reaching the filter at 10 Hz, standing still), not yet in motion. The whole system has not yet been tested end to end in a vehicle. Open items are listed in [TODO.md](TODO.md).

GitHub Actions, on each push to `main` and each pull request:

- builds the pair (`app.uf2` for the main unit, `coproc.uf2` for the coprocessor);
- checks that the core 1 path and the ISRs run from SRAM;
- runs the host-side C tests in `firmware/tools/`, which cover the filter wrapper, the sensor and receiver parsers, the outputs, the links and the settings.

[BUILDING.md](BUILDING.md) lists the configurations, the tests and the commands.

## Hardware

| Part | Role | Interface |
|---|---|---|
| Raspberry Pi Pico 2 | Main unit: sensors, filter, SD log, USB | — |
| Raspberry Pi Pico 2 W | Network coprocessor: Wi-Fi, Bluetooth LE, web page, W5500 | Link to the main unit: UART with RTS/CTS on main GP16–19 (coprocessor GP0–3), a sync line (GP21 → GP4) and its reset (GP20 → `RUN`) |
| Unicore UM980 or UM982 | GNSS receiver, 20 Hz logs, PPS (to both boards: main GP6, coprocessor GP5 for the NTP server) | UART1 to COM1 (commands, logs and RTCM); USB-C is COM3 for a PC |
| or u-blox ZED-F9P (simpleRTK2B Budget) | GNSS receiver, single antenna, 10 Hz, time pulse | UART1 to the board's UART1; its USB is left for a PC |
| TM210 | IMU, 800 Hz raw data (a TM171 takes the same configuration; checked over USB on the bench only, [plans/imu-tm210-config.md](plans/imu-tm210-config.md)) | UART0 at 921600 |
| or ISM330DHCX (Adafruit breakout) | IMU, 833 Hz, no magnetometer; a cheaper roof IMU, found at boot on the TM210's pins. Written and host-tested, not yet run on hardware ([plans/imu-ism330dhcx.md](plans/imu-ism330dhcx.md)) | I2C0, FIFO interrupt on INT1 |
| BMP581 | Barometer, 100 Hz | I2C1 |
| TF-Luna lidar | Survey pole without a rod: measures the pole length (optional) | I2C1 |
| W5500 Ethernet module | `$PAOGI` and RTCM for AgOpenWeb, the web page, the NTRIP client, the NTP server and the network console (optional) | On the coprocessor: SPI1, GP10–15 |
| Front camera unit: Raspberry Pi with OV9281 camera, TM171 IMU, TF-Luna | Optical flow and a second IMU (optional) | UDP over Ethernet or Wi-Fi, or USB (a PIO UART input is written but untested) |
| Wheel or radar pulse input | Ground speed (optional) | Two speed inputs |
| microSD card module | Field log without a host (optional; written, not yet run on a card) | On the main unit: SPI1 |

The wiring of both boards is drawn in [docs/wiring-coproc.svg](docs/wiring-coproc.svg). The main unit's GPIO assignments are all in [`firmware/app/board_pins.h`](firmware/app/board_pins.h), the coprocessor's in [`firmware/coproc_pico/board_pins.h`](firmware/coproc_pico/board_pins.h). No other file names a pin number.

The earlier one-board builds (one Pico 2 W doing everything, or a plain Pico 2 with the W5500, `-DAPP_ROLE=all`) are still in the tree but not maintained for now ([plans/pico-variants-and-options.md](plans/pico-variants-and-options.md)).

## How it works

The main unit configures the GNSS receiver and the IMU itself at boot, so neither needs setting up with a PC tool first. It detects whether a UM980, a UM982 or a ZED-F9P is fitted, checks the receiver's settings and writes the logs, rates and antenna mode when they differ ([docs/gnss.md](docs/gnss.md), [plans/gnss-um98x-config.md](plans/gnss-um98x-config.md), [plans/gnss-ublox-f9p.md](plans/gnss-ublox-f9p.md)). The antenna mode (single, or dual with GNSS heading on a UM982) is a build default that the web page can override, applied after a reboot. The receiver's ports are never locked. The TM210 is set to send raw data at 800 Hz on UART0 at 921600 ([plans/imu-tm210-config.md](plans/imu-tm210-config.md)); the Pico never sends it calibration commands, because they only affect the TM210's own fused outputs, which aren't used. With no TM210 answering, the Pico looks for an ISM330DHCX on I2C0 on the same pins and sets it up instead; it has no magnetometer, so the heading then comes from the GNSS course once moving, or from a dual antenna.

The ZED-F9P works on HPG 1.13 (what AgOpenGPS boards usually run) and on HPG 1.51 (recommended). The Pico drops NavIC messages on their way to an F9P, which on 1.13 would otherwise keep it from using a base that sends them. A firmware update erases the F9P's configuration; the Pico writes it again at the next boot. [docs/gnss.md](docs/gnss.md) has the details.

The INSLIB filter runs on core 1 at the IMU rate: one update per IMU sample, 800 times a second (833 with the ISM330DHCX). Core 1 publishes its solution (position, velocity, attitude) to core 0 every 100 ms, so the navigation outputs get it at 10 Hz: `$PAOGI` on USB, and NMEA over Bluetooth and `$PAOGI` over UDP, which the main unit hands to the coprocessor over the link. An NMEA stream (GGA, RMC, GST) on USB or Ethernet can run at 1 to 50 Hz (web page, "NMEA output"); above 10 Hz core 1 publishes every 50 or 20 ms, and the positions between GNSS epochs come from the INS. The text status report on USB and `/status.json` on the web server update once a second. The publish period is `NAV_PUBLISH_PERIOD_US` in [`firmware/core/nav_api.h`](firmware/core/nav_api.h).

## Repository layout

| Path | Contents |
|---|---|
| `firmware/` | Pico firmware: `core/` (platform-free code shared with the planned Teensy 4.1 port: the filter logic, settings, calibration, outputs, web requests, and in `core/drivers/` the TM210, UM980 / UM982 and ZED-F9P drivers), `core/link/` (the main unit ↔ coprocessor link: framing, retransmits, messages), `port/pico/` (the Pico side of `core/port/`), `app/` (main loop on core 0, core 1's loop around the filter, the link's services, web server, pins), `coproc_pico/` (the Pico 2 W coprocessor's firmware), `link_bench/` (a link test firmware), `drivers/` (Pico SDK drivers: UART DMA, BMP581, TF-Luna, pulse input, flow I/O, W5500, the access point's DHCP/DNS servers, the INSLIB build), `tools/` (host tests, logging and decoding scripts), `link/` (linker override that puts the filter in SRAM) |
| `pi/flow/` | Optical-flow program for the Raspberry Pi (C++17, C++20 for the libcamera build; OpenCV and libcamera from the OS). `python/` is the first version, kept as a reference |
| `hardware/` | 3D-printed parts in OpenSCAD: the front camera unit's boxes, with their dimensions, clearance checks and STL export |
| `geoid/` | Source geoid grid SWEN17_RH2000 (Lantmäteriet, CC0) and its README |
| `common/` | Headers shared by the Pico and the Pi, such as the flow link format `flow_link.h` |
| `plans/` | Design documents, one per topic. The index is [plans/README.md](plans/README.md) |
| `docs/` | User guides (Status, Details, settings, GNSS, calibration), web screenshots, and the datasheets, receiver manuals and receiver firmware builds the plans cite (the public repo leaves those out and lists them in `docs/NOT_INCLUDED.md`) |
| `external/` | Git submodules: INSLIB (the filter, our fork, branch `body-vel`, which adds the body-frame velocity input the optical flow uses), the Bosch BMP5 driver API, and reference copies of the Adafruit BMP5 library, WIZnet's ioLibrary (W5500) and the OV9281 camera repository; and ChaN's FatFs, vendored, for the SD card log. [external/README.md](external/README.md) lists them |
| `BUILDING.md` | Building, flashing, testing, and the rules for the code |
| `CLAUDE.md` | Guidance for working on the code with Claude Code: architecture, core split, layout, conventions |
| `TODO.md` | Open work items, each linked to its plan |

## Getting the code

```bash
git clone https://github.com/rjl11/OpenGINS.git
cd OpenGINS
git submodule update --init --recursive
```

The Raspberry Pi needs no `--recursive`: the flow program does not use a submodule.

## Build

You need the Pico SDK 2.3.1 (`PICO_SDK_PATH` set), Ninja, CMake and an Arm GCC toolchain.

```bash
cmake -S firmware -B firmware/build -G Ninja
ninja -C firmware/build
```

The build makes both images: `firmware/build/app.uf2` for the main unit (Pico 2) and `firmware/build/coproc.uf2` for the coprocessor (Pico 2 W), plus `partition_table.uf2`, the same for both, for the update over the network. The first time, on each board over USB, install the partition table, then that board's image: copy `partition_table.uf2` to the BOOTSEL drive, wait for the drive to come back, and copy `app.uf2` or `coproc.uf2` (or use `picotool`, see [BUILDING.md](BUILDING.md), "Partition table, once per unit"). After that, updates can go over the network (below). Each release on GitHub has the three files (`-main`, `-coproc`, `-partition-table`). An image built for the update doesn't start after an SWD write, so build with `-DOTA=off` (main unit) or `-DCOPROC_OTA=off` (coprocessor) for SWD debugging. [BUILDING.md](BUILDING.md) has the build options (antenna mode, platform, Wi-Fi), the SRAM check to run after each build, flashing and debugging over SWD, the host tests, the Raspberry Pi optical-flow program, and the geoid table for another area.

## Use

- **Web page.** The coprocessor serves it. It joins the network named by `WIFI_STA_SSID`, and the main unit's USB status (`WIFI` line) shows its address. It is also reachable as `opengins.local`. If it cannot join within 30 s, it opens the access point `OpenGINS` at 192.168.4.1. With the W5500 fitted, the page is also on the Ethernet address. If the main unit stops answering on the link, the status page says so.
- **Settings.** The Config tab of the web page sets up the unit; [docs/settings.md](docs/settings.md) explains each setting. The IMU learns its calibration in the background; [docs/calibration.md](docs/calibration.md) explains the Calibration tab.
- **Status.** The Status and Details tabs show the unit's state, explained in [docs/status.md](docs/status.md). `/status.json` gives the live state of the sensors, the filter and the receiver. The ellipsoid height comes with `h_geoid_m` (RH 2000 height) and `geoid_model` (which geoid was used).
- **RTK corrections.** The receiver takes RTCM from AgOpenWeb over Ethernet, from SW Maps over Bluetooth, from a phone on USB, or from the unit's own NTRIP client, which connects to a caster (or a base's plain TCP stream) over the Wi-Fi network or the W5500 on a Pico 2 W, and over the W5500 on a plain Pico 2. The **source** setting picks one, or takes the first that delivers. Run over Wi-Fi on a bench Pico 2 W with a base's TCP stream; the W5500 path is written and host-tested, not yet run; see [plans/ntrip-client.md](plans/ntrip-client.md) and [docs/settings.md](docs/settings.md).
- **Time server.** The unit is an NTP server on UDP 123 over Wi-Fi and Ethernet, for computers in the field with no internet (the front camera unit, a tablet, a UAV companion computer). The coprocessor serves it, with the receiver's PPS wired to its GP5. Its time comes from that PPS: stratum 1 once the PPS and a fix give the time, "unsynchronised" before. On the access point `OpenGINS`, DHCP hands out 192.168.4.1 as the NTP server. On by default; the **NTP server** setting switches it off. So far tested on the bench without a GNSS fix only; see [plans/ntp-server.md](plans/ntp-server.md).
- **Firmware update.** With the unit on a station network or the W5500 (it is refused over the open access point), choose the main unit's `app.uf2` under "Firmware update" at the bottom of the config page, or run `python firmware/tools/ota_upload.py opengins.local firmware/build/app.uf2`; the coprocessor passes it on over the link. The coprocessor's own `coproc.uf2` goes to `/update_co`: `curl --data-binary @firmware/build/coproc.uf2 http://opengins.local/update_co`. The new image goes into the flash partition not running, and the board reboots into it. It keeps the new image once its main loop has run for 4 s and the other board has answered on the link; if the image faults or hangs before then, the previous one boots again. Settings and calibration stay. The output stops for about half a minute. On the one-board unit, one update and a reboot ran on the bench over Wi-Fi; the pair's update is not yet tested. See [plans/ota-update.md](plans/ota-update.md).
- **Network console.** TCP port 9900 on the coprocessor's address, over Wi-Fi (station or the access point) or the W5500, carries the same stream as the main unit's USB port, in both directions: the status text, the commands, the field log, NMEA mode and RTCM in. Use it when no cable is in reach: `nc <address> 9900` or PuTTY (raw) for the text. One client at a time; a new connection replaces the old one. No password, like the web page. On by default (setting **Network console**). Run over Wi-Fi on the bench on the one-board unit; not yet on the pair. See [plans/network-serial-port.md](plans/network-serial-port.md).
- **Field logs.** Send `log on` on the USB port or the network console to record every sensor, the filter output and the flow link as binary records. Record them with `firmware/tools/field_log.py record`, which takes a COM port or `socket://opengins.local:9900`. The log is one for both: `log off` from either ends it. An SD card log is partly implemented: with a microSD module on SPI1 and the web setting **SD log** on, the unit writes the same records plus the raw IMU and receiver bytes and the RTCM it receives, with no host attached. The code builds for both boards but has not yet run on a card; see [plans/sd-card-logging.md](plans/sd-card-logging.md).

### Web pages

Screenshots from a unit on a survey pole with an RTK fix.

| Start page (phone view) | Configuration |
|---|---|
| <img src="docs/screenshots/web-index.png" width="300" alt="Start page: GNSS fix, filter mode, position and sensor tiles"> | <img src="docs/screenshots/web-config.png" width="500" alt="Configuration page: antenna position, platform, sensors, optical flow, filter tuning, Wi-Fi"> |

| Details (`/status.json`) | IMU calibration |
|---|---|
| <img src="docs/screenshots/web-status.png" width="400" alt="Details page: every status field of the sensors, filter and position"> | <img src="docs/screenshots/web-calib.png" width="500" alt="Calibration page: gyro bias, accelerometer, magnetometer, gyro matrix and pole axis"> |

## Survey pole without a rod

On the survey pole, the web setting "pole length from: lidar (rodless)" replaces the rod with a TF-Luna lidar mounted under the antenna and looking down the pole axis. Its range, plus the lidar offset, becomes the pole length, live, so the unit can be held by hand and the output (NMEA to SW Maps) is the spot the beam hits, tilt-compensated. It is meant for GIS mapping at 5–10 cm, not survey work. Without a good range or a good enough attitude no position is sent, so a wrong point can't be logged. Written and host-tested, not yet tried with the sensor; see [plans/rodless-pole.md](plans/rodless-pole.md).

## AgOpenGPS

With the platform set to tractor (`-DPLATFORM=tractor`, or on the web config page followed by a reboot), the main unit sends `$PAOGI` sentences on its USB serial port at 10 Hz. Point AgIO (AgOpenGPS) at the main unit's COM port as the GPS source. The USB port also carries the status report as text lines; readers skip lines that don't start with `$`.

With a W5500 fitted on the coprocessor ("Ethernet fitted" on the web config page), `$PAOGI` also goes at 10 Hz to the subnet broadcast on UDP 9999, on any platform, for AgOpenWeb or AgIO on the tractor network. The unit's address is 192.168.5.124 by default (the AgOpenGPS GPS-module address), it answers AgIO's module scan on UDP 8888, and RTCM from their NTRIP client on UDP 2233 goes to the receiver. The coprocessor sends and receives these for the main unit over the link. Written and host-tested, not yet run with a W5500; see [docs/settings.md](docs/settings.md), "Ethernet (W5500)".

- **Position:** the true ground point below the GNSS antenna when an antenna height is set on the web config page (2 m by default, `APP_ANT_HEIGHT_M`; set it to the real height, or 0 to send the antenna itself). The filter's position is moved from the IMU to the antenna by the lever arm, then down by the antenna height along the tractor's tilt. **Set the antenna height to 0 in AgOpenGPS / AgOpenWeb**: the point is already roll-compensated, and theirs would correct it twice. Keep their forward and sideways antenna offsets, because the point is still below the antenna.
- **Fields:** the fix quality is the receiver's (4 RTK fixed, 5 float, 2 DGPS, 1 single), or 6 when the filter has had no fresh GNSS fix for 1 s. The heading is the INS heading and stays empty until the filter navigates and its yaw 1-sigma is below 1° (with a single antenna, that takes some driving); roll and pitch come from the filter's attitude. The altitude is above mean sea level.
- **On and off:** send `paogi off` on the USB port to stop the sentences and `paogi on` to start them again. They pause while the field log (`log on`) runs. Both affect USB and the network console, not the UDP output on Ethernet.
- **Heading source:** in AgOpenGPS / AgOpenWeb, set the heading source to dual with a heading offset of 0, because `$PAOGI` counts as a dual-antenna sentence and its heading is already the vehicle heading.

The sentence's fields are described in [plans/ethernet-w5500-agopenweb.md](plans/ethernet-w5500-agopenweb.md).

## Geoid heights

The filter's height is an ellipsoid height. To get a height above sea level, the firmware subtracts the geoid height N from it. The geoid model in Sweden is Lantmäteriet's SWEN17_RH2000 (open data, CC0), which converts a SWEREF 99 ellipsoid height to an RH 2000 height. The whole grid is too large for flash, so `firmware/tools/geoid_cut.py` cuts a 100 km area around the RTK base (58N 12E) into `firmware/core/geoid_grid.c` (182 × 172 values, about 61 KB of int16 data), and `firmware/core/geoid.c` interpolates it bilinearly.

- The result is an RH 2000 height only when the position is in SWEREF 99, which is the case for RTK from a base given in SWEREF 99. A standalone fix (WGS84 / ITRF) is a few decimetres off.
- Outside the cut, the firmware uses the receiver's own undulation instead, and `geoid_model` says so.
- Lantmäteriet gives an uncertainty of 8–10 mm over most of Sweden and 2–10 cm in the mountains, near Vättern, in coastal waters and further out at sea. See [geoid/README.md](geoid/README.md) for the file format and how to make the table for another base or radius.

## Credits

- **Jan Zwiener**, for [INSLIB](https://github.com/jnz/INSLIB), the navigation filter at the core of this firmware (used here through a fork that adds a body-frame velocity input, REQ-NAV-096).
- **The AgOpenGPS community**, for AgOpenGPS / AgOpenWeb, the `$PAOGI` sentence, and the ideas and testing behind steering a tractor with open GNSS hardware.

## Licence

The code in this repository is licensed under the **GNU General Public License, version 3 or later** ([LICENSE](LICENSE)), with an additional permission for linking with the Pico SDK's `cyw43-driver` and BTstack ([LICENSE-EXCEPTION.md](LICENSE-EXCEPTION.md)), which only the coprocessor's image contains.

Parts with their own licences:

| Part | Licence |
|---|---|
| `external/INSLIB` (the navigation filter, compiled into the firmware) | GNU AGPL-3.0, by its author |
| `external/BMP5_SensorAPI` (Bosch, compiled in) | BSD-3-Clause |
| `external/fatfs` (ChaN's FatFs, compiled in) | FatFs licence (BSD-style, 1 clause), see its `LICENSE.txt` |
| `external/Adafruit_BMP5xx`, `external/CAM-OV9281RAW-V2` (reference only, not compiled) | Their own, see each repository |
| `external/ioLibrary_Driver` (WIZnet, reference only, not compiled) | MIT |
| `firmware/drivers/ap_servers/` (DHCP and DNS servers for the access point) | MIT and BSD-3-Clause, see the files |
| Pico SDK, lwIP | BSD-3-Clause |
| Pico SDK `cyw43-driver` and BTstack | Raspberry Pi's licences, for use with Raspberry Pi chips only |
| `geoid/SWEN17_RH2000.txt` and the table cut from it (Lantmäteriet) | CC0 1.0 |

Because INSLIB is AGPL-3.0, a firmware binary built from this repository is also covered by the AGPL: if you distribute it, or let people use a modified version over a network (such as its web page), offer them its complete source code.

## Documentation

- [plans/README.md](plans/README.md): design and hardware decisions, with an index.
- [docs/status.md](docs/status.md): what the web status pages show.
- [docs/details.md](docs/details.md): every field on the Details page (`/status.json`).
- [docs/settings.md](docs/settings.md): what each setting on the web config page does.
- [docs/gnss.md](docs/gnss.md): the GNSS receivers (UM980 / UM982, ZED-F9P), what the unit sets on them, their firmware, corrections, related settings and the bench results.
- [docs/calibration.md](docs/calibration.md): what each calibration on the web calibration page does.
- [docs/ram-usage.md](docs/ram-usage.md): where the SRAM goes, by feature and per board.
- [docs/wiring-coproc.svg](docs/wiring-coproc.svg) and [docs/wiring-coproc-full.svg](docs/wiring-coproc-full.svg): wiring of the main unit and the coprocessor.
- [TODO.md](TODO.md): open work and what has been tested so far.
- [BUILDING.md](BUILDING.md): building, flashing and debugging, host tests, and the rules for the code.
- [CLAUDE.md](CLAUDE.md): guidance for Claude Code (and anyone else) on the architecture, the code layout and the conventions.
