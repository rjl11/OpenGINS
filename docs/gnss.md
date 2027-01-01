# GNSS receivers

Which GNSS receivers the unit takes, how the Pico sets them up, the settings that concern them, and how they have been benchmarked. The design and the full bench records are in the two receiver plans: [plans/gnss-um98x-config.md](../plans/gnss-um98x-config.md) (Unicore UM980 / UM982) and [plans/gnss-ublox-f9p.md](../plans/gnss-ublox-f9p.md) (u-blox ZED-F9P).

## Supported receivers

One receiver at a time, on the Pico's UART1. The Pico finds out at boot which one is fitted and configures it itself, so a new or previously used receiver needs no PC tool first.

| | Unicore UM980 | Unicore UM982 | u-blox ZED-F9P |
|---|---|---|---|
| Board | ready-made module (USB-C = COM3, COM1 / COM2 pins, PPS, 5 V) | the same module with a second antenna input | ArduSimple simpleRTK2B Budget (`-02B` module on our board) |
| Antennas | 1 | 1, or 2 for GNSS heading | 1 (dual / moving base not supported) |
| Bands | three (L1 / L2 / L5 and the others) | three on ANT1 | two (L1 / L2) |
| Systems used | all (signal group 2) | all (signal group `3 6`) | GPS + GLONASS + Galileo |
| Position rate used | 20 Hz | 20 Hz | 10 Hz |
| Firmware tested | R4.10Build25621 | R4.10Build18975 | HPG 1.13 and HPG 1.51 |
| Firmware updated with | UPrecise on a PC, over USB-C (COM3) | UPrecise | u-center or `ubxfwupdate.exe` on a PC, over the board's USB |
| Status | configured and run by the Pico on the bench | handled by the same driver; provisioned and run by the Pico on UART1 on the bench (2026-12-06, single antenna; dual heading is in the firmware, untried) | configured and run by the Pico on the bench through a USB bridge; not yet wired to UART1 with its time pulse |

The ZED-F9P is supported because it is the receiver most AgOpenGPS users already own. The UM98x is the main receiver: three bands and 20 Hz with every system.

## Wiring

All in [`firmware/app/board_pins.h`](../firmware/app/board_pins.h):

| Pico | UM980 / UM982 module | simpleRTK2B Budget |
|---|---|---|
| GP4, UART1 TX | COM1 RX (or COM2 / COM3) | UART1 RX (RX1) |
| GP5, UART1 RX | COM1 TX (the same port) | UART1 TX (TX1) |
| GP6, GPIO in | PPS | TIMEPULSE (TPS) |
| GND | GND | GND |

Unicore modules bring out different ports: on some the USB-C is COM3 and the pins are COM1 and COM2, on others the USB-C is COM1 and the connectors are COM2 and COM3. The firmware finds the port it is wired to at boot and puts its logs there; the console's `GNSS` line shows it ("on its COM3").

The receiver's own USB stays free for a PC (COM3 on the UM98x module). Check that the receiver's TX and time pulse swing 3.3 V, not 5 V, before wiring them to the Pico (on the simpleRTK2B, IOREF at 3.3 V).

## What the Pico does at boot

1. **Detect.** The UM98x driver searches the baud rates with `VERSIONB`, then the F9P driver with `UBX-MON-VER` (460800, 38400, 115200, 230400, 921600, 9600). They take turns until one answers, the UM98x first. The one that finds its receiver keeps UART1 until the next reboot.
2. **Check.** It reads the receiver's settings and compares them with the target below.
3. **Provision**, only when something differs: the UM98x gets the commands and `SAVECONFIG`; the F9P gets `CFG-VALSET` to RAM, BBR and flash, the baud rate last, and is checked again. A receiver that already matches is used as it is, with no write.
4. **Run.** Positions go to the filter (INSLIB) with their time from the PPS edge, and RTCM goes to the receiver.

No receiver port is ever locked (`CONFIG RXTYPE` on the UM98x is never sent: it can brick the receiver). If the receiver goes quiet for 5 s while running, the driver goes back to detection. **Reconfigure GNSS** on the config page sends the UM98x its whole configuration again, and makes the F9P driver start over from detection (it then writes only what differs).

### UM980 / UM982 target

| Item | Value |
|---|---|
| Signals | `SIGNALGROUP 2` (UM980), `3 6` (UM982) |
| Mode | `MODE ROVER SURVEY`, `PVTALG MULTI`, `PSRVELDRPOS DISABLE`, `RTK MMPL 1` |
| Heading (UM982 dual) | `HEADING VARIABLELENGTH`, `UNIHEADINGB` at 20 Hz |
| Ports | COM1, COM2, COM3 at 460800 |
| Logs on the port the Pico is on | `BESTNAVB` 20 Hz (the filter's input), `STADOPB` 1 Hz (HDOP), `GPGSA` / `GPGSV` 1 Hz (passed on to SW Maps) |
| PPS | 1 Hz, rising edge, 100 ms, only once time is valid |

The reasons for each are in [plans/gnss-um98x-config.md](../plans/gnss-um98x-config.md), "Target configuration".

### ZED-F9P target

68 configuration keys, the same in the firmware (`firmware/core/drivers/ublox_f9p/ubx.c`) and the bench tool (`firmware/tools/ubx_cfg.py`):

| Item | Value |
|---|---|
| UART1 | 460800; UBX, NMEA and RTCM in; UBX and NMEA out |
| Rate | 100 ms measurement, every epoch a navigation solution (10 Hz), aligned to GPS time |
| Systems | GPS, GLONASS, Galileo on; BeiDou off |
| Navigation | dynamic model from the platform (pole: pedestrian, tractor: automotive, multirotor: airborne 2 g, fixed wing: airborne 4 g), 10° elevation mask, RTK fixed mode |
| Messages | `NAV-PVT` and `NAV-HPPOSLLH` every epoch, GSA / GSV at 1 Hz (for SW Maps), every other NMEA and PUBX message off |
| Time pulse | 1 Hz, 100 ms once locked, rising edge, on the GPS second |

All 68 keys exist in HPG 1.13, 1.50 and 1.51, so the same target works on each.

## Receiver firmware

- **UM980:** run R4.10Build25621 or later. Earlier builds lost RTK stability after BeiDou's PRN change. The builds and their release notes are kept outside the public repo (`docs/firmware/unicore/`).
- **UM982:** R4.10Build18975 is the newest build we have; whether it has the same BeiDou fix is not yet known.
- **ZED-F9P: HPG 1.51 recommended, HPG 1.13 works.**
  - AgOpenGPS's instructions and configuration files use **HPG 1.13**, so boards from that community usually run it. The Pico configures it as it is; nothing has to be updated.
  - **HPG 1.51** (November 2024, the newest we have) uses the corrections of a base that also sends NavIC directly (next section), reports the correction age in `NAV-PVT`, and adds protection levels and CPU load messages. Our bench board runs it since 2026-12-05.
  - On a `-05B` module, HPG 1.50 and later run at lower update rates than earlier firmware (u-blox's release note). Our board is a `-02B`, which isn't affected; the module's label says which one a board carries.
  - **Updating wipes the configuration.** After the update to 1.51 the BBR and flash layers were empty and the receiver ran on factory defaults. The Pico rewrites its 68 keys at the next boot, so with the unit nothing else is needed; without it, `ubx_cfg.py apply` does the same.
  - Update over the board's USB on a PC with u-center (Tools → Firmware Update), or on the command line with the `ubxfwupdate.exe` that comes with it, for example `ubxfwupdate.exe -p \\.\COM17 -b 9600:9600:115200 -s 1 -t 1 -F flash.xml UBX_F9_100_HPG151_ZED_F9P.6c43b30ccfed539322eccedfb96ad933.bin` (the hash in the file name is its MD5; check it). Never from the Pico.

## Corrections (RTCM)

RTCM 3 arrives from AgOpenWeb over Ethernet, from SW Maps over Bluetooth, or on USB. The Pico puts the bytes back into frames, checks each frame's CRC, keeps one source at a time (web setting **source**, [settings.md](settings.md#corrections-rtcm)), and sends whole frames to the receiver between its own commands.

**The NavIC fix (ZED-F9P).** A base that sends MSM messages for every system often ends each epoch on the NavIC message (1137), the only one with the "more messages follow" bit clear. The F9P doesn't decode NavIC. On **HPG 1.13** it then never sees an epoch end and never uses the corrections: `RXM-RTCM` says every message was used, but the solution stays without corrections. The firmware therefore drops NavIC MSMs (1131–1137) on their way to an F9P and, when the dropped one ended the epoch, marks the last MSM kept as the end and recomputes its CRC (`firmware/core/drivers/ublox_f9p/rtcm_msm.c`; `ubx_cfg.py log --msm-fix` on the bench). **HPG 1.51 doesn't need it**: with the base's NavIC passed through unchanged it fixed as quickly as with the fix. The firmware applies the fix to every F9P anyway; on 1.51 it only removes messages the receiver wouldn't use. The UM98x decodes NavIC and gets the frames unchanged.

## Related settings

On the web config page ([settings.md](settings.md)):

| Setting | Effect on the receiver |
|---|---|
| GNSS antenna position | Lever arm from the IMU to the antenna, for the filter. |
| GNSS antenna mode | single, or dual with GNSS heading (UM982 only; on a UM980 or F9P it runs single and the status says "dual refused"). Applies at reboot. |
| platform | Pole, tractor, multirotor or fixed wing; also picks the F9P's dynamic model. Applies at reboot. |
| course min speed, GNSS position decimation, dead reckoning | How the filter uses the GNSS course, position and outages. |
| Corrections: source | Which RTCM source feeds the receiver. |
| Reconfigure GNSS | UM98x: resets the receiver and sends the full configuration again. F9P: detection and check start over. |

Build options ([BUILDING.md](../BUILDING.md#build-options)): `GNSS_ANTENNA_MODE` (single / dual default) and `PLATFORM`. In [`firmware/core/app_config.h`](../firmware/core/app_config.h), `APP_GNSS_FLOOR_*` set the smallest position and velocity sigma the filter gets per fix type (RTK fixed 2 cm horizontal / 3 cm vertical, float 25 / 40 cm, DGPS 50 cm / 1 m, single 1 / 1.5 m), because neither receiver's own sigmas cover its real error (below).

The receiver's state, fix, satellites, correction age and sigmas are on the Details page, GNSS card ([details.md](details.md#gnss)).

## Benchmarking

### Tools

All in `firmware/tools/`, for a Linux host (termios, no pyserial) with the receiver on its USB and RTCM from a raw TCP stream (a base or an NTRIP-to-TCP relay):

| Tool | Receiver | What it does |
|---|---|---|
| `ubx_cfg.py` | ZED-F9P | Identify, save a configuration layer in u-center's format, write or check the target, reset, and log `NAV-PVT` / `NAV-HPPOSLLH` to CSV with RTCM (`--msm-fix` for the NavIC fix). [BUILDING.md](../BUILDING.md#u-blox-configuration-dumps) |
| `ubx_valget_decode.py` | ZED-F9P | Decode a u-center configuration file into key names, using the key table of the matching interface description. |
| `f9p_rate_test.py`, `f9p_rate_ana.py` | ZED-F9P | Run a list of rate / constellation configurations, each from a GNSS reset, with RTCM; then one table row per run (rate, gaps, time to float and fix, satellites, spread, receiver CPU, latency). RAM only. |
| `f9p_sky.py` | ZED-F9P | Every system on at 1 Hz (RAM only), with RTCM: satellites tracked and used per system, and per signal the count tracked, carrier-locked and used, with the median C/N0. For comparing antennas or sites. |
| `um98x_sky.py` | UM980 / UM982 | The counterpart of `f9p_sky.py`, with an RTK run: signals tracked and carrier-locked per system and band with the median C/N0, and `BESTNAVB` at a chosen rate to a CSV that `f9p_rate_ana.py` reads. Optional reboot first and RAM settings after it; ends with `RESET`. |
| `rtk_settings_test.py`, `rtk_settings_analyze.py` | UM980 / UM982 | Rotate RTK settings in blocks in shuffled order, with RTCM, and compare fix rate, wrong fixes, jumps and errors against a reference position. RAM only; ends with `RESET`. |
| `serial_bridge.py` | any | Joins the receiver's USB to the Debug Probe's UART on the Pico's UART1, so the firmware drives a receiver that isn't wired to it (no PPS). |
| `um980_bridge.py`, `um980_tcp_relay.py` | UM980 / UM982 | The same across two hosts over TCP. |

### Method

- **Run every configuration from a reset of the solution**, or the time to fix means nothing (a `CONFIG RTK RESET` on the UM980 often kept its fix; the F9P's GNSS-only reset drops it).
- **Alternate the configurations and repeat them.** Satellite geometry and multipath change by the hour; two runs of the same F9P configuration an hour apart differed sixfold in vertical spread.
- **Indoor results don't carry over.** All the runs so far used an antenna behind a window (half the sky blocked): fixes there can be wrong by metres while the receiver reports centimetres. They compare settings with each other, not with outdoor use.
- **Give the reference position** when there is one (the base's 1006 position plus a measured offset), so wrong fixes can be counted, not only the spread.
- Leave the receiver as found: change RAM only and reset afterwards, or save its layers first (`ubx_cfg.py dump`).

### Results so far

**ZED-F9P, update rate and constellations** (HPG 1.51, 8 min per run, from a GNSS reset, RTCM from our base 3 m away, window antenna; [plans/gnss-ublox-f9p.md](../plans/gnss-ublox-f9p.md#update-rate-and-constellations-hpg-151-2026-12-05)):

| Configuration | Rate reached | SV used | Fixed after | Vertical spread sd | Receiver CPU | Latency |
|---|---|---|---|---|---|---|
| GPS+GLO+GAL, 10 Hz (target) | 10.0 Hz | 21 | 50 s | 17 cm | 78 % | 68 ms |
| GPS+GLO+GAL+BDS, 8 Hz | 8.0 Hz | 29 | 34 s | 1.8 cm | 84 % | 89 ms |
| GPS+GLO+GAL+BDS, 10 Hz | 8.5 Hz (epochs skipped) | 32 | 197 s | 1.1 cm | 91–96 % | 97 ms |
| GPS+GAL, 10 Hz | 10.0 Hz | 17 | 160 s | 15 cm | 65 % | 51 ms |
| GPS+GLO+GAL+BDS, 5 Hz | 5.0 Hz | 32 | 79 s | 1.6 cm | 72 % | 97 ms |
| GPS+GLO+GAL, 10 Hz, no NavIC fix | 10.0 Hz | 24 | 34 s | 2.9 cm | 85 % | 76 ms |

- Four systems at 10 Hz is more than the receiver can do (the datasheet says 8 Hz); four at 8 Hz runs clean.
- BeiDou gave the steadier fix in these runs, but one run per configuration indoors doesn't settle 10 Hz with three systems against 8 Hz with four. To repeat outdoors, alternating the two, before changing the target.
- A 15 Hz run (GPS + Galileo, 67 ms) stayed float: its epochs never fall on the base's whole seconds, so it isn't a test of 15 Hz RTK.
- The receiver's latency (host arrival minus GPS time) grows with its load, 50–70 ms with two or three systems, about 90 ms with four. The filter uses the measurement time, so this only delays the outputs.

**ZED-F9P, antennas** (HPG 1.51, `f9p_sky.py`, 5 min with every system on and RTCM, the first 90 s left out, the same spot behind the window, 2026-12-06). Means per epoch:

| | ArduSimple multiband | NovAtel GPS-600 on the board's own antenna supply |
|---|---|---|
| GPS tracked / used | 10.9 / 7.0 (L1C/A and L2C) | 0.6 / 0 |
| GLONASS | 9.0 / 7.7 (L1OF and L2OF) | 0.5 / 0 |
| Galileo | 10.0 / 9.0 (E1C and E5bQ) | 0.2 / 0 |
| BeiDou | 4.0 / 2.0 (B1I only; B2I at 14 dB-Hz, never locked) | 0 |
| QZSS, SBAS | 0, 0.8 (not used) | 0 |
| C/N0 median | 28–34 dB-Hz | 8–15 dB-Hz |
| RTK | fixed 175 of 210 epochs | no position |

- Galileo came through best on the multiband antenna (every satellite on both bands); BeiDou worst, probably because of the window, which hides half the sky.
- The GPS-600 got almost nothing, with the receiver's gain control near its maximum on both bands: its amplifier was most likely not running. The board feeds the antenna from the F9P's 3.3 V supply, and the GPS-600 is specified for about 4–18 V (5 V nominal). Not tried with a 5 V bias tee; it is also an L1 / L2 GPS antenna, so GLONASS, Galileo E5b and BeiDou B2I may be weak on it even when powered.

**ZED-F9P, antenna outside: CDMA systems only against the target** (HPG 1.51, 2026-12-06; a Starf triple-band antenna (the one used for the UM980 tests), now outside the west window with a shorter coax, still about half the sky; RTCM; 5 min per run from a GNSS reset, after a 2 min warm-up with every system on so BeiDou was already tracked):

| | GPS + Galileo + BeiDou, 10 Hz | GPS + GLONASS + Galileo, 10 Hz (target) |
|---|---|---|
| Rate | 10.0 Hz, no gaps | 10.0 Hz, 2 short gaps |
| SV used (fixed) | 24 | 27 |
| Float / fixed after | 6.2 / 155 s | 5.2 / 6.4 s |
| Spread sd N / E / U, all fixed epochs | 0.4 / 0.2 / 1.3 cm | 2.3 / 1.4 / 4.6 cm |
| Spread sd N / E / U, last 2 min | 0.3 / 0.3 / 1.2 cm | 0.7 / 1.0 / 3.3 cm |
| Receiver CPU median / max | 85 / 90 % | 85 / 88 % |
| Latency median / p95 | 73 / 96 ms | 75 / 101 ms |

- Outside the window the signals are 4–8 dB stronger (C/N0 34–42 dB-Hz in the warm-up; GPS 10, GLONASS 9, Galileo 8, BeiDou 7.5 satellites tracked), and the target fixed in 6 s.
- **BeiDou counts on one frequency only.** B1I was tracked on 7.5 satellites, B2I on 0.6 at 8 dB-Hz, never locked, while Galileo E5b on the same frequency (1207 MHz) came in at 39 dB-Hz, so the antenna isn't the cause. B2I is broadcast by the old BeiDou-2 satellites only; the BeiDou-3 satellites send B2a / B2b, which the F9P doesn't track. So BeiDou adds single-frequency satellites only, which likely explains the slower fix without GLONASS (155 s against 6 s), and half of them weren't used (3.8 of 7.5).
- With more satellites tracked, both configurations ran at the same 85 % CPU, so dropping GLONASS saved no load here (it did indoors, 71 against 79 %).
- Once fixed, GPS + Galileo + BeiDou was the steadier, also over the same last 2 minutes (1.2 against 3.3 cm vertically); one run each, one after the other.

**ZED-F9P, the fastest rates** (the same antenna outside, 2 min per run, 2026-12-06). Galileo alone can't be tested: the receiver refuses (`CFG-VALSET` NAK) any configuration with GPS switched off, with or without the other systems, and refuses a measurement period below 40 ms (25 Hz). With GPS + Galileo:

| | Rate set | Rate reached | Fix | Receiver CPU |
|---|---|---|---|---|
| GPS + Galileo, 50 ms | 20 Hz | 16.3 Hz: one epoch in 4.4 skipped, nearly always the one on the whole second | fixed after 16 s, 17 satellites | 87 / 92 % |
| GPS + Galileo, 40 ms | 25 Hz | 12.5 Hz: every other epoch skipped, steadily | float only | 80 / 83 % |

So 10 Hz with three systems, or 8 Hz with four, is what this receiver does cleanly with RTK (the datasheet gives 15 Hz RTK for GPS + Galileo; 20 Hz and up are out).

**ZED-F9P, first bench** (HPG 1.13, 10 Hz): with the NavIC fix, float in 1.6 s and fixed in 72 s; a 10 min run fixed from start to end. The fixed position wandered by several centimetres horizontally and about 20 cm vertically while `hAcc` / `vAcc` stayed at 1.4 / 1.0 cm ([plans/gnss-ublox-f9p.md](../plans/gnss-ublox-f9p.md#bench-results-2026-12-04)).

**UM982 on the same antenna outside** (Build18975, single antenna, the target configuration: signal group `3 6`, `MODE ROVER SURVEY`, `PVTALG MULTI`, `PSRVELDRPOS DISABLE`, `RTK MMPL 1`; the Starf antenna outside the west window as in the F9P runs above; RTCM; 5 min per run from a receiver reboot, `um98x_sky.py`, 2026-12-06):

| | UM982, 10 Hz | UM982, 20 Hz | F9P target, 10 Hz (above) |
|---|---|---|---|
| Rate | 10.0 Hz, 1 gap | 20.0 Hz, 1 gap | 10.0 Hz, 2 gaps |
| SV used (fixed), of them on two or more bands | 27, 23 | 29, 25 | 27 |
| Fixed after (from the reboot) | 10.2 s | 4.2 s | 6.4 s (from a GNSS reset) |
| Fixed after first fix | 100 % | 100 % | 100 % |
| Spread sd N / E / U, fixed from 30 s on | 0.2 / 0.3 / 0.6 cm | 0.3 / 0.2 / 0.8 cm | 0.7 / 1.0 / 3.3 cm (last 2 min) |
| Largest offset N / E / U, from 30 s on | 1.1 / 0.9 / 2.3 cm | 1.1 / 0.8 / 2.6 cm | |
| Latency median / p95 (over 115200 USB) | 46 / 282 ms | 49 / 337 ms | 75 / 101 ms |

Signals tracked (20 Hz run, means per epoch after a 60 s warm-up, carrier-locked in brackets):

| System | Satellites | Signals, median C/N0 dB-Hz |
|---|---|---|
| GPS | 9.0 | L1C/A 9.0 (8.8) 42, L2C 6.0 (6.0) 38, L2P 2.0 (2.0) 40, L5 6.0 (6.0) 44 |
| GLONASS | 7.9 | G1 7.9 (7.4) 37, G2 6.8 (6.1) 34 |
| Galileo | 7.0 | E1C 7.0 (6.0) 37, E5a 6.9 (6.3) 40, E5b 6.9 (6.6) 41, E6C 6.9 (6.7) 39 |
| BeiDou | 8.6 | B1I 8.6 (7.7) 38, B1C 6.0 (5.9) 42, B3I 8.3 (7.3) 40 |

- **The first fix can be wrong.** At 10 Hz the first fixed solution was 2.3 m off horizontally and 1.7 m vertically for 7 s, then jumped to the right one and stayed; at 20 Hz the first seconds were off by up to 11 / 19 cm. In both the receiver reported a 65–80 cm sigma at the first fix, not centimetres, so the sigma did flag it here. Whole-run spreads (32 / 16 / 26 cm at 10 Hz) are mostly that start.
- **Once settled, about four times steadier than the F9P** on the same antenna (vertical sd 0.6–0.8 against 3.3 cm), from more dual- and triple-band satellites: BeiDou-3 on B1I, B1C and B3I, where the F9P gets B1I only, and Galileo on four bands.
- **20 Hz costs nothing** in these runs: no lost epochs and the same spread.
- The p95 latency is most likely the host's 115200 link carrying `OBSVMB` as well, not the receiver; not checked.
- The receiver had been saved with signal group `4 5` and `MODE ROVER UAV` by an earlier test; it was set back to `3 6` (kept by the receiver) for these runs, and the Pico provisions the rest at boot.

**UM980, RTK settings** (Build25621, window antenna, 47 blocks of 45 min over two nights): indoors nearly every fix was wrong by metres while the receiver reported centimetres, and its sigma covered the error in at most 1.5 % of fixed epochs. `CONFIG RTK MMPL 1` halved the 95th-percentile error and the jumps, so it is in the target, but no setting made indoor fixes trustworthy ([plans/gnss-um98x-config.md](../plans/gnss-um98x-config.md#bench-results-2026-111820-um980-rtk-settings-rotation)). The UM98x rate tests (20 Hz, 50 Hz on signal group 8, the gaps in `BESTNAVB`) are in the same plan.

**Sigmas:** on both receivers the reported accuracy doesn't follow the conditions (the F9P's `hAcc` read 1.4 cm in every fixed run, whatever the spread), so the filter gets the `APP_GNSS_FLOOR_*` floors above. Whether they are right outdoors is still open.

### Still to do

- The F9P wired to UART1 with its time pulse, and the time pulse checked against `NAV-PVT` time.
- Outdoor runs on a clear sky and with a partial sky, for both receivers: fix rate, sigma honesty, the F9P's 10 Hz / three systems against 8 Hz / four, and the UM98x RTK settings again.
- The F9P against the UM98x at the same time on one antenna (splitter); the runs above were one after the other.
- The UM98x's first wrong fix: how often it happens, and whether INSLIB's gating catches it.
