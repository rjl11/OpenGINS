# GNSS: u-blox ZED-F9P (ArduSimple simpleRTK2B Budget) as a second receiver, single antenna

## Context
The firmware talks to a Unicore UM980 or UM982 ([gnss-um98x-config.md](gnss-um98x-config.md)). The ArduSimple simpleRTK2B Budget, a board with the u-blox ZED-F9P, is the receiver most AgOpenGPS users already own. Supporting it next to the UM98x lets those users fit the unit without buying a new receiver. This plan collects what the documents and the AgOpenGPS reference firmware say, and what the firmware needs. Nothing is written yet and no board is on the bench; status: documents filed (2026-12-04), driver not started.

The goal is a second receiver type, detected at boot like the UM980 / UM982 model is today, not a replacement. **Single antenna only** (decided 2026-12-04): one F9P, one antenna. Heading comes from INSLIB as it does with a UM980; GNSS heading stays the UM982's job. The two-receiver moving-base setup AgOpenGPS also uses is out of scope. The rule from the UM98x plan still holds: the MCU configures the receiver itself at boot and never locks a port.

Sources (all in this repo):
- `docs/datasheets/Datasheet_AS-RTK2B-F9P-L1L2-NH-03_simpleRTK2B_Budget.pdf`: the board (ArduSimple, 2026-10-23). Pinout on page 5.
- `docs/datasheets/ZED-F9P-02B_DataSheet_UBX-21023276.pdf` (R04, 2024-03-21): the module. `docs/datasheets/ZED-F9P_ProductSummary_UBX-17005151.pdf`: the short version.
- `docs/ublox/ZED-F9P_IntegrationManual_UBX-18010802.pdf`: hardware and configuration guide.
- `docs/ublox/u-blox-F9-HPG-1.51_InterfaceDescription_UBXDOC-963802114-13124.pdf`: the UBX, NMEA and RTCM interface and every configuration key for the current firmware. The HPG 1.32 (`UBX-22008968`) and HPG 1.13 (`UBX-21023318`) editions are kept because the AgOpenGPS configuration dumps are HPG 1.13 and the AiO v26 parser cites HPG 1.32.
- `docs/ublox/ZED-F9P-FW100HPG151_RN_UBXDOC-963802114-13110.pdf`: release note of firmware HPG 1.51 (UBX protocol 27.50).
- `docs/ublox/ZED-F9P-MovingBase_AppNote_UBX-19009093.pdf`: dual-receiver heading (moving base); kept for reference, not used by this plan.
- `docs/ublox/F9-Galileo-Configuration_AppNote_UBX-21000979.pdf`: Galileo settings.
- `docs/ublox/u-center_Userguide_UBX-13005250.pdf`: u-blox's PC tool, the F9P's equivalent of UPrecise.

## The board
From the simpleRTK2B Budget datasheet (revision `-NH-03`: USB-C, more socket power, new LED place, longer SMA):
- **Pins at 3.3 V:** `TX1` / `RX1` (ZED-F9P UART1), `TX2` / `RX2` (UART2, shared with the XBee socket), `TPS` (time pulse), `EXTINT` (event input), `FENCE` (geofence output), `SDA` / `SCL` (I2C, pulled up to 3.3 V). `IOREF` is set by an on-board switch (3.3 V or 5 V); keep it at 3.3 V for the Pico.
- **Power:** `5V_IN` 4.5–5.5 V, or USB-C. One more USB-C goes to the module's USB for a PC with u-center (the counterpart of the UM98x module's COM3).
- **XBee socket** for ArduSimple plug-ins (radio, Bluetooth, Wi-Fi, …); it sits on UART2. We leave it empty.
- The photo in the pinout shows a module labelled `ZED-F9P-05B`; the datasheet we have is for the `-02B`. Which one a board carries decides the update rates (below); read it from `UBX-MON-VER` on the first board.

## Datasheet comparison with the UM980 / UM982
| | ZED-F9P-02B | UM980 / UM982 |
|---|---|---|
| Signals | GPS L1C/A L2C, GLONASS L1OF L2OF, Galileo E1 E5b, BeiDou B1I B2I, QZSS L1C/A L2C, SBAS (two bands) | GPS L1 L2 L5, GLONASS L1 L2, Galileo E1 E5a E5b, BeiDou B1I B2I B3I B1C B2a, QZSS, SBAS (`docs/datasheets/UM980_Datasheet.pdf`, as in [gnss-mosaic-x5-vs-um980.md](gnss-mosaic-x5-vs-um980.md)) |
| Max RTK rate | 8 Hz with all four systems, 10 Hz with GPS+GLO+GAL, 15–20 Hz with fewer (datasheet Table 2) | 20 Hz used today |
| Max PVT rate | 20–25 Hz | 20 Hz used today |
| RTK accuracy | 0.01 m + 1 ppm horizontal (CEP) and vertical (median), 1 km baseline | 0.8 cm + 1 ppm H, 1.5 cm + 1 ppm V (RMS, 1 km baseline) |
| RTK convergence | < 10 s (< 30 s GPS only) | < 5 s typical |
| GNSS heading | none with one board (moving base needs two, out of scope) | UM982 with two antennas |
| Time pulse | 30 ns RMS, 0.25 Hz–10 MHz, always synced to GNSS (release note) | PPS, 20 ns time accuracy |
| Supply | module 2.7–3.6 V, 70–85 mA tracking (Table 13); the board takes 5 V | module 3.0–3.6 V, 480 mW; our ready-made module takes 5 V |
| Configuration | `UBX-CFG-VALSET` / `VALGET` / `VALDEL` keys, layers RAM, BBR, flash | text `CONFIG` / `MODE` commands, `SAVECONFIG` |
| Default UART1 | 38400 baud, NMEA GGA GLL GSA GSV RMC VTG TXT out; UBX, NMEA, RTCM in | 115200 after `FRESET` |

Effect on the system:
- **20 Hz GNSS position is out** with all systems on: the RTK rate is 8 Hz with four systems, 10 Hz with three. INSLIB takes GNSS at any rate, so run 10 Hz (GPS+GLO+GAL, as the AgOpenGPS configs do) or 8 Hz with BeiDou; which is better for the filter is a test, not a guess. The HPG 1.51 release note lists as a known limitation that the `-05B` runs at lower rates from HPG 1.50 on than with earlier firmware.
- **No L5:** two bands instead of three. Fixes are good in open sky (it is the AgOpenGPS default for years), weaker under trees.
- **No GNSS heading:** like a UM980, so INSLIB gets heading from the magnetometer and from motion. A user who needs heading at standstill fits a UM982.
- **Ground speed below 10 cm/s:** the release note says `NAV-PVT` heading of motion is not updated; use the velocity vector, as we already do for the UM980's course.

## Firmware impact
A new driver `firmware/drivers/ublox_f9p/`, the same pattern as `firmware/drivers/um980/` (config struct for the UART, polled from core 0, one output struct per epoch). Core 1 and INSLIB see no change: the app fills the same filter inputs from either driver.

- **Detection at boot:** today the `um980` driver searches the baud rate and identifies the model with `VERSIONA`. Add a UBX probe on the same UART1: `UBX-MON-VER` poll at 38400, 115200, 460800 and 921600. A reply with `MOD=ZED-F9P` selects the u-blox driver; `FWVER` and `PROTVER` go to the status page as the UM98x build does. Neither probe disturbs the other receiver: a UM98x ignores binary `B5 62` frames it can't parse, an F9P ignores an unknown NMEA-style command (to check on the bench).
- **Configuration from the MCU** with `UBX-CFG-VALSET` (the release note says the legacy `CFG-*` messages must not be used), written to RAM and BBR and flash, then read back with `CFG-VALGET` and compared, as the UM98x boot check does with `CONFIG`. A first target set (keys from the HPG 1.51 interface description, to fill in when writing the driver):
  - UART1 460800 baud (as the AgOpenGPS single-antenna configuration does); UBX + RTCM3 in, UBX out, NMEA out off except what SW Maps needs.
  - Measurement rate 100 ms (10 Hz), navigation rate 1; constellations GPS + GLONASS + Galileo, BeiDou off at 10 Hz (bench check against 8 Hz with BeiDou). All the AgOpenGPS configurations run this way ("AgOpenGPS configurations, decoded" below).
  - Dynamic model: automotive on the tractor, pedestrian or stationary on the pole, airborne on the UAV platforms (one setting per `PLATFORM`). AgOpenGPS's single-antenna file uses portable, even on tractors; compare against automotive on the bench.
  - Time pulse: 1 Hz, 100 ms, rising edge, aligned to GPS time, like the UM98x PPS. The AgOpenGPS files and SparkFun's firmware set exactly this.
  - Layers: RAM + BBR + flash, so a cold start without the backup battery still keeps it. AOGConfigOMatic writes RAM + flash.
- **Messages to read** (UBX, little-endian, Fletcher checksum):
  - `NAV-PVT`: time, fix type and carrier solution (float / fixed), lat / lon / height, NED velocity, `hAcc` / `vAcc` / `sAcc`, satellites. Fills what `um980_nav_t` holds today.
  - `NAV-HPPOSLLH`: the 0.1 mm position extension; `NAV-PVT` alone is 1e-7° (about 1 cm), which is borderline on the pole.
  - `NAV-COV` (position and velocity covariance) if `hAcc` / `vAcc` prove too coarse for the INSLIB sigmas.
  - `NAV-SAT` and `NAV-DOP`, or the receiver's own NMEA GSA / GSV at 1 Hz, for the SW Maps pass-through; the simplest is to keep NMEA GSA / GSV on UART1 at 1 Hz as we do with the UM98x, and parse only UBX for the filter.
- **RTCM in** on UART1, the same port, through the same CRC-checked forwarder (`plans/rtcm-over-bluetooth.md`). UART1 takes UBX, NMEA and RTCM input by default. The F9P decodes MSM4 / MSM5 / MSM7 for all four systems and 1005 / 1006 (datasheet Table 7), so our base's MSM7 stream fits.
- **Time pulse** to the existing PPS GPIO (`PIN_UM980_PPS` in `firmware/app/board_pins.h`, to be renamed to a receiver-neutral name). It is 3.3 V on the board.
- **Web page and status:** receiver type and firmware, the u-blox fix type in place of the UM98x solution type. The antenna mode setting is single for an F9P; `dual` applies to a UM982 only, and the status shows when it is set but can't apply.

## Reference firmware
Facts from their code and files, read 2026-12-04; no code is taken. GPL v3 unless noted.
- **AiO v26** (https://github.com/AgOpenGPS-Official/Firmware_Teensy_AiO_26, commit `2551bff`): `lib/UBXParser/UBXParser.h` parses UBX with the 8-bit Fletcher checksum and dispatches on the message ID only (0x3C, 0x07), not on the class. Of `NAV-PVT` it reads only satellites, lat, lon and height (the rest of that parser is for dual-antenna `NAV-RELPOSNED`). Position for AgOpenGPS still comes from NMEA GGA / VTG (`lib/aio_navigation/GNSSProcessor.cpp`). It sends no `CFG-VALSET` at all: the F9P is expected to be configured beforehand with u-center. RTCM from UDP 2233 or a radio goes straight to the receiver UART (`lib/aio_system/RTCMProcessor.cpp`). No time pulse handling.
- **AgOpenWeb-HAT** (https://github.com/chriskinal/AgOpenWeb-HAT): no u-blox support. It reads NMEA (GGA, GNS, VTG, HPR, KSXT) and Unicore logs; its serial autodetect (`core/src/serial_detect.cpp`) tells a GNSS port from an IMU or radio port, not one vendor from another.
- **AgOpenGPS configurations** (https://github.com/AgOpenGPS-Official/Boards, folder `Ublox F9P/`, last changed `e2caef2`, 2024-02-13): `1.13 SingleAntennaRover.txt` is the one for us; the folder also holds two dual-antenna files, a base-station file and HPG 1.13 and 1.32 firmware images. They are u-center dumps (a `MON-VER` line, then `CFG-VALGET` replies in hex) that u-center sends back with "Transfer file → GNSS". Decoded below.
- **AOGConfigOMatic** (https://github.com/lansalot/AOGConfigOMatic, commit `cd8800f`, 2026-05-18; the tool the AgOpenGPS documentation sends F9P users to; its F9P code credited to Jaap van den Handel). A Windows program that does what u-center does with those files, in `AOGConfigOMatic/UBlox/UBloxControl.cs`:
  - Opens the port at 460800, or at 38400 when nothing answers ("XBee mode"), and polls `MON-VER` (`B5 62 0A 04 00 00 0E 34`). It reports the firmware as correct only for `HPG 1.13`, and the README says the configuration only works with 1.13.
  - Rewrites each dump line from `CFG-VALGET` (06 8B) to `CFG-VALSET` (06 8A) with the layers byte set to 5 (RAM + flash), sends the frame four times, waits for ACK / NAK, retries once and gives up after 5 errors.
  - Flashes HPG 1.13 (`UBX113.bin`) with u-blox's `ubxfwupdate.exe` at 460800.
  - Its "Single" profile (`Single.txt`) is identical to the Boards rover file. (It also has two dual-antenna profiles.)
- **AgOpenGPS documentation** (https://github.com/AgOpenGPS-Official/AgOpenGPS-Documentation, `src/content/docs/hardware/boards/configuring-boards/configuring-the-zed-f9p.md`, commit `da32a14`, 2026-12-01): always 460800, always save the configuration, single-antenna users load `1.13 SingleAntennaRover.txt`. Its warning against firmware 1.32 is about dual antenna only.
- **AiO RVC 100 Hz** (https://github.com/m-elias/AOG-AiO-RVC-100hz, `RVC_100hz_mixed/HWv50a.h`, `1_notes.ino` and `RVC_100hz_mixed.ino`, commit `db5437a`, 2025-04-27): RTCM from the radio or AgIO goes to the receiver's UART1, as ours will. It reads the IMU 60 ms before the next GGA, "40ms after last GGA, comes from F9P pole swing test", a hint of the F9P's output latency to measure. It also passes u-center through the Teensy's USB to the receiver and stops the RTCM while u-center talks, so UBX frames don't get split; a pass-through mode like that would let users run u-center on our unit.
- **SparkFun RTK Everywhere** (https://github.com/sparkfun/SparkFun_RTK_Everywhere_Firmware, `Firmware/RTK_Everywhere/GNSS_ZED.ino`, commit `3438897`, 2026-11-09): configures a ZED-F9P entirely from an ESP32 at every boot, the way we plan to. `CFG-VALSET` batches to all layers, `MON-VER` read for the module name and firmware, features gated by firmware (SPARTN needs HPG ≥ 1.30), `NAV-PVT` + `NAV-HPPOSLLH` + `TIM-TP` + `MON-HW` + `MON-COMMS` for status, time pulse 1 Hz 100 ms. It uses SparkFun's u-blox library; code licence MIT.

### The AgOpenGPS single-antenna configuration, decoded
Decoded with `firmware/tools/ubx_valget_decode.py` (`BUILDING.md`, "u-blox configuration dumps") against the key table of the HPG 1.13 interface description (`docs/ublox/u-blox-F9-HPG-1.13_InterfaceDescription_UBX-21023318.pdf`). `1.13 SingleAntennaRover.txt` (Boards) and AOGConfigOMatic's `Single.txt` are the same file: 1212 keys, 553 of them not in the interface description (u-center dumps undocumented keys too) and left out here.

| Key | Value |
|---|---|
| `CFG-RATE-MEAS` / `NAV` / `TIMEREF` | 100 ms / 1 / GPS time |
| `CFG-UART1-BAUDRATE` / `UART2` | 460800 / 115200 |
| UART1 in / out | UBX, NMEA, RTCM / UBX, NMEA |
| UART2 in / out | RTCM / RTCM (for a radio on the XBee socket) |
| UART1 messages | NMEA GGA and VTG every epoch; no UBX messages |
| Signals | GPS L1 L2, GLONASS L1 L2, Galileo E1 E5b; `BDS_ENA` on but B1 and B2 off, QZSS signals off, SBAS L1 off |
| `CFG-NAVSPG-DYNMODEL` | 0, portable |
| `INFIL_MINELEV` / `MINCNO` | 10° / 6 dB-Hz; no C/N0 count gate (`NCNOTHRS` 0) |
| `CFG-NAVHPG-DGNSSMODE` | 3, RTK fixed |
| `CFG-NMEA-HIGHPREC` | on |
| Time pulse | 1 Hz, 100 ms when locked, rising, aligned to TOW |

Points to take:
- **BeiDou is effectively off** (its signals are), so 10 Hz with GPS + GLONASS + Galileo is the rate these receivers have run at in the field, the same choice as our target set.
- **Position goes out as NMEA** with high-precision digits; we read UBX instead, which carries the accuracies INSLIB needs.
- **Nothing is stored in BBR** by AOGConfigOMatic (layers 5 = RAM + flash), which is enough since flash survives everything. We'd write all three, as SparkFun does.

## Bench results (2026-12-04)
A simpleRTK2B Budget on a build host's USB, the antenna indoors behind a west-facing window (half the sky blocked, multipath from the wall and glass), RTCM from our own base (MSM7 at 1 Hz, station 1, about 3 m away), with `firmware/tools/ubx_cfg.py` (`BUILDING.md`, "u-blox configuration dumps").

- **Identity:** `MOD=ZED-F9P`, `FWVER=HPG 1.13`, `PROTVER=27.12`. `MON-VER` doesn't say `-02B` or `-05B`.
- **As received** it held the AgOpenGPS single-antenna configuration plus seven NMEA messages on USB. All four layers are saved in `docs/receiver-configs/f9p-as-received-2026-12-04/` with a README on how to go back.
- **Our target configuration** (the list in "Firmware impact", 68 keys, dynamic model automotive, `--dynmodel 4`) was written to RAM + BBR + flash with `CFG-VALSET`, read back equal in all three layers, and still equal after a hardware reset (`CFG-RST`).
- **`CFG-VALGET` quirks on HPG 1.13**, which the driver must respect:
  - At most 64 keys per request and 64 items per reply. Larger reads page by position, and the all-groups wildcard `0x0fffffff` repeats pages past about position 384, so read group by group.
  - The `ACK-ACK` can arrive before the data of a large reply. Wait for both.
  - **Back-to-back flash-layer reads reset the receiver** (USB drops for about 2 s; once it didn't come back until replugged). A 0.3 s pause before each BBR / flash read stopped it. The driver should read only RAM, and only the keys it checks.
- **No corrections were applied at first:** `RXM-RTCM` reported every message used, but `NAV-PVT` diffSoln stayed 0 and `NAV-SIG` showed no correction source. Our base sends MSM7 for GPS, GLONASS, Galileo, SBAS, QZSS, BeiDou and NavIC (1077 … 1137, plus 1006, 1033 and 1230), and ends every epoch on 1137 (NavIC), the only MSM with the multiple-message bit (DF393) at 0. The F9P doesn't decode NavIC, so it never sees an epoch end and never uses the epoch. The UM98x decodes NavIC and isn't affected.
- **The fix:** drop MSM 1131–1137 and, when the dropped one ended the epoch, clear DF393 on the last MSM kept and recompute its CRC (`MsmFix` in `ubx_cfg.py`, `log --msm-fix`). With it, float 1.6 s after the first corrections and fixed after 72 s; 1798 of 1800 epochs with diffSoln. Run 3, started right after, was fixed from its first to its last epoch.
- **Fixed position:** the fixed epochs wander slowly, without jumps (largest step between epochs 1.3 cm in run 3), by several centimetres horizontally and about 20 cm vertically over minutes, while `hAcc` / `vAcc` sit at 1.41 cm / 1.00 cm the whole time. So the reported accuracies are optimistic, about 3× horizontally and 8× vertically, as the UM980's were indoors. The window antenna explains much of the wander (the east half of the sky is missing, and the vertical suffers most), so this says little about the F9P outdoors, only that its accuracy figures don't show such conditions; INSLIB needs a floor on them either way. Repeat in open sky.

| Run (10 Hz, `--msm-fix`) | Epochs | diffSoln | Fixed | First fixed | Fixed spread sd N / E / U | Max from median N / E / U | Median `hAcc` / `vAcc` |
|---|---|---|---|---|---|---|---|
| 2 (3 min) | 1800 | 1798 | 1083 | 71.7 s | 3.0 / 0.7 / 8.4 cm | 6.1 / 2.4 / 18.9 cm | 1.41 / 1.00 cm |
| 3 (10 min) | 6002 | 6002 | 6002 | 0 s | 3.2 / 2.0 / 7.5 cm | 6.2 / 4.4 / 15.7 cm | 1.41 / 1.00 cm |

What this means for the firmware:
- **The RTCM forwarder needs the same fix for an F9P** (in the driver: `rtcm_msm.c`, below). `rtcm_frame.c` already re-frames and CRC-checks every frame; with an F9P it must also drop the MSM types the receiver doesn't decode and end the epoch on the last one kept, holding each MSM until the next frame (the hold adds no delay worth counting, frames of one epoch come back to back). Or the base stops sending NavIC, which fixes it for us but not for a user on someone else's caster.
- **Driver reads:** RAM layer only, key lists of at most 64, wait for data and ACK.
- **`lastCorrectionAge` in `NAV-PVT` stays 0** ("not available") on HPG 1.13 even with diffSoln set, through all of run 3. The driver can't take the correction age from it; use the arrival time of the last RTCM frame forwarded instead.

## Driver status (2026-12-04)
`firmware/drivers/ublox_f9p/` is written and built into the firmware through `firmware/app/gnss_rx.c` (below), but not yet run against a receiver on UART1:
- `ubx.c`: framing, `NAV-PVT` + `NAV-HPPOSLLH` joined per epoch, the GPS week and leap seconds from the UTC date (`NAV-PVT` carries no week), `MON-VER`, `CFG-VALSET` / `CFG-VALGET`, the target list (equal to `ubx_cfg.py`'s). Host test `firmware/tools/test_ubx.c`; replaying run 3's raw log through it gives the same 6002 epochs, all fixed, week 2447, 18 leap seconds.
- `rtcm_msm.c`: the NavIC MSM fix on whole frames. Host test `firmware/tools/test_rtcm_msm.c`; on 12 epochs captured from our base its output is byte for byte the same as `ubx_cfg.py --msm-fix`'s, which got the fix on the bench.
- `ublox_f9p.c`: PPS time tags, the state machine (detect the baud with `MON-VER` at 460800, 38400, 115200, 230400, 921600, 9600; check the 68 keys in RAM; write them to RAM + BBR + flash, the baud rate last on its own, then check again; at most two writes, then it runs as it is with an error), RTCM through the MSM fix. Not yet run against a receiver.

`firmware/app/gnss_rx.c` owns both drivers. At boot the `um980` baud search and the F9P's `MON-VER` probe take turns until one answers (the `um980` first, so a Unicore unit boots as before), and that driver keeps UART1 until reboot. F9P epochs go to the existing paths as `um980_nav_t`:
- fix type: RTK fixed / float from carrSoln, DGNSS from diffSoln, else single, so the sigma floors (`APP_GNSS_FLOOR_*`) and the GGA quality work as for the UM98x;
- sigmas: `hAcc` for north and east each (the horizontal figure on each axis, √2 above a per-axis split), `vAcc` up, `sAcc` for the speeds; RTK fixed still has no floor of its own beyond INSLIB's, which the indoor bench says is too optimistic for the F9P too (to be revisited outdoors);
- course and speed from the NED velocity, the correction age from the last RTCM frame forwarded, PDOP in place of HDOP (HDOP ≤ PDOP);
- no epoch is used until the GPS week is known (NAV-PVT fully resolved).

The dynamic model follows the platform in effect since boot: pedestrian on the pole, automotive on the tractor, airborne 2g on a multirotor and 4g on a fixed wing. The F9P reads the PPS through the `um980` driver's interrupt on the same pin. Dual antenna set with an F9P fitted runs single and shows "dual refused". The status line and `/status.json` give the model and firmware (`"firmware": "HPG 1.13"`).

### On the Pico (2026-12-04, through a USB bridge)
The F9P's USB on the build host bridged to the Debug Probe's UART, which is wired to the Pico's UART1 (`firmware/tools/serial_bridge.py`, 460800 on the probe side); no time pulse wired, so epochs are timed by arrival. Firmware `gnss_rx` build, platform pole:
- **Found at boot:** the um980 search found nothing, the F9P probe found `ZED-F9P`, `HPG 1.13` at 460800; `run` at 10 Hz, no checksum errors, GSA / GSV passed on.
- **Configuration:** the dynamic model differed (automotive from the bench session, pedestrian for the pole); the driver wrote the target to RAM + BBR + flash and checked it. Read back afterwards with `ubx_cfg.py`: 68 of 68 keys equal in RAM and in flash, flash with model 3.
- **Silence:** with the bridge stopped for a minute the driver went back to detection after 5 s, refused RTCM meanwhile (51 frames), and found the receiver again when the bridge came back.
- **RTCM:** from our base into the Pico's USB (source `usb`), through `rtcm_src` and the NavIC MSM fix to UART1: float within 20 s, fixed about 3 min after the corrections started, `sd` 1.4 / 1.4 / 1.0 cm; about 7.4 RTCM frames a second forwarded, the 1137 dropped.
- **Filter:** INSLIB in mode FULL on the F9P epochs, 3304 GNSS epochs and none late after about 6 min.

Next: the board on UART1 itself with its time pulse on GP6 (TX1 / RX1 / TPS to GP5 / GP4 / GP6, see "Verification"), and the sigmas outdoors.

## Open questions
- Which module the board carries (`-02B` or `-05B`, on its label; the bench board runs HPG 1.13); whether to update to HPG 1.51 with u-center first (as the UM98x firmware is flashed with UPrecise, never from the Pico).
- 10 Hz with three systems or 8 Hz with four, for the filter.
- Whether `hAcc` / `vAcc` are honest enough for INSLIB, or `NAV-COV` is needed. The bench runs say optimistic, about 3× horizontally and 8× vertically ("Bench results"); repeat outdoors on a clear-sky spot. The UM980 bench test showed its sigmas are not honest indoors ([gnss-um98x-config.md](gnss-um98x-config.md)); repeat that test.
- HPG 1.13 (what AgOpenGPS runs, and the only firmware AOGConfigOMatic accepts) or 1.51 (current, has the OSNMA fixes). Our configuration is ours, so 1.13 is not required.
- Dynamic model: AgOpenGPS's portable, or automotive on the tractor.

## Verification
1. Connect the board's UART1 and TPS to the Pico pins of the UM980 (GP4 / GP5 / GP6), IOREF at 3.3 V; check levels with a scope.
2. Read `MON-VER` from the Pico (done 2026-12-04 through the USB bridge at 460800; still to do on UART1 itself, and from the factory 38400).
3. Configure from the MCU, power-cycle, read back with `CFG-VALGET`: the settings must survive (done over USB with `ubx_cfg.py` 2026-12-04; repeat from the driver).
4. Log `NAV-PVT` / `HPPOSLLH` at 10 Hz with RTCM from the base for an hour outdoors; compare fix time, fix rate and `hAcc` against the UM980 on the same antenna (splitter) or the same spot.
5. Run the INSLIB replay (`BUILDING.md`, "Log tools") on that log.
6. Check the time pulse edge against `NAV-PVT` iTOW as the UM980 PPS was checked.
