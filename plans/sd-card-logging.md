# SD card logging on the Pico

## Context
Tuning INSLIB (noise figures, gates, the barometer offset filter, NHC / ZUPT, wheel and flow aiding) and chasing field problems (a wrong RTK fix, a height bias, a dropped sensor) both need a recording of what the filter was fed, on the vehicle, for hours, with no laptop. Today that recording is the USB log mode (`firmware/app/usb_log.c`, [wheel-odometry-aiding.md](wheel-odometry-aiding.md), "Field testing"): framed binary records with a CRC on the USB CDC port, saved by `firmware/tools/field_log.py record` on a host, then decoded by `field_log.py`, `field_log_1s.py` and replayed by `inslib_replay.c` (`BUILDING.md`, "Log tools"). It needs a host on USB the whole time: dietpi or miniPi on the bench, a laptop in the cab, nothing on the survey pole or a UAV.

This plan adds a microSD card on the Pico that records the same stream, plus the raw sensor bytes the USB log leaves out, with no host. It reverses one line of [rtos-decision.md](rtos-decision.md) ("Raw logging to SD or a USB stick belongs to the companion"): the companion ([pico2-zero2w-usb-companion.md](pico2-zero2w-usb-companion.md)) is an alternative not in the build, and the log is wanted now on all three platforms. It stays bare metal: FatFs is called only when a file is opened or closed, never per record (see "Writing without blocking"), which is the objection to "FatFS with long blocking writes" in that plan.

Datasheets: RP2350 SPI and DMA in `docs/datasheets/RP-008373-DS-3-rp2350-datasheet.pdf`, pin functions in `docs/pico2w-pinout.svg`. The SD Physical Layer Simplified Specification (SPI mode, CMD25 multi-block write, busy signalling, write timeouts) is not in `docs/` yet; add it as `docs/datasheets/sd-physical-layer-simplified-spec.pdf` before writing the driver.

Every rate, size and time below is an estimate, not yet measured, unless it cites a bench result.

**Status (2026-12-09):** steps 1–6 written (no web download, see "Decisions"): `core/log_rec.c` (host test `test_log_rec.c`), `drivers/sd_card`, `app/sd_log.c`, settings version 17, the `SD` status line and `sd` in `/status.json`, `field_log.py` (tested on synthetic SD files). The firmware builds for both boards and `check_ram_path.py` is clean; nothing has run on a card yet, so every bench check in "Steps" and "Verification" is open. RAM (measured 2026-12-09, `app.elf` of the pole `pico2_w` build at `c3313e1`): with the 48 KB ring and FatFs's objects, the heap (end of the static data to `__HeapLimit`) is 31.4 KB, not the 39 KB estimated earlier; peak heap use was 11.9 KB on 2026-12-07, before this logger, so about 19 KB is spare if that still holds (to check on the `MEM` status line while logging). The planned NTRIP client needs about 6 KB of it ([ntrip-client.md](ntrip-client.md), "Resources"). Added the same day: the receiver observation logs (step 7, settings version 18, no PPK test yet), NAV_DEBUG without an INSLIB change (step 9, see the record table) and the card in `docs/wiring.svg`.

## Goals
- **No host:** logging starts at boot when the card is in and the web setting is on, and runs for as long as the unit is powered (no pause at standstill; a full card makes room by deleting the oldest file); survives a power cut (tractor key off, pole battery pulled) with at most the last second or so lost, and no repair of the card needed.
- **Same format as the USB log:** a file on the card is byte for byte what `field_log.py record` would have saved, so every existing tool works on it unchanged.
- **Raw where it matters:** the bytes the receiver and the TM210 sent, and the RTCM the receiver got, so a log can be re-parsed after a parser fix, replayed with other IMU corrections, and post-processed (PPK) on a PC.
- **No effect on the filter:** core 1 untouched; core 0's longest pass stays well under the IMU DMA ring's 146 ms ([rtos-decision.md](rtos-decision.md), "Headroom on core 0").
- Platform-free record building, so the Teensy 4.1 port ([teensy41-aio-port.md](teensy41-aio-port.md)), which has an SD slot on the board, can use it with its own card driver.

## Hardware
**Bus: SPI1, not SDIO.** 4-bit SDIO through PIO needs CLK, CMD and four data pins in a row; no such run is free (GP8–13 are flow and wheel speed, GP16–21 the W5500, GP22 the web switch). SPI mode at 25 MHz gives about 2–2.5 MB/s raw (estimate), some 20× the log rate, so SDIO gains nothing here. SPI0 stays the W5500's alone (a shared bus would put card busy-waits in the Ethernet path).

| Signal | Pin | Function |
|---|---|---|
| SCK | GP14 | SPI1 SCK |
| MOSI (card DI) | GP15 | SPI1 TX |
| MISO (card DO) | GP28 | SPI1 RX (the only free SPI1 RX pin: GP8 was the flow link until 2026-12-25, GP12 speed A, GP24 the CYW43) |
| CS | GP9 | GPIO out (driven by software) |

This keeps GP26 and GP27 free as ADC inputs (the wheel-angle sensor idea in [wheel-odometry-aiding.md](wheel-odometry-aiding.md)); GP28 (ADC2) is the one ADC pin given up. No card-detect pin: the card is found by its answer to CMD0 / CMD8, retried every 5 s while absent. The pins go in `firmware/app/board_pins.h` (`PIN_SD_SPI`, `PIN_SD_SCK`, `PIN_SD_MOSI`, `PIN_SD_MISO`, `PIN_SD_CS`, `SD_SPI_HZ`) and `docs/wiring.svg` (`firmware/tools/wiring_svg.py`), and the pin table in [rp2350-feasibility.md](rp2350-feasibility.md).

**Module:** a plain 3.3 V microSD breakout without a 5 V regulator or level shifter (the common "5 V" modules with an LVC125 buffer work at 3.3 V but add a buffer that some leave driving MISO when CS is high; avoid them). 10 kΩ pull-ups on MISO and the unused DAT1/DAT2, 10 µF + 100 nF at the socket; a card draws up to about 100 mA in write bursts (estimate; check the card's datasheet). **Socket:** hinged or with the card held in place; push-push sockets can lose contact under tractor vibration. **Card:** a high-endurance card (sold for dash cams), SDHC or SDXC. SDUC has no SPI mode.

**Enclosure:** logs are taken off by removing the card (decided 2026-12-08), so the card has to come out without opening the box. Update `hardware/` when the box is next revised.

## What is logged
Everything the USB log carries today (IMU as fed to INSLIB, GNSS BESTNAV, HEADING, BARO, NAV at 10 Hz, SPEED_EDGES, FLOW_EVENT, FLOW_FRAME, TIME, LIDAR, TEXT with the 1 s status report, START, DROPPED), plus new record types, each switchable on the web page:

| Record | Content | Rate (estimate) | Use |
|---|---|---|---|
| CONFIG | at each START and after a settings save: firmware version and build options, `settings_t` without its passwords and keys (until 2026-12-25 with them), receiver type and firmware, TM210 setting values, the IMU calibration and pole-mount records in use | once | a replay knows what the firmware ran with |
| RAW_IMU | TM210 bytes as read from UART0, in chunks, with the Pico time of the chunk | 56 kB/s | the uncorrected TM210 stream (its own counter, Status packets); `tm210_to_imu_csv.py` and `tm210_ep.py` read it after `decode` |
| RAW_GNSS | every byte from the receiver's COM1 (UART1 RX), in chunks | 2–20 kB/s | re-parse after a parser change; with observation logs on, PPK |
| RTCM_IN | each RTCM frame forwarded to the receiver, with its source (USB, BT, Ethernet, NTRIP) | 1–3 kB/s | the base's data for PPK and for "did the corrections arrive" questions |
| NAV_DEBUG | with each NAV record (10 Hz): the INS position, velocity and attitude 1-sigmas (from the UDU factors, as `pos_sd_ned` already was), the residuals INSLIB keeps at the last fusion of each aid (`ins_diag_t`: GNSS position and velocity, speed, body velocity) and its fusion counters (GNSS seen / used / rejected for noise / no history anchor / large residual, chi2 downweights in the INS, AHRS and barometer filters, auto-ZUPT, UDU failures, overconfident epochs). Built 2026-12-09 from INSLIB's own fields, no library change; per-update innovations with their chi2 test still need an INSLIB hook ([inslib-nav-suite.md](inslib-nav-suite.md), "Innovation diagnostics") | 1.2 kB/s | gate and noise tuning without a replay; the GNSS-minus-INS innovation itself can be formed offline from the GNSS and NAV records |

Records keep the USB log frame (sync, type, u8 length, CRC-16): raw chunks are at most 247 bytes of payload after an 8-byte time, so a receiver byte stream is split, never reordered. `USB_LOG_VERSION` goes to 4.

**Receiver observation logs (option):** a web setting "raw observations" adds `RANGECMPB` (UM98x) or `UBX-RXM-RAWX` + `UBX-RXM-SFRBX` (F9P) on COM1 at 1–10 Hz, as items in the receiver's configuration state machine ([gnss-um98x-config.md](gnss-um98x-config.md), [gnss-ublox-f9p.md](gnss-ublox-f9p.md)), in RAM only (not saved to the receiver). Check COM1's budget at 460 800 baud (about 46 kB/s) with BESTNAV and UNIHEADING at 20 Hz before choosing the rate. With RTCM_IN that is a rover + base pair for RTKLIB, which reads the Unicore binary directly, no converter (the user's answer, 2026-12-08).

**Volume:** the USB log measured 54 kB/s on the bench (2026-11-15, without raw records); the rest is estimated. A 32 GB card has about 31 GB usable once formatted.

| Records on | Rate | Hours per GB | 32 GB card |
|---|---|---|---|
| today's USB log stream only | 54 kB/s (measured) | 5.1 h | about 160 h |
| + RAW_GNSS, RTCM_IN, CONFIG | about 65 kB/s | 4.3 h | about 130 h |
| + RAW_IMU (everything) | about 130 kB/s | 2.1 h | about 65 h |
| + receiver observations at 10 Hz | about 145 kB/s | 1.9 h | about 60 h |

RAW_IMU doubles the rate because the TM210 stream (56 kB/s) is already in the IMU records in decoded form; it is worth it while the TM210 parser or the IMU correction is in question, and can be off otherwise.

## Firmware design
**Record builder, shared (`firmware/core/log_rec.c`):** today `usb_log.c` both builds records and owns the USB ring. Split it: `log_rec.c` (platform-free, host-tested) builds a frame once and hands it to every active sink through a small sink interface (`log_sink_t`: `space()`, `put()`), and counts drops per sink. `usb_log.c` keeps the CDC port, the commands, NMEA mode and RTCM in, as a sink. The record functions (`usb_log_imu()` …) become `log_imu()` …; call sites in `main.c` change name only. A sink that is full drops the record and later writes a DROPPED record; one slow sink never makes another drop.

**SD sink (`firmware/app/sd_log.c`)** with its own RAM ring, and a card driver (`firmware/drivers/sd_spi/`):
- **Ring: 32 KB** since 2026-12-13 (48 KB before; cut to give the heap room back, 15.8 KB on `51d01e9`, [TODO.md](../TODO.md), "SRAM trim"). At 130 kB/s (RAW_IMU on) it holds about 250 ms, at the SD specification's write busy limit and with no margin, at 65 kB/s (RAW_IMU off) about 500 ms; watch `sd.dropped_bytes` and `busy_max_us` with RAW_IMU on. With 48 KB (SRAM was 425 of 520 KB in the Bluetooth build, [web-config-server.md](web-config-server.md)) it held about 370 ms at 130 kB/s, more than the SD specification's 250 ms write busy limit for SDHC (from memory of the specification; check it once it is in `docs/`). Cards' real stalls are measured in step 2 and the ring sized from them. Without RAW_IMU the rate halves and the margin doubles.
- **Writing:** the data goes to the card as one open CMD25 multi-block write: each 512-byte block is sent by DMA (SPI1 TX, plus an RX channel into a dummy byte), then the card's busy (MISO low) is polled from the main loop, never waited for in a loop. A block is sent only when 512 bytes are in the ring; every 1 s (and at stop) the partial block is padded with a FILL record and sent, so a power cut loses at most about 1 s.
- **Writing without blocking:** FatFs is not used for the data. At file open, FatFs creates the file and reserves it contiguous at full size (`f_expand(fp, size, 1)`); the sink takes the first sector from the file object and then writes raw sectors with CMD25 from there to the end. The FAT, directory entry and size are written once, before the first byte of data, so a power cut leaves a valid file system and a full-size file whose tail is zeros; `field_log.py` stops at the first sector of zeros (it already resyncs on bad frames). No `f_sync`, no `fsck`.
- **Files:** `LOGnnnnn.BIN`, fixed size (default 256 MiB, about 35 min at 130 kB/s), the number one higher than the highest on the card (found at mount). The next file is opened and reserved while the current one is half full, so a rollover is just a change of start sector. **Full card:** when the free space would not hold the next file, the oldest `LOG*.BIN` is deleted (`f_unlink`, one step per main-loop pass, counted in the status) before the next file is reserved, so logging never stops while the unit is powered. Files the user wants to keep are copied off the card, or renamed to anything not matching `LOG*.BIN`, which the firmware never deletes. The UTC time of a file is in its TIME records; the Pico has no clock at boot to name it by.
- **FatFs calls stay short:** mount, directory scan, `f_open` and `f_expand` run as one step per main-loop pass; the core 0 pass they make is measured (step 2) and must stay under 20 ms. `f_expand` on FAT32 writes the cluster chain (256 MiB in 32 KiB clusters is 8192 FAT entries, 64 sectors per FAT copy, estimate); on exFAT it only marks the allocation bitmap. **exFAT is the format to use** (decided 2026-12-08): format the card exFAT on the PC (a 32 GB SDHC card comes as FAT32; Windows' format dialog offers exFAT). FAT32 cards still mount (FatFs reads both), with a longer reservation step.
- **FatFs:** ChaN's FatFs R0.15, built with `FF_FS_EXFAT 1` (and so `FF_USE_LFN`), as a submodule or vendored copy in `external/` (BSD-style licence; record it in `external/README.md`), with our own `diskio.c` over `sd_spi` (blocking single-sector reads and writes are fine there, they run only at mount and open). Not carlk3's `no-OS-FatFS-SD-SDIO-SPI-RPi-Pico` driver: its writes block, and the stream writer is the part that has to be ours anyway.
- **Card errors:** a write error or a busy longer than 1 s closes the stream, counts an error, and goes back to probing; records meanwhile are dropped and counted. A card pulled while logging is the same case.
- **Core and memory placement:** all on core 0, in flash. Nothing on the core 1 path or in an ISR changes; `check_ram_path.py` must still report nothing. The DMA-complete for SD needs no interrupt (polled), so no new ISR.

**Teensy port:** `log_rec.c` is shared; the Teensy sink writes to its built-in SDIO slot (SdFat's preallocated contiguous file and raw sector writes give the same design). Not part of this plan's steps.

## Settings and status
- **Web settings** (`settings_t`, `firmware/core/settings.c`, the config page): `sd_log` (off / on), `sd_raw_imu`, `sd_raw_gnss`, `sd_rtcm`, `gnss_raw_obs` (off / 1 / 5 / 10 Hz), `sd_file_mib`. Default off until the bench steps pass, then on, raw IMU and raw GNSS on, observations off.
- **Actions** on the web page: start, stop (closes the stream cleanly and writes the last partial block).
- **Status** (`/status.json`, the status page, and an `SD` line in the 1 s USB status report): card present, type and size, free space, file name and fill, bytes/s, ring fill now and peak, longest card busy, dropped bytes and records, write errors, minutes left at the current rate.

## Steps
1. **Split the record builder** into `core/log_rec.c` with the sink interface; `usb_log.c` becomes a sink. Host test (`test_log_rec.c`): frames and CRCs identical to today's for each record type, per-sink drops. Bench: a USB log recorded before and after decodes the same with `field_log.py`.
2. **Card driver and stream writer** (`drivers/sd_spi`, `app/sd_log.c`) with FatFs for mount and open only. Bench on miniPi with two or three cards (one high-endurance, one cheap): sustained 200 kB/s of test records for 1 h; histogram of card busy times; peak ring fill; longest core 0 pass at mount, open, `f_expand` and rollover; core 0 load with and without the SD log. Size the ring from the measured worst busy time.
3. **Existing records to SD**: the same stream as USB, both sinks at once. Check: a 1 h bench log from the card and from USB decode to the same CSVs; `inslib_replay.sh` runs on the card file.
4. **Power cut:** pull power during logging 20 times; each time the card mounts on a PC without repair, the file decodes up to within about 1 s of the cut, and the next boot starts a new file.
5. **New records:** CONFIG, RAW_IMU, RAW_GNSS, RTCM_IN; `field_log.py decode` writes `raw_imu.bin`, `raw_gnss.bin`, `rtcm_in.rtcm` and `config.json`. Check that `raw_imu.bin` through `tm210_to_imu_csv.py` matches the IMU records sample for sample (before the learned correction), and that `raw_gnss.bin` re-parsed matches the GNSS records.
6. **Web:** settings, status, start / stop. No download over the web page: logs come off by removing the card. Fill a test card to check the oldest-file deletion.
7. **Receiver observation logs** (web setting `gnss_raw_obs_hz`: off, 1, 2, 5, 10 Hz; written 2026-12-09, not yet run): on a UM98x `OBSVMCMPB COM1 <period>` and `GPSEPHB` / `GLOEPHB` / `GALEPHB` / `BDSEPHB` / `BD3EPHB` / `QZSSEPHB COM1 ONCHANGED` (manual R1.16, §7.5.67 and the EPH logs; `UNLOG COM1 <log>` to stop), on an F9P `CFG-MSGOUT-UBX_RXM_RAWX_UART1` (`0x209102a5`, every 10 / hz epochs) and `..._SFRBX_UART1` (`0x20910232`) by `CFG-VALSET` to RAM. Sent in the driver's RUN state only and never saved; the UM98x boot check ignores these logs in UNILOGLIST, the F9P's target list doesn't hold the keys, so neither check changes. COM1's budget at 10 Hz is estimated from the UM982's COM3 figures (`OBSVMCMPB` about 21 kB/s at 10 Hz, about 55 % of 460800 with the 20 Hz logs; [gnss-um98x-config.md](gnss-um98x-config.md), bench results 2026-12-13), not yet measured on COM1. Still to do: a PPK test on the pole: the rover's RAW_GNSS and RTCM_IN through RTKLIB against the receiver's own RTK solution.
8. **Upload to a server** (planned 2026-12-11, no code): over the Wi-Fi station or the W5500, with the card as the buffer, in [remote-log-upload.md](remote-log-upload.md). It adds to this logger a 1 Hz summary file (`SUMnnnnn.BIN`) written by the same writer, a CMD18 read path, and the FAT archive bit as the "uploaded" mark, and it changes the full-card rule: uploaded files are deleted first.
9. **NAV_DEBUG:** built from INSLIB's own fields (record table). Per-update innovations with their predicted spread need a hook in INSLIB's `ins_fuse()`: planned in [inslib-nav-suite.md](inslib-nav-suite.md), "Innovation diagnostics" (host replay first, an SD `INNOV` record only if needed).
10. Docs: `BUILDING.md` "Log tools" (taking a log off the card), `firmware/MODULES.md`, the `docs/` pages for settings and status, the record table in [wheel-odometry-aiding.md](wheel-odometry-aiding.md); the SD row in [rtos-decision.md](rtos-decision.md).

## Verification
- 8 h bench run with all records on: 0 dropped, 0 CRC errors in `field_log.py summary`, every IMU sample present, file rollovers with no gap (the record after a rollover follows the one before it in time).
- Core 0: load and longest pass with the SD log on, against the 15–16 % / 1.9 ms with it off (2026-12-07); the IMU and GNSS rx ring overflow counters stay 0.
- Core 1: unchanged timing (the 800 Hz loop's late count), `check_ram_path.py` clean.
- Power-cut test as in step 4.
- A field run on the tractor with the USB host removed, and one on the pole.

## Decisions (2026-12-08)
- **File system:** exFAT, FAT32 still accepted ("Writing without blocking").
- **Getting logs off:** take the card out. Upload to a server is planned since 2026-12-11 (step 8, [remote-log-upload.md](remote-log-upload.md)).
- **PPK:** RTKLIB reads the Unicore raw observations directly; no converter.
- **Run time:** log for as long as the unit is powered, no pause at standstill; a full card deletes the oldest `LOG*.BIN`.
