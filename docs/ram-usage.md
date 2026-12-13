# SRAM use by feature

Where the RP2350's 520 KB of SRAM goes, feature by feature, to decide what to trim and whether builds per platform (tractor, survey pole, multirotor, fixed wing) are worth making. Measured 2026-12-13 on `8bddf29` from the linker maps (`firmware/build/app.elf.map`) of the default build (`pico2_w`, `PLATFORM=pole`, Bluetooth, OTA, W5500 sockets) and of a plain `pico2`, plus three option builds (Bluetooth off, OTA off, no Wi-Fi / web). Run-time figures (heap, stacks) are from the bench of the same day on a bench Pico 2 W ([TODO.md](../TODO.md), "SRAM trim").

KB here is 1024 bytes. Figures per feature are the sum of its input sections in the map (static buffers, initialised data, and code and constants copied to SRAM), so they are exact for the build measured. Lines marked *estimate* are sums of those parts for builds that don't exist yet.

## Summary

- **The heap has 31.4 KB, 11.5 KB of it used** (32,180 B; the six core 0 → core 1 queues, allocated once at boot, nothing else at run time). About 20 KB is spare. The stacks are measured at 5.7 of 8 KB (core 0) and 10.5 of 20 KB (core 1).
- **Every build carries every feature.** `PLATFORM` only sets the default of a web setting that is read at boot; the features one platform doesn't use (Bluetooth off the pole, the pole code on a tractor, wheel speed and the front unit on the pole) stay in SRAM.
- **Platform builds would free roughly 37 KB (tractor), 40 KB (pole), 54 KB (multirotor) and 77 KB (fixed wing)** (*estimate*, from the per-feature sums below). Those figures don't include trims that work on every platform.
- **Trims that need no platform split** could add up to about 80 KB, depending on how much of lwIP's pools the unit really uses. The largest: the web server's per-transfer JSON copies (21 KB), the lwIP buffer pool (24 KB, size not yet measured against use), the gap that the IMU DMA ring's 8 KB alignment leaves before `.bss` (7 KB today), and the CPU load histograms (8 KB).

## Layout (default build)

| Region | Address | Bytes | What |
|---|---|---|---|
| Vectors, uninitialised | `0x20000000` | 432 | RAM vector table, `.uninitialized_data` |
| `.data` | `0x200001b0` | 140,032 | 128,920 B of **code** run from SRAM (the core 1 filter path and ISRs, `__not_in_flash_func` and the RAM sections in `firmware/link/`), 8,077 B of constants copied for core 1, 3,393 B of initialised data |
| Alignment gap | `0x200224b0` | 6,992 | `.bss` starts at the next 8 KB boundary because `s_imu_rx` (8 KB DMA ring) must be aligned to its size |
| `.bss` | `0x20024000` | 344,652 | static buffers, the core 1 stack (20 KB) among them |
| Heap | `0x2007824c` | 32,180 | to `__HeapLimit` = `__StackLimit` |
| Core 0 stack | `0x20080000` | 8,192 | scratch X + Y (2 KB reserved by the linker, the rest free because core 1 has its own stack) |
| **Total** | | **532,480** | 520 KB |

The features in the next table add up to 496,713 B: `.data` and `.bss` without the section padding, plus 11,756 B of heap.

A plain `pico2` has 31,740 B of heap: it has no Bluetooth or Wi-Fi chip (−20 KB) and no front-unit Wi-Fi link (−3 KB), but adds lwIP over the W5500 (+26.6 KB, mostly the channel queues `s_ch` in `app/eth.c`).

## By feature

Default build (`pico2_w`, pole). "Code" is code and constants in SRAM, "Buffers" static data. Heap figures are the queue allocations traced at boot and are counted under the feature that owns the queue. Platform columns: **●** used, **○** optional (off unless the hardware is there or the user turns it on), **–** not used on that platform (as the firmware behaves today, or as the plans describe the platform).

| Feature | Code | Buffers | Heap | Total | T | P | M | F | Main items |
|---|---:|---:|---:|---:|:-:|:-:|:-:|:-:|---|
| Core 1 filter (INSLIB, `nav_filter`, `nav_core1`) | 87,368 | 25,624 | 10,416 | **123,408** | ● | ● | ● | ● | INSLIB code 77.7 KB (`ins.c` 43.9, `ahrs.c` 8.4, `nav_suite.c` 7.2, `miniblas.c` 6.3, `baro_alt.c` 5.3, geodetic, WMM, UDU), `s_suite` 15.4 KB, `nav_core1.c`'s strings 7.8 KB, queues IMU 7.2 KB, log 1.8 KB, GNSS 0.9 KB, baro 0.5 KB |
| Web server (JSON, pages, POST) | 0 | 57,202 | 0 | **57,202** | ● | ● | ● | ● | `s_doc` 3 × 7 KB (the served documents), `s_slot` 3 × 7 KB (one copy per transfer), `s_scratch` 7 KB, `config_web` 4.3 KB |
| lwIP | 0 | 47,121 | 0 | **47,121** | ● | ● | ● | ● | `PBUF_POOL` 16 × 1.5 KB = 24.5 KB, `ram_heap` 16 KB (`MEM_SIZE`), TCP PCBs and segments 2 KB, DNS, mDNS |
| SD card log | 0 | 35,424 | 0 | **35,424** | ○ | ○ | ● | ● | `s_ring` 32 KB (48 KB until `8bddf29`), FatFs objects 2.3 KB |
| IMU (TM210 / ISM330, calibration) | 0 | 28,848 | 0 | **28,848** | ● | ● | ● | ● | `s_imu_rx` 8 KB DMA ring, calibration buffers (`imu_calib` 7.8 KB, `imu_calib_mag` 4 KB, `imu_calib_lsq` 1.2 KB), `flash_rec` page 4 KB, ISM330 2.6 KB |
| USB (log ring, CDC, TinyUSB) | 2,820 | 25,844 | 0 | **28,664** | ● | ● | ● | ● | log ring 16 KB, endpoint buffers 2.2 KB, CDC 4.2 KB |
| Front camera unit / optical flow | 536 | 24,939 | 0 | **25,475** | ● | – | ○ | – | `s_fn` (`flow_nav_t`) 14.7 KB, trigger / strobe event ring 6 KB, Wi-Fi link queue 2.8 KB, `front_link` 1 KB |
| Math, printf, libc in SRAM | 21,196 | 2,525 | 0 | **23,721** | ● | ● | ● | ● | `pico_printf` 6 KB (core 1's log sink), `pico_double` / `pico_float` 12 KB, libgcc |
| Core 1 stack | 0 | 20,480 | 0 | **20,480** | ● | ● | ● | ● | 10.5 KB used (bench), INSLIB worst case about 13 KB |
| Survey pole | 12,240 | 6,389 | 660 | **19,289** | – | ● | – | – | `pole_aid.c` code 12.2 KB, `s_pole` 5.3 KB, `pole_mount` 0.5 KB, lidar ring 0.5 KB, pole episode queue |
| Bluetooth (NUS, BTstack) | 0 | 17,237 | 0 | **17,237** | – | ● | – | – | `s_tx` 8 KB, `s_rx` 4 KB, RTCM framer 1 KB, BTstack 2.6 KB; 17,620 B with the CYW43 part (Bluetooth-off build) |
| OTA update | 0 | 16,824 | 0 | **16,824** | ● | ● | ● | ● | `s_fifo` 12 KB, `s_sec` 4 KB (the OTA-off build gains exactly this) |
| GNSS receiver | 0 | 12,425 | 0 | **12,425** | ● | ● | ● | ● | RX ring 4 KB, TX 2 KB, F9P parser 3.8 KB, UM98x 1.4 KB, CRC table 1 KB |
| Wheel speed | 612 | 8,816 | 680 | **10,108** | ● | – | – | – | `pulse_in` edge ring 8 KB (512 edges, 0.1 s at 5 kHz), speed queue |
| CPU load meters | 0 | 8,304 | 0 | **8,304** | ● | ● | ● | ● | two 512-bin histograms per core (`cpu_load.h`); a diagnostic |
| NTRIP client | 0 | 5,657 | 0 | **5,657** | ● | ● | ○ | ○ | `s_n` 2.4 KB, frame 1 KB, W5500 TCP staging 2.1 KB |
| Pico SDK runtime | 3,424 | 1,417 | 0 | **4,841** | ● | ● | ● | ● | flash, sync, timer, IRQ chain in SRAM |
| Main loop, settings, other | 0 | 3,005 | 0 | **3,005** | ● | ● | ● | ● | three `settings_t` copies 1.4 KB |
| Wi-Fi chip (CYW43) | 0 | 2,998 | 0 | **2,998** | ● | ● | ● | ● | `cyw43_state` 2.5 KB |
| W5500 Ethernet (sockets) | 88 | 2,286 | 0 | **2,374** | ● | ○ | – | – | RTCM 1 KB, command buffer; 29 KB with lwIP on a `pico2` |
| Log records, fault guard, NTP, console, baro driver, rest | 636 | 2,672 | 0 | **3,308** | ● | ● | ● | ● | NTP queue 0.5 KB, fault stack 0.5 KB, `log_rec` 0.8 KB |

Platform notes:
- **Tractor**: AgOpenGPS (`$PAOGI`), the W5500 for AgOpenWeb, wheel speed and the front camera unit; no Bluetooth (it runs only on the pole) and no pole code. The barometer is optional (GNSS height).
- **Survey pole**: Bluetooth to SW Maps, the pole aid and mount, the TF-Luna; wheel speed and flow are switched off on the pole at run time (`main.c`, sensor settings).
- **Multirotor**: barometer, SD log (no host in flight), a downward flow camera as an option ([plans/optical-flow-aiding.md](../plans/optical-flow-aiding.md)); no wheels, no pole, no Bluetooth. The tractor's front-unit Wi-Fi link (2.8 KB) isn't needed.
- **Fixed wing**: as the multirotor, with no flow ("too high and fast", same plan).

## What option builds save (measured)

| Build | Heap | Gained | What goes |
|---|---:|---:|---|
| default (`pico2_w`, pole, Bluetooth, OTA) | 32,180 | — | |
| `-DOTA=off` | 49,000 | 16,820 | OTA buffers |
| `-DBLUETOOTH=off` | 49,800 | 17,620 | Bluetooth (17,237) and the CYW43 Bluetooth part (368) |
| `-DWEB_MODE=off -DBLUETOOTH=off -DOTA=off` | 190,716 | 158,536 | web server, lwIP, NTRIP, OTA, Bluetooth, Wi-Fi, front-unit Wi-Fi link, NTP; the unit can then not be configured |
| `-DPICO_BOARD=pico2` | 31,740 | −440 | no radio, but lwIP over the W5500 |

All four builds pass `check_ram_path.py`.

## Platform builds (*estimate*)

What a build for one platform could leave out, from the per-feature totals above. It would make the platform a build choice instead of a web setting, and needs a CMake option per feature (none exists yet for the pole code, wheel speed, the front unit or the SD log).

| Build | Leaves out | Freed | Heap then |
|---|---|---:|---:|
| Tractor | Bluetooth 17.6, survey pole 19.3 | about 37 KB | about 68 KB |
| Survey pole | front unit / flow 25.5, wheel speed 10.1, W5500 and its NTRIP path 4.5 | about 40 KB | about 71 KB |
| Multirotor | Bluetooth 17.6, pole 19.3, wheel speed 10.1, W5500 4.5, front-unit Wi-Fi link 2.8 | about 54 KB | about 86 KB |
| Fixed wing | as the multirotor, and flow 22.7 | about 77 KB | about 108 KB |

The core 1 filter (123 KB), the web server and lwIP (104 KB), the IMU and GNSS parts and the USB port are common to all four and dominate. A platform split alone doesn't touch them.

## Trims for every platform

Ordered by size. None of them has been made; the savings are the buffer sizes, and the risks still need a bench check.

| Trim | Saves | Notes |
|---|---:|---|
| Serve the web JSON from `s_doc` without a copy per transfer (`s_slot`) | 21 KB | `TODO.md` "SRAM trim" step 2. Needs another way to keep a transfer from seeing a half-written document (e.g. a sequence number per document and a retry, or double-buffering only `status.json`) |
| Size lwIP's `PBUF_POOL` (16 × 1.5 KB) and `MEM_SIZE` (16 KB) from use | up to ~20 KB | turn on lwIP's stats (`MEMP_STATS`, `MEM_STATS`) on the bench and read the peaks under NTRIP, console and web load first |
| Place the size-aligned DMA rings (`s_imu_rx` 8 KB, `s_gnss_rx` 4 KB, flow `s_rx`) first in SRAM, or in a section of their own | 0–8 KB (7 KB today) | the gap moves as `.data` changes size, so the gain varies with each build |
| CPU load meters: fewer bins, or a build option | up to 8 KB | 2 × 512 bins × 2 arrays × 4 B; a diagnostic |
| Core 1 stack 20 → 16 KB | 4 KB | measured 10.5 KB, INSLIB worst case about 13 KB; the `MSPLIM` guard turns an overflow into a reboot with a reason |
| `nav_core1.c`'s strings (7.8 KB) to flash | up to 7.8 KB | they are in SRAM because all of core 1's constants are (`default_rodata_excludes.incl`); only the log path reads them. Check against the reason core 1 avoids XIP before moving them |
| OTA FIFO (12 KB) shared with a buffer that is idle during an update (the SD ring, the web slots) | up to 12 KB | an update stops logging anyway |
| USB log ring 16 → 8 KB | 8 KB | ring peak 4.6 KB at 53 kB/s on the 2026-12-09 bench |
| Calibration buffers (`imu_calib` 7.8 KB, `imu_calib_mag` 4 KB) in one arena | a few KB | made static on 2026-12-09 to shorten the core 0 stack; the fits don't run at once |

## Main unit with a network coprocessor

Measured 2026-12-13 from the link map of `-DPICO_BOARD=pico2 -DAPP_ROLE=main` (pole, Bluetooth and OTA through the coprocessor; [plans/coprocessor-split.md](../plans/coprocessor-split.md), Phase 5). Static figures only: the run-time ones (heap use, stacks, CPU load) are not yet measured on a bench.

| Build | `.bss` | Heap | What |
|---|---:|---:|---|
| default (`pico2_w`, one board) | 347,132 | 32,180 | as above |
| `pico2`, one board (W5500 lwIP) | 347,572 | 31,740 | |
| `pico2`, `APP_ROLE=main`, before the trims | 276,876 | 102,436 | no lwIP, CYW43, BTstack, httpd, NTRIP session, W5500; adds the link (8 KB receive ring, about 7 KB of link state), the documents' transfer copy (7 KB), the console ring (4 KB) |
| `pico2`, `APP_ROLE=main`, trimmed (the build, 2026-12-13) | 236,976 | **142,336** | the documents not kept (−21 KB) and built straight into the transfer buffer (−7 KB), `ota.c`'s FIFO 4 KB (−8 KB), the console ring 1 KB (−3 KB) |
| coprocessor (`pico2_w`, `coproc`) | 206,304 | 301,888 | Wi-Fi, lwIP, httpd, NTRIP, Bluetooth, the console, its own OTA |

The plan's estimate was about 125 KB more heap than the one-board unit; the trimmed main unit has 110 KB more (2026-12-13, static). The trims:
- **Web documents** (`app/web/web_link.c`): the main unit keeps no copy; the coprocessor serves its own. One `WEB_DOC_MAX` buffer is both `web_json_scratch()` and the link's transfer buffer. A builder asks `web_doc_begin()` first: yes only while no transfer runs and a page wants the document (or the coprocessor hasn't had it this session). Otherwise the document is marked out of date and its source (`web_set_doc_source()`: the status, calibration and settings builders) builds it again once it can go, so no change is lost and nothing is built that no page reads.
- **`ota.c`'s receive FIFO**: 4 KB on the main unit, where the link's credit is its free room (12 KB with httpd).
- **The console's receive ring** (`app/console_link.c`): 1 KB, also the link's credit.

Left as they are: the logging rings (SD 32 KB, USB 16 KB), the core 1 stack (20 KB; 10.5 KB used on the one-board bench), the CPU load histograms (8 KB, wanted for the bench), the link's receive ring (8 KB, 20 ms at 4 MBaud). Not yet measured: whether a page's poll sees the status document as fresh as on a one-board unit (at most one status period late, by design).

## Re-measuring

The table comes from the input sections of the `.data` and `.bss` output sections in `app.elf.map`, grouped by object file and symbol. The heap queues come from an SWD trace with hardware breakpoints on `_malloc_r` / `_free_r` (gdb over a Debug Probe, 2026-12-13). Re-measure after a feature lands; the run-time figures come from `mem` and `nav.stack_used_b` in `/status.json` ([details.md](details.md)).
