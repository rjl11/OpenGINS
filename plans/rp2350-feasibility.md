# RP2350 feasibility for INSLIB nav_suite (GNSS 20 Hz, IMU 800 Hz, baro 100 Hz, 10 Hz out)

## Context
**Target board: Raspberry Pi Pico 2 W** (RP2350 plus an on-board CYW43439 Wi-Fi/Bluetooth chip). A plain Pico 2 (same RP2350, no radio) is a build option (`-DPICO_BOARD=pico2`, built 2026-11-26, not yet run on hardware), with the W5500 required for the web page and outputs ([pico-variants-and-options.md](pico-variants-and-options.md), 2026-11-26); the CPU budget below holds for both. The question is whether an RP2350 (2x Cortex-M33 at 150 MHz, single-precision FPU, double-precision coprocessor, 520 KB SRAM) can run INSLIB's `nav_suite` at these sensor rates.

## Answer: yes, with a large margin (estimate, not yet measured)
What INSLIB says about itself:
- Its reference target is a Cortex-M4F at 180 MHz (STM32F429). The library is designed for this class of MCU: no heap, bounded run time, 32-bit float everywhere except GNSS coordinates (`readme.md`, `requirements/req_sys.md`).
- The strapdown runs at the full IMU rate, but the covariance prediction runs at `kalman_update_dt_sec`, which defaults to 20 Hz (`src/ins.h`). So 800 Hz IMU does **not** mean 800 Kalman predictions per second.
- KFCore benchmark on the M4F: prediction takes about 400–600 µs and update about 100–135 µs (the README of KFCore, https://github.com/jnz/KFCore; INSLIB carries the code in `src/` since v1.5.0).
- The worst-case stack for `nav_suite_update()` is about 13 KB (readme, x86_64 figure). That's trivial against 520 KB of SRAM.

Rough CPU budget, scaling the M4F figures to an M33 at 150 MHz:

| Task | Rate | Est. cost | CPU/s |
|---|---|---|---|
| Strapdown mechanisation | 800 Hz | ~15–25 µs | ~2 % |
| Covariance prediction | 20 Hz | ~0.7–1 ms | ~2 % |
| GNSS update (pos+vel) | 20 Hz | ~0.3–0.6 ms | ~1 % |
| Baro altitude filter (3 states) | 100 Hz | <50 µs | <0.5 % |
| AHRS inside nav_suite | 800 Hz / 20 Hz | similar to the INS | ~2–3 % |
| Output 10 Hz | 10 Hz | negligible | — |

That totals roughly **5–10 % of one core**. The second core is free for parsing and I/O. The RP2350's double-precision coprocessor makes the few double operations (lat/lon) cheaper than on the M4F reference.

Since 2026-11-18 the firmware runs the RP2350 at 266 MHz (an overclock, core voltage 1.20 V, set in `firmware/CMakeLists.txt`), so the figures below, taken at 150 MHz, should drop to about 56 % of these values where the work is CPU bound (estimate, not yet measured; flash-cache misses and peripheral waits don't scale).

**Measured on the Pico 2 W (2026-11-15, standing still, single antenna, 20 Hz GNSS, Wi-Fi joined, web page not open, clock 150 MHz):**
- Filter in `FULL`: `nav_suite_update()` takes 256–284 µs on average and 1.54–1.64 ms at worst, so about 21–23 % of core 1 for the filter alone. The worst update is longer than one 1.25 ms IMU tick, so the queue absorbs it (no drops seen). The load meter's figure for the whole core 1 loop in `FULL` is not measured yet (the first meter read 30 %, but its method was wrong, see below).
- Filter in `ATTITUDE_ONLY` (the unit didn't reach `FULL` that day, with the old build either): core 1 about **11 %** (update mean 133 µs), core 0 about **17–19 %**.
- Core 0's idle pass (the loop finding nothing to do) takes 6–7.7 µs, and how long depends on the build: the same loop ran 108 000 or 134 000 idle passes/s after changes elsewhere in the image, most likely through where the code lands in the flash cache. Copying core 1's output on every pass cost about 1.2 µs of it; that copy now happens only after core 1 publishes. The longest pass, about 10.5 ms, was then the 1 Hz pass that prints the status report and builds the status JSON. **Update 2026-12-04 (266 MHz):** that work is split into three loop passes, so the longest pass is about 2 ms (about 4 ms with a Bluetooth client subscribed); core 0 load about 19 % with Wi-Fi, 20 % with Bluetooth too, the idle pass 13 µs (21 µs with Bluetooth) ([rtcm-over-bluetooth.md](rtcm-over-bluetooth.md), "Implementation"). **Update 2026-12-07 (after the `firmware/core/` refactor, core 0's own code at `-O2`, `APP_CORE0_OPT`):** core 0 load 15.3–16.1 %, idle pass 16–17 µs, longest pass 1.9 ms, core 1 9.6 % in INS FULL ([teensy41-aio-port.md](teensy41-aio-port.md), "Optimisation level").
- The load meter (`firmware/app/cpu_load.h`) counts the loop's work passes as busy and charges each idle pass the mean of the typical idle passes. Its first version charged the shortest pass instead; a change that only made that pass shorter raised the reading from 21 % to 27 % with no change in work. The figures are in the status report (`CPU` lines) and in `/status.json` (`cpu`). **Update 2026-12-11:** on the 2026-12-10 pole bench (Wi-Fi, Bluetooth, NTRIP streaming, UM982 at 20 Hz) the core 0 idle pass had grown to about 45 us (idle_min 44.4 us, 12 300 idle passes/s), past the meter's 8192-cycle histogram, so core 0 read 100 % with idle_pass_ns 0. Core 0 now uses 64-cycle bins up to 123 us, with a fallback to the mean idle pass beyond that (host test `firmware/tools/test_cpu_load.c`). Why the idle pass nearly tripled from the 16–17 us of 2026-12-07 is not yet measured; no module polled every pass does enough work to explain it, so XIP cache misses from the polled code added since (NTP server, SD logger, NTRIP client) are the likely cause (an estimate, not yet measured).

## Real risks (I/O and timing, not compute)
1. **TM210 at 800 Hz:** raw data is 49 B per packet and the Status object that follows it 21 B, so 56 kB/s. Run UART at 921600 baud (about 61 % load, the vendor's recommendation for ODR ≥400 Hz), received via DMA. Configuration and conversion: [imu-tm210.md](imu-tm210.md). How samples go into `nav_suite`: [inslib-nav-suite.md](inslib-nav-suite.md).
2. **GNSS: UM980 / UM982 at 20 Hz, or a ZED-F9P at 10 Hz** ([gnss-ublox-f9p.md](gnss-ublox-f9p.md), UBX `NAV-PVT` and `NAV-HPPOSLLH`, the driver picked at boot by `firmware/core/gnss_rx.c`). For the UM98x, use Unicore binary logs (BESTNAVB at 20 Hz, STADOPB at 1 Hz) at 460800 baud rather than heavy NMEA. Also use PPS so GNSS timestamps line up with IMU time. The MCU configures the receiver itself at boot: [gnss-um98x-config.md](gnss-um98x-config.md). A UM982 uses the same UART1/COM1 layout; in dual-antenna mode it adds UNIHEADINGB at 20 Hz (about 1.4 kB/s): [gnss-um98x-config.md](gnss-um98x-config.md).
3. **Timestamping:** INSLIB tolerates measurement delay through a history buffer (`ins.h`). Every sample still needs an accurate capture timestamp, so take it in the ISR or DMA-complete handler.
4. **Execution from flash:** the RP2350 executes code from external QSPI flash through a cache (XIP). To get deterministic timing, put the filter's hot path in SRAM (`__not_in_flash_func` or RAM section placement). The demo firmware runs entirely from SRAM (`copy_to_ram`), but that won't fit once the CYW43439 Wi-Fi firmware and lwIP are linked in, so the image moves to flash with only the core 1 path and the timestamping ISRs in SRAM ([web-config-server.md](web-config-server.md), "Memory layout").

## Verification (when implementing)
1. Cross-compile `src/*.c` (with the KFCore backend, in `src/` since INSLIB v1.5.0) with the Pico SDK (arm-none-eabi-gcc, `-O2 -mcpu=cortex-m33 -mfloat-abi=hard`).
2. Write a bench firmware that replays a recorded INSLIB dataset (`datasets/`) at 800/100/20 Hz through `nav_suite_update()`. It should measure per-call cycles with the core's SysTick (worst case and mean; the RP2350's M33 has no DWT cycle counter) and print the results over USB.
3. Pass criterion: worst case per 1.25 ms IMU tick (with a GNSS update and covariance prediction in the same tick) stays well under 1.25 ms, and average load is below 30 % of one core.
4. Check that the output matches a host build of `replay` on the same dataset.

## Serial port layout (2 hardware UARTs is enough)
A second RP2350 linked over SPI (I2C is too slow for streaming) would work. It does mean two firmwares, a framing protocol and a second chip to keep in sync. The same result is available on one chip:

1. **RTCM3 comes from the phone over Bluetooth and goes into UM980 COM1, the same port as commands and logs.**
   - The UM980 has three identical UARTs, COM1–COM3 (Unicore N4 manual §4). It sits on a ready-made module whose USB-C port is COM3, with COM1 and COM2 on pins. (A second UM982 module has COM1 on USB-C and COM2 / COM3 on connectors.) The Pico uses only the port it is wired to, found at boot. COM3 (USB-C) is left for a PC, and the COM2 pins are not connected. All are set to 460800 and left unlocked.
   - SW Maps on Android runs the NTRIP client and sends RTCM over the same Bluetooth link that carries our NMEA. There is no correction radio.
   - The Pico checks each RTCM frame and writes it to UART1 TX through the receiver driver's TX arbiter (`gnss_rx_send_rtcm()`, then `um980_send_rtcm()` or the F9P's). The arbiter writes only whole frames and whole command lines, so they never interleave ([gnss-um98x-config.md](gnss-um98x-config.md)).
   - **No port is locked** (`CONFIG RXTYPE` is never sent, because of the risk of bricking). COM1 stays at `AUTO` and recognises RTCM by itself.
   - The firmware watches correction age and RTK status in the receiver's solution (BESTNAV on the UM98x, NAV-PVT on the F9P).
   - Details: [rtcm-over-bluetooth.md](rtcm-over-bluetooth.md).
2. **Position output goes over the Pico 2 W's on-board Bluetooth**, so it needs no UART. See "Bluetooth output" below. A W5500 Ethernet module on SPI (UDP `$PAOGI` for AgOpenWeb, RTCM in) is an option turned on from the web config page; code written 2026-11-20, not yet tested with a module ([ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md)).
3. **PIO UARTs are spare capacity.** The RP2350 has 3 PIO blocks with 12 state machines in total. The CYW43439 radio uses one state machine plus a DMA channel for its SPI link (internal pins GPIO23/24/25/29), which leaves 11. The Pico SDK's `pio_uart_tx` / `pio_uart_rx` give one UART per state machine, receiving via DMA, at speeds well beyond 921600 baud. Use them if more serial ports are needed later.

| Port | Device | Direction | Baud |
|---|---|---|---|
| UART0 (hardware) | TM210 IMU | RX raw data, TX config + status request | 921600 |
| or I2C0 (hardware), same pins | ISM330DHCX IMU instead of the TM210 ([imu-ism330dhcx.md](imu-ism330dhcx.md)), INT1 on GP26 | FIFO words by DMA | 400 kHz |
| UART1 (hardware) | UM980 / UM982 COM1, or the ZED-F9P's UART1 | RX binary logs, TX config + RTCM | 460800 |
| On-board CYW43439 (BLE, or Classic SPP as fallback) | Phone (SW Maps) | position output 10 Hz, RTCM in | — |
| SPI0 (GP16–21) | W5500 Ethernet (optional, "Ethernet fitted") | UDP `$PAOGI` out 10 Hz, RTCM in (also to COM1) | ~30 MHz SPI |
| GPIO interrupt | UM980 PPS | time sync | — |
| I2C1 (e.g. GP2/GP3) | BMP581 | — | — |

Notes:
- **Pins:** the GPIO numbers the firmware uses are all in `firmware/app/board_pins.h` (UART0 on GP0/GP1, or I2C0 there for the ISM330DHCX with its INT1 on GP26, I2C1 on GP2/GP3, UART1 on GP4/GP5, PPS on GP6, BMP581 INT on GP7). They are suggestions until the board is wired. The optical-flow camera unit is on the network and takes no pins (GP8, GP10 and GP11 are free since 2026-12-25); see [optical-flow-aiding.md](optical-flow-aiding.md). The wheel / ground-speed inputs take GP12 (input A: a Hall pickup, the ISO 11786 radar or wheel signal, or encoder channel A) and GP13 (input B: encoder channel B), each behind an opto-isolated 12 V input; see [wheel-odometry-aiding.md](wheel-odometry-aiding.md). The microSD card takes SPI1 on GP14/GP15/GP28 with CS on GP9 ([sd-card-logging.md](sd-card-logging.md)). GP27 is proposed (2026-12-11, not built) for the upload-mode switch ([remote-log-upload.md](remote-log-upload.md)), which would take the ADC input kept free for the wheel-angle idea. The Pico 2 W header pinout (physical pin numbers, GPIO alternate functions, power and ground pins) is `docs/pico2w-pinout.svg`.
- **GNSS module:** the UM980 or UM982 is a ready-made module with USB-C (COM3), COM1 RX/TX and COM2 RX/TX on pins, PPS, 5 V and GND. It takes 5 V, so it runs from the 5 V rail, not the Pico's 3V3. Check the module's UART and PPS logic level against the Pico's 3.3 V GPIO on the bench.
- **Receiver firmware upgrades are out of scope for this project.** They are done with UPrecise on a Windows PC over the module's USB-C (COM3), so the firmware needs no passthrough for them.
- UM980 COM2 is not connected to the MCU. It runs at 460800 and is unlocked, so a PC tool on its pins can use it.
- With the Zero 2 W companion, COM2 and PPS also go to the Zero, and RTCM enters COM2 from the Zero instead of COM1 through the Pico ([pico2-zero2w-usb-companion.md](pico2-zero2w-usb-companion.md)).
- All RTCM now passes through the MCU (Bluetooth → UART1 TX → COM1), so it can be logged or checked for free.

## Bluetooth link: output and RTCM in (on-board CYW43439)
- **Client:** SW Maps on Android connects as to a Bluetooth GNSS receiver. It reads our NMEA and sends RTCM from its NTRIP client back over the same link. Our GGA must carry a real position as soon as the UM980 has a fix, because SW Maps forwards it to the caster. See [rtcm-over-bluetooth.md](rtcm-over-bluetooth.md).
- **Profile:** BLE with the Nordic UART Service (NUS), a widely supported "serial over BLE" profile. The Pico SDK supports it through BTstack (`pico_btstack_ble`). If SW Maps' BLE driver doesn't send RTCM to NUS, fall back to Bluetooth Classic SPP, which BTstack also supports on the CYW43439.
- **Payload:** NMEA GGA/RMC at 10 Hz is about 150 B per frame, so 1.5 kB/s, which fits easily in BLE throughput. Dual-antenna mode (UM982) adds `$GNHDT` at 10 Hz, about 0.2 kB/s more. Request a larger MTU (e.g. 247) so each sentence fits in one notification.
- **CPU and timing:** run the CYW43 driver and BTstack on core 0 (`pico_cyw43_arch_lwip_threadsafe_background` with the web server, `pico_cyw43_arch_none` with `WEB_MODE=off`) and the INSLIB filter on core 1. Bluetooth interrupts then don't disturb the filter's timing. RAM cost is in the tens of KB, a small share of the 520 KB.
- **Antenna:** keep metal and the GNSS antenna away from the board edge that carries the Pico 2 W's antenna. Bluetooth and the GNSS L-band are far apart in frequency, but keep the boards physically separated.
- **NTRIP client on the Pico (planned 2026-12-06):** on the Pico's own Wi-Fi (for example a phone hotspot) or the W5500, so SW Maps need not keep running. It feeds the same UART1 TX → COM1 path. See [ntrip-client.md](ntrip-client.md).
