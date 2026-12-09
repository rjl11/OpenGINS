# RTOS decision: bare metal on the MCU

## Context
The firmware runs on a dual-core RP2350 ([rp2350-feasibility.md](rp2350-feasibility.md)). The filter needs deterministic 800 Hz timing, while the I/O side (UARTs, Bluetooth, Wi-Fi) is what an RTOS usually helps with. This plan decides whether to run on bare metal or on FreeRTOS. It was first written before the firmware existed, re-evaluated on 2026-11-16 against the built firmware and its bench figures ("Re-evaluation (2026-11-16)"), and settled on 2026-12-07: the MCU stays bare metal, and FreeRTOS is no longer an option for it ("Decision (2026-12-07)").

## Decision (2026-12-07)
Bare metal on the Pico SDK, on both cores, with no planned move to FreeRTOS. Core 0 code is not written to be ready for an RTOS. Earlier versions of this plan kept FreeRTOS on core 0 as a later step on named triggers (the first version named NTRIP over Wi-Fi or SD logging; the re-evaluation below found neither needs it). That option is dropped, and so is the work it asked for (a task-ready split of core 0, a port of `cpu_load.h` to an idle hook).

Core 0 code is still written as separate, non-blocking modules polled from the main loop, with queues or snapshots between them, because the Teensy 4.1 port shares them ([teensy41-aio-port.md](teensy41-aio-port.md)) and small files are easier to place in SRAM one by one, not for an RTOS. The Teensy port runs bare metal too.

## Bare-metal layout
- **Core 1:** only the INSLIB filter, in a plain loop fed by IMU, GNSS, barometer and speed samples from core 0 through `pico_util/queue` (the loop and queues in `firmware/app/nav_core1.c`, the filter logic in `firmware/core/nav_filter.c`). Nothing preempts it, so the 800 Hz timing stays deterministic. How the filter is fed and read: [inslib-nav-suite.md](inslib-nav-suite.md).
- **Core 0:** UART DMA buffers, the receiver (UM98x or ZED-F9P, through `core/gnss_rx.c`) and TM210 parsers, BMP581 driver, the Bluetooth link (NMEA out, RTCM in from SW Maps; built 2026-12-04, `bt/bt_nus.c`), the RTCM forwarder, the receiver and TM210 configuration state machines ([imu-tm210-config.md](imu-tm210-config.md)), the web server, the IMU calibration, the field inputs and the USB log, all polled from one loop in `firmware/app/main.c`. RTCM and commands share UART1 TX → the receiver's COM1 (UART1 on an F9P) through one arbiter (see [rtcm-over-bluetooth.md](rtcm-over-bluetooth.md) and [gnss-um98x-config.md](gnss-um98x-config.md)). The W5500 Ethernet driver (our own register driver with the chip's UDP sockets, or lwIP on MACRAW with `-DETH_STACK=lwip`), with UDP `$PAOGI` output and RTCM in through the same COM1 arbiter, is also on core 0 (code written 2026-11-20, not yet run on a W5500; see [ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md)). Wi-Fi and Bluetooth (BTstack) run in the background via `pico_cyw43_arch_lwip_threadsafe_background` (a build links only one arch library), with no RTOS needed ([web-config-server.md](web-config-server.md)).
- **Core 1 stack:** `nav_suite_update()` needs about 13 KB worst case ([inslib-nav-suite.md](inslib-nav-suite.md)). The Pico SDK's default stacks are much smaller (2 KB per core, `PICO_STACK_SIZE` / `PICO_CORE1_STACK_SIZE`). Give core 1 at least 16 KB, either by raising `PICO_CORE1_STACK_SIZE` or with `multicore_launch_core1_with_stack()` and a static buffer, and check the high-water mark on the bench.
- INSLIB has no OS dependencies and no heap, so it works either way.

## Re-evaluation (2026-11-16)
**The first triggers, and where they stand:**

| First trigger | Now |
|---|---|
| NTRIP client over Wi-Fi | Planned on the Pico (2026-12-06, [ntrip-client.md](ntrip-client.md)) without an RTOS: lwIP's raw TCP API is callback-driven like the web server, and the W5500's TCP sockets are polled. SW Maps' NTRIP over Bluetooth stays ([rtcm-over-bluetooth.md](rtcm-over-bluetooth.md)). Only NTRIPS (TLS) would bring a blocking stack, and it is left out. |
| SD-card logging | Field logging is the USB log mode (`firmware/app/usb_log.c`): 54 kB/s, 0 bytes dropped in 60 s, also while `/status.json` was polled 5 times a second ([wheel-odometry-aiding.md](wheel-odometry-aiding.md), "Field testing"). Raw logging to a microSD on the Pico is planned bare metal (2026-12-08, [sd-card-logging.md](sd-card-logging.md)): FatFs only at file open, data as polled raw sector writes into a preallocated file. |
| Web UI | Built bare metal (lwIP raw API, background arch) and bench-tested: station, AP fallback, config page, settings in flash ([web-config-server.md](web-config-server.md)). This trigger was too pessimistic. |
| Firmware updates, config shell | Firmware updates belong to the companion (SWD, picotool); configuration is the web page. |

**Headroom on core 0 (measured on the Pico 2 W, 2026-11-15, [rp2350-feasibility.md](rp2350-feasibility.md)):**
- Load 15.3–16.1 % with Wi-Fi and Bluetooth up since core 0's own code is built at `-O2` (2026-12-07, 266 MHz; 19–20 % before at `-O3`; 26–27 % with the USB log on, 2026-11-15 at 150 MHz). Figures and dates in [rp2350-feasibility.md](rp2350-feasibility.md) and [teensy41-aio-port.md](teensy41-aio-port.md), "Optimisation level".
- The longest pass is about 2 ms (1.9 ms at `-O2`, 2026-12-07) since the 1 Hz status work was split into three loop passes (2026-12-04; 7–10.5 ms before), and about 4 ms with a Bluetooth client subscribed (the CYW43 driver's busy-waits, [rtcm-over-bluetooth.md](rtcm-over-bluetooth.md)). The IMU DMA ring holds about 146 ms (8 KB at the TM210's 56 kB/s) and the core 1 IMU queue (`IMU_QUEUE_LEN` 128) 160 ms, so the margin is about 35×.
- The next large piece, Bluetooth, is BTstack in the same background arch as lwIP: event-driven callbacks, no task needed.

**What a move would have gained:** nothing. About 10k lines of core 0 code are polled, non-blocking state machines (TM210 and UM980 detect and provisioning, BMP581 re-init, the Wi-Fi join backoff, the IMU calibration, the USB log) that already cooperate in one loop; turning them into tasks gains nothing.

**A timing risk an RTOS does not fix: saving to flash.** `flash_rec.c` pauses core 1 and masks core 0's interrupts for a sector erase plus the program. The IMU auto-calibration saves this way in the background ([imu-auto-calibration.md](imu-auto-calibration.md)), so it happens in the field, not only when someone saves on the web page. A settings save, erase included, took 34 ms on the bench ([web-config-server.md](web-config-server.md)), but a 4 KB sector erase can take hundreds of ms at worst (estimate from typical flash datasheets, not measured; check the flash chip's datasheet), against the IMU ring's 146 ms. Too long an erase drops IMU bytes, and a PPS edge can be missed while interrupts are masked. Measure it (the open item "a save with the IMU at 800 Hz" in `TODO.md`). If it is too long, save only while the unit is still, or less often; FreeRTOS would not change it.

**Verdict:** stay bare metal, made final on 2026-12-07 ("Decision" above).

## Cases that once pointed to an RTOS
These were the triggers for a move. They now get a bare-metal answer:
- **A blocking third-party stack** with only a sockets or RTOS API (TLS NTRIP, MQTT, FatFS with long blocking writes): run it on a Linux companion ([pico2-zero2w-usb-companion.md](pico2-zero2w-usb-companion.md)), not on the Pico, or leave it out.
- **An output that needs lower latency than core 0's longest pass**, for example a low-latency link to a UAV flight controller: split the long pass further (as the 1 Hz status pass was on 2026-12-04; the Bluetooth bursts are the longest now), or serve the output from an interrupt.
- **Core 0 load past about 60 %**, or the longest pass within a few times of the ring margins: move hot polled code to SRAM, poll less often, or move work to a companion.
