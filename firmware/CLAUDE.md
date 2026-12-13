# firmware/CLAUDE.md

The Pico firmware's modules and drivers. This loads with the root `CLAUDE.md` (architecture, core split, pins, build) whenever a file under `firmware/` is opened. Its rules still apply here.

## Folders

- `firmware/core/`: the platform-free C11 code, shared with the planned Teensy 4.1 port (`plans/teensy41-aio-port.md`, "Code layout"): every module below except those listed under `app/`, the `tm210`, `um980` and `ublox_f9p` drivers in `core/drivers/`, and `core/web/` (`config_web.c`, `jsonw.c`, `web.h`). Nothing in it includes a Pico SDK, lwIP, TinyUSB or CYW43 header; `firmware/tools/run_host_tests.sh` checks that. It reaches the hardware only through `core/port/` and the headers listed in "Core and port layer".
- `firmware/port/pico/`: the Pico's side of that layer (`port_impl.h`, the PPS interrupt `port_pps.c`, the flash records `flash_rec.c`), the CMake library `port`.
- `firmware/app/`: the Pico-only code: `main.c`, `nav_core1.c`, `roof_imu.c`, `cpu_load.h`, `die_temp.c`, `mem_stats.c`, `fault_guard.c`, `reset_reason.c`, `ota.c`, `field_io.c`, `usb_log.c`, `sd_log.c`, `ntrip.c`, `ntrip_view.c`, `ntrip_net_lwip.c`, `ntrip_net_w5500.c`, `eth.c`, `eth_netif.c`, `radio.c`, `bt/`, `web/web.c`, `web/front_wifi.c`, `web/ntp_wifi.c`, `web/www/` and `lwipopts.h`.
- `firmware/drivers/`: the Pico SDK drivers (below).
- `firmware/link_bench/` and `firmware/coproc_pico/`: the bench firmwares of the network coprocessor link (`plans/coprocessor-split.md`; the Pico 2 W also serves the pages for a main unit built with `-DAPP_ROLE=main`), `coproc.uf2` built with every main build (a `pico2_w` sub-build in `build/coproc`), `link_bench` only by name; `coproc_pico/board_pins.h` names the Pico 2 W's pins (the W5500 on its SPI1, GP10-15). The coprocessor also compiles `app/eth.c`, `app/net_console.c`, `app/ntrip*.c`, `app/web/web.c` and `app/web/ntp_wifi.c` with its own pins (`BOARD_PINS_FILE`). `core/link/` is their shared protocol, `app/link_main.c`, `app/web/web_link.c`, `app/svc_link.c`, `app/console_link.c`, `app/ota_link.c`, `app/eth_link.c` and `drivers/link_pio` the main unit's end.
- `firmware/tools/host/`: the host side of the port layer for the host tests (`port_impl.h`, `uart_dma.h`, the RAM-backed `flash_rec_host.c`).

## Core and port layer

The contract a platform implements for `firmware/core`:

- `core/port/port.h` (each platform's `port_impl.h`): `port_time_us()` (microseconds since boot, the clock every timestamp is on), `port_irq_save()` / `port_irq_restore()` (short critical sections), `CORE_ROM` (a const table that may stay in flash), `CORE_COLD` (a function that may run from flash, off the filter's and the ISRs' path) and `CORE_NOINIT(name)` (a variable left out of the zeroing at boot, `config_web.c`'s request log). On the Pico `CORE_ROM` and `CORE_COLD` are empty and `CORE_NOINIT` is `__uninitialized_ram`.
- `core/port/port_pps.h`: `port_pps_init(pin)` and `port_pps_read()` (edge count and last edge time) for both receivers' time tags; the edge counter is `core/port/port_pps_common.c`, the interrupt `port/pico/port_pps.c`.
- `uart_dma.h`: a `uart_dma_t` with the Pico driver's accessors (`uart_dma_getc()`, `uart_dma_write()`, `uart_dma_rx_snapshot()`, `uart_dma_rx_empty()`, `uart_dma_rx_time()`, ...); the core drivers never read its fields.
- `core/port/flash_rec.h`: records by id (`FLASH_REC_SETTINGS`, `FLASH_REC_IMUCAL`, `FLASH_REC_POLE_MOUNT`), each platform placing them (the Pico: two sectors each at -2, -4 and -6 from the end of the flash).
- `core/web/web.h`: the web server's calls (`web_init()`, `web_poll()`, `web_set_doc()`, `web_set_post_handler()`, `web_locked()`, `web_get_info()`; `config_web.c` goes only through these); the Pico implements them in `app/web/web.c`.
- The filter: `nav_api.h` (the push / get calls `nav_core1.c` implements with its queues) and `nav_filter.c` (the INSLIB logic it runs on core 1, given the queues as `nav_filter_io_t`).

## Modules

The per-module notes (what each module does, its host test, its quirks) are in [MODULES.md](MODULES.md). Grep it for the module you are changing, and add or update its entry there in the same commit.

## Drivers (`firmware/drivers/`)

- `uart_dma`: DMA ring receive, polled transmit.
- `core/drivers/tm210` and `core/drivers/um980`: a parser plus a boot check/provision state machine each; `um980` drives both the UM980 and the UM982. Their protocol code has no state of its own: `um980_bin.c` (Unicore binary framing, CRC-32 and the BESTNAV / UNIHEADING / STADOP decoders) and `tm210_ep.c` (EasyProfile framing, CRC-16, the raw-data and status decoders), host tests `test_um980_bin.c`, `test_tm210_ep.c`. These three drivers are compiled into `app` from `core/drivers/`, with no CMake library of their own.
- `core/drivers/ublox_f9p`: the u-blox ZED-F9P (single antenna, `plans/gnss-ublox-f9p.md`), the counterpart of `um980`, used through `gnss_rx.c`. `ubx.c` (no SDK calls; host test `firmware/tools/test_ubx.c`): UBX framing beside NMEA lines, `NAV-PVT` with the epoch's `NAV-HPPOSLLH` merged in (GPS week and leap seconds from the UTC date), `CFG-VALSET` / `CFG-VALGET`, and the 68-key target list, the same as `firmware/tools/ubx_cfg.py`'s. `ublox_f9p.c`: PPS time tags as in `um980`, and the boot state machine (baud search with `MON-VER`, `CFG-VALGET` of the RAM layer only, `CFG-VALSET` to RAM + BBR + flash with the baud rate last). `rtcm_msm.c` (host test `firmware/tools/test_rtcm_msm.c`): RTCM in through the NavIC MSM epoch fix.
- `bmp581`, `inslib` (CMake wrapper around `external/INSLIB`).
- `ism330dhcx`: the ISM330DHCX roof IMU on I2C0 (`plans/imu-ism330dhcx.md`), compiled with the platform-free `core/drivers/ism330/ism330_fifo.c` (register table, FIFO decoder, chip clock to Pico clock; host test `firmware/tools/test_ism330_fifo.c`). INT1 (FIFO watermark) is read as a level from the main loop, no interrupt; each read is a non-blocking DMA transfer of 12 FIFO words, one repeated-start register read per word. Bus faults or 100 ms without data: bus recovery and a new configuration once a second.
- `tfluna`: the TF-Luna lidar in its I2C mode, polled once per frame (a result kept when its tick moved), on I2C1 beside the BMP581; the settings read back by the first poll, so init never sleeps. Used by the rodless survey pole only.
- `pulse_in`: edge timestamps from the two speed inputs.
- `sd_card`: a microSD card on SPI1 (`sd_spi.c`: a step-per-call probe, blocking sector access for FatFs, and a non-blocking CMD25 block stream by DMA whose data response and busy are polled) with ChaN's FatFs from `external/fatfs` (vendored, R0.15a; our `ffconf.h` here: exFAT, long names, `f_expand`) through `diskio.c`. No interrupt.
- `link_pio`: the main unit's UART to the network coprocessor: PIO TX that waits on CTS before each byte, PIO RX into a DMA ring, DMA TX, RTS from the ring's level. No interrupt.
- `flow_io`: camera trigger PWM, strobe timestamps, receive-only PIO UART for the flow link.
- `w5500`: register-level WIZnet W5500 driver, UDP sockets, a TCP client socket (the NTRIP client's on a Pico 2 W) and the PHY link, non-blocking send; or socket 0 in MACRAW (raw frames for lwIP). `INTn` serves one UDP socket as an arrival stamp (the NTP server's): a falling-edge GPIO interrupt in SRAM, `w5500_int_irq`. The MACRAW frame layout comes from WIZnet's ioLibrary (`external/ioLibrary_Driver`, reference only).
- `ap_servers`: the AP's vendored DHCP/DNS servers.

The GPIO raw handlers each take an SDK shared-IRQ slot, so the app raises `PICO_MAX_SHARED_IRQ_HANDLERS` (a hard assert at boot otherwise). The PWM interrupt is exclusive to `flow_io`.

Each driver in `firmware/drivers/<name>/` (not the three in `core/drivers/`) is a Pico SDK static library with its own `CMakeLists.txt`. The firmware project pulls it in after `pico_sdk_init()` with `add_subdirectory(drivers/<name>)` and `target_link_libraries(app PRIVATE <name>)`. Vendor code is a git submodule in `external/` (FatFs, with no official repository, is a vendored copy: `external/README.md`), compiled into the driver library from its path relative to the driver.

`firmware/drivers/bmp581` is the pattern to follow. It is thin glue around Bosch's API, with I2C timeouts so a stuck bus can't hang core 0, and an INT-pin edge timestamp that is read later by `bmp581_poll()` from the main loop. It is not thread safe and runs on core 0. Driver error codes are below -100, so they don't collide with the vendor's negative codes. It defines `BMP5_USE_FLOATING_POINT` because the RP2350 has an FPU.
