# Pico 2 main unit with a Pico 2 W network coprocessor

> **Status: planned 2026-12-13; Phase 0 code 2026-12-13** (`firmware/core/link/` with its host test, the main unit's PIO UART end `app/link_main.c` + `drivers/link_pio`, and the bench firmwares `firmware/link_bench/` and `firmware/coproc_pico/`); **Phase 1 code 2026-12-13** (the web page and settings over the link: `-DAPP_ROLE=main`, `app/web/web_link.c`, `coproc_pico/co_web.c` with `app/web/web.c` built as `WEB_COPROC`); **Phase 2 code 2026-12-13** (NTRIP, Bluetooth LE and the UDP broadcasts on the coprocessor: `app/svc_link.c`, `coproc_pico/co_svc.c`); **Phase 3 code 2026-12-13** (the front unit's UDP with time stamps and the network console: `app/console_link.c`, `coproc_pico/co_front.c`); **Phases 4 and 5 code 2026-12-13** (updates of both boards through the coprocessor, `app/ota_link.c`, `coproc_pico/co_ota.c`; the main image without lwIP, CYW43, BTstack, httpd or the W5500 driver, `app/eth_link.c`, 102 KB of heap against 32 KB, static figure); none yet run on the bench. The pair (`APP_ROLE=main` + `coproc`) is the one build. All figures are estimates, not yet measured, except where a measured figure from [docs/ram-usage.md](../docs/ram-usage.md) or a datasheet figure is quoted.

## Context
Before the split one Pico 2 W did everything: the sensors and the filter, plus Wi-Fi, the web page, lwIP, Bluetooth, the W5500, NTRIP, the network console and OTA. [docs/ram-usage.md](../docs/ram-usage.md) measured where the SRAM goes. Of the 520 KB, the network side takes about 135 KB (web server 57.2 KB, lwIP 47.1, Bluetooth 17.2, NTRIP 5.7, CYW43 3.0, front-unit Wi-Fi link 2.8, W5500 2.4) and OTA another 16.8. A build without the web page, Bluetooth and OTA had 158.5 KB more heap. That left 32 KB of heap in the default build, and core 0 shared its time between the sensors and the CYW43, lwIP and BTstack polling.

The decisions (user, 2026-12-13):
- **A plain Pico 2 is the main unit, and a Pico 2 W is the network coprocessor.** The coprocessor runs the web page, Wi-Fi, the W5500 Ethernet and Bluetooth. The main unit keeps the sensors, the filter, the SD log and USB.
- **The coprocessor stays on the Pico SDK, bare metal**, so today's network code (httpd, lwIP, BTstack, `drivers/w5500`, `app/ntrip.c`, `ota.c`) moves over as it is, and Bluetooth Classic SPP stays available as the SW Maps fallback ([rtcm-over-bluetooth.md](rtcm-over-bluetooth.md)).

The split of work ("each chip owns whole features") was first studied with a Raspberry Pi Zero 2 W as the companion in [pico2-zero2w-usb-companion.md](pico2-zero2w-usb-companion.md).

Related: [pico-variants-and-options.md](pico-variants-and-options.md) (the `pico2` / `pico2_w` builds and the optional parts), [rp2350-feasibility.md](rp2350-feasibility.md) (pins, CPU budget), [rtos-decision.md](rtos-decision.md) (bare metal, core split), [web-config-server.md](web-config-server.md), [ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md), [ntrip-client.md](ntrip-client.md), [rtcm-over-bluetooth.md](rtcm-over-bluetooth.md), [network-serial-port.md](network-serial-port.md), [ota-update.md](ota-update.md), [front-camera-unit.md](front-camera-unit.md) (UDP link and clock sync), [ntp-server.md](ntp-server.md), [remote-log-upload.md](remote-log-upload.md), [teensy41-aio-port.md](teensy41-aio-port.md).

Datasheets: RP2350: `docs/datasheets/RP-008373-DS-3-rp2350-datasheet.pdf`; Pico 2 W: `docs/datasheets/RP-008304-DS-3-pico-2-w-datasheet.pdf`; W5500: `docs/datasheets/W5500_ds_v110e.pdf`.

## Goals
- **The main unit works on its own.** With no coprocessor, or a dead one, the sensors, the filter, the SD log and USB (`$PAOGI`, NMEA, the log, the console) run as before. A UAV build may leave the coprocessor out. This follows the rule that every optional part may be missing at boot or at run time.
- **The filter's timing doesn't depend on the coprocessor.** The main unit's side of the link is DMA in both directions. It never waits for the coprocessor, and a full or silent link only drops or delays network output.
- **The main unit has no radio or IP code**: no CYW43, lwIP, BTstack, W5500 driver or httpd in its image.
- **One configuration story.** Configuration stays on the web page only. The settings stay owned and stored by the main unit.
- **Universal:** the same two boards on the tractor, the pole and the UAV. The platform picks which coprocessor services run, as the web settings do today.
- **The main unit's side of the link doesn't depend on the coprocessor's chip**: a UART on GP16–19 with flow control, a reset line and a sync line, with the protocol in the platform-free `core/link/`.

## Split of work

| Feature | Main (Pico 2) | Coprocessor (Pico 2 W) |
|---|---|---|
| IMU, GNSS COM1, barometer, TF-Luna, wheel speed, PPS | all | PPS input for the NTP server |
| INSLIB filter (core 1) | all | — |
| SD log | all | reads chunks over the link for remote upload |
| USB CDC (`$PAOGI`, NMEA, log, console) | all | its own USB for debug only |
| Settings record (flash, versions, defaults) | owner, stored in its flash | caches the network part in its flash (see "Settings") |
| Web page, `/status.json`, settings POST | builds the JSON documents | Wi-Fi station / AP `OpenGINS`, httpd, serves the documents, takes the POST |
| Web-mode switch | — | read at boot |
| Bluetooth LE NUS to SW Maps (pole) | produces NMEA; takes RTCM into COM1 | BTstack, NUS, RTCM framer |
| NTRIP client | takes RTCM into COM1, with backpressure | TCP to the caster over Wi-Fi or the W5500 |
| `$PAOGI` / NMEA over UDP (AgOpenGPS, AgOpenWeb) | produces the sentences | sends the datagrams (W5500 or Wi-Fi) |
| W5500 Ethernet | — | on its SPI1, `drivers/w5500` |
| Front camera unit (UDP 5800) | `core/front_link.c`, `clock_sync.c`, `flow_nav.c`, `front_imu.c` as today | forwards the datagrams both ways, stamps arrivals in main-unit time |
| Network console (TCP 9900) | its USB log ring and the second cursor, as today | TCP server; pulls the stream over the link |
| OTA | writes its own A/B partition | takes the upload for either board; its own A/B partition |
| NTP server (2026-12-13) | each epoch's second over the link (`GNSS_EPOCH`) | the server, on its own PPS input |
| Remote log upload (planned) | reads the SD | the HTTP client |

The front unit's logic stays on the main unit, because it feeds the filter and is shared with the Teensy port. The coprocessor only moves its datagrams. This keeps `core/` unchanged and gives the coprocessor a general "UDP socket" service, which `$PAOGI` and the NTP server also use.

### The SD card stays on the main unit
Decided 2026-12-13, after weighing the card on the coprocessor next to the uploader ([remote-log-upload.md](remote-log-upload.md)):
- **The log is written all the time and read rarely.** Everything on the card is produced on the main unit: the record stream of up to 130 kB/s with RAW_IMU on, plus the raw TM210 and receiver bytes and RTCM ([sd-card-logging.md](sd-card-logging.md)). With the card on the coprocessor, every byte would cross the link all the time, a third of its 400 kB/s before the console or OTA. With the card on the main unit, only uploads cross, in bursts, and mostly at home with the sensors stopped.
- **Logging must survive a missing or dead coprocessor.** The UAV may fly without one, and a field log is most useful exactly when the network side misbehaved.
- **Power-cut safety and timing** stay as built: the preallocated file and raw CMD25 sector writes polled from core 0, with no link or second firmware in the path.
- **RAM is no longer the reason to move it:** the main unit gains about 125 KB of heap with the split, so the 32 KB ring costs nothing there.
- Upload then reads the card over the link (`SD_READ` / `SD_DATA`, 32 KB per read, the ring as the read buffer while logging is off) at what the link leaves free, 250 kB/s or more. That is more than a home uplink or the W5500's background upload needs. The coprocessor's own events (Wi-Fi, NTRIP, BLE) go to the main unit as `CO_STATUS` and into the same log.

## The link

### Traffic (estimates)
| Direction | Stream | Rate |
|---|---|---|
| main → co | `$PAOGI` 10–50 Hz + NMEA (BLE, UDP) | up to 10 kB/s |
| main → co | `/status.json` and the other page documents, on request (7 KB each) | about 15 kB/s with a page open |
| main → co | console stream (`log on`, RAW_IMU) | up to 130 kB/s |
| main → co | SD chunks for remote upload | what is left, in bursts |
| co → main | RTCM (NTRIP or BLE) | 1–5 kB/s |
| co → main | front unit: flow frames 100/s, TM171 batches | about 20 kB/s |
| co → main | OTA image for the main unit | about 85 kB/s (1000 KB in 12.2 s on Wi-Fi today), paced by the flash writes |

So up to about 160 kB/s main → co with the console streaming, and much less the other way.

### Choice: UART at 4 MBaud with RTS/CTS
- **Main side:** both hardware UARTs are taken (TM210, receiver COM1), so a **PIO UART** on GP16 (TX) and GP17 (RX), one state machine each, with DMA both ways: RX into a ring as `s_imu_rx` is today, TX from the frame buffer. At 266 MHz a bit is 66.5 PIO cycles. The TX program waits on CTS (GP18) before each byte; RTS (GP19) is driven from the RX ring's fill level.
- **Coprocessor side:** the Pico 2 W's hardware UART0 on GP0–3 with DMA, its own CTS, and RTS as a GPIO from the DMA ring's fill level (see "Pins").
- **Throughput:** 4 MBaud 8N1 is 400 kB/s each way, so the console at full rate takes 40 % of it.
- **Cable:** keep it short (under 20 cm, both boards on one carrier) with a ground beside each signal; 4 MBaud over a loose ribbon needs a scope check in Phase 0.
- **Rejected:** SDIO (the Pico 2 has no SDIO host), USB (no host stack on the main unit). SPI is weighed below.

### SPI or UART between two Picos (evaluated 2026-12-13)
**What the link must carry** ("Traffic" above, estimates): up to about 160 kB/s main → co with the console streaming RAW_IMU, about 30 kB/s the other way, OTA at the flash's pace (about 85 kB/s). 4 MBaud gives 400 kB/s each way, so the console at full rate is 40 % of it. Only a remote upload of the SD card (Phase 6) would want more, and it is a background job that takes what is left.

**The UART can go faster first.** The Pico 2 W's hardware UART0 runs to `clk_peri` / 16 = 16.6 MBaud at 266 MHz, and the main unit's PIO UART (8 PIO cycles a bit) to 33 MBaud. 8 MBaud (divider exactly 2 + 5/64 on the hardware UART) doubles the capacity by changing `LINK_BAUD` and `CO_LINK_BAUD`, nothing else. Its limits are the wiring (scope the edges on the bench wires) and the receive rings: 8 KB on the main unit is 20 ms at 4 MBaud, 10 ms at 8, the longest main-loop pass the ring rides out before RTS (set once per pass) can stop the peer.

**SPI, main unit as master, the Pico 2 W as slave:**
- *Throughput:* the PL022 as a slave takes SCK up to `clk_peri` / 12, 22 MHz at 266 MHz: 2.7 MB/s, about 7 times 4 MBaud. A PIO slave would go faster.
- *Pins:* main GP16-19 are SPI0's RX, CSn, SCK and TX, and co GP0-3 are its SPI0's RX, CSn, SCK and TX: the four link wires stay where they are, only their roles change. A fifth line, co → main "ready / has data" (ATTN), takes main GP21, the sync line's pin; the CS edge of each block then does the sync line's job (the master stamps when it drops CS, the slave stamps the edge in its interrupt, as the sync line's edge today). GP20 stays the reset. The coprocessor's W5500 is on SPI1 (GP10-15) for this reason.
- *Flow control in band:* each block from the slave carries its receive ring's free room, so the master never sends more than fits. That replaces RTS/CTS and the open point below (RTS set once per loop pass can't stop the peer during a long stall).
- *The link layer stays as it is:* COBS frames over a byte stream. A block is padded with 0x00, which the COBS decoder reads as empty frames; go-back-N, credits and sessions are untouched. Only the transport (`drivers/link_pio` on the main unit, the UART half of `link_co.c`) is replaced.
- *Costs:* a new transport on both ends (about 300-400 lines each); the master decides when bytes move, so the main loop starts each block (a DMA exchange of e.g. 512 bytes, 190 µs at 22 MHz) when it has data or ATTN is up, where the UART's DMA runs free; the PL022 slave must have its transmit DMA armed before the master clocks (ping-pong buffers with a sequence number, ATTN only once armed), in CPHA = 1 so CS may stay low across the block; and the time sync moves from its own line to the CS edges, which needs its host test changed.

**Recommendation: stay on the UART.** It already has twice the headroom of the estimated traffic, the transport is written, and the bench hasn't run yet. On the bench: run the soak (Verification 1) at 4 MBaud, count retransmits from RTS stops (`rts_stops`, `retx`) and CRC errors, then the same at 8 MBaud. Move to SPI only if (a) the SD upload should run faster than the UART leaves free, or (b) the soak shows losses from RTS stops that a larger ring doesn't cure. The wiring stays ready for it either way.

### Frames and messages
- **Framing:** COBS frames up to 512 bytes of payload with a CRC-32 (the DMA sniffer on the main unit). A zero byte ends every frame, so the receiver resynchronises after any error.
- Frame header: protocol version, sequence number, the last sequence received correctly (ack), receive credits per stream, payload length. Then one or more messages, each with a type, a stream id and a length.
- **Reliable streams** (RTCM, settings, page documents, OTA, SD chunks, the console): numbered, sent again from the sender's buffer until acked, with go-back-N over a window of 4 frames. **Datagram streams** (`$PAOGI`, NMEA, front-unit datagrams, sync, heartbeats): not sent again; a lost one is gone, as on UDP.
- **Credits are the backpressure.** RTCM from NTRIP goes into the 2 KB COM1 TX ring on the main unit ([ntrip-client.md](ntrip-client.md)). The main unit grants credits from the free space in that ring, and the coprocessor stops reading its TCP socket when it has none. TCP then slows the caster, exactly as it does on the one-board Pico 2 W. OTA uses the same credits, granted as flash writes complete. RTS/CTS only guards the bytes in flight: the coprocessor's main loop may be late while Wi-Fi is busy.
- **Messages** (first set): `HELLO` (both, at link up: firmware version, git hash, protocol version, board), `HEARTBEAT` (both, 10 Hz), `SYNC` (main → co: the main-unit time of the last sync edge), `SETTINGS_NET` (main → co: the network part of the settings), `SETTINGS_POST` (co → main: a web POST body; the main unit replies with the result), `DOC_GET` / `DOC` (co asks for `/status.json` or another document, the main unit streams it in pieces), `NMEA_OUT` (with a sink mask: BLE, UDP port), `UDP_TX` / `UDP_RX` (port, peer, payload, and on RX the arrival time), `RTCM_IN` (with its source: NTRIP, BLE), `CONSOLE` (both ways), `OTA_BEGIN` / `OTA_DATA` / `OTA_END`, `SD_READ` / `SD_DATA`, `CO_STATUS` (co → main: Wi-Fi, Ethernet, BLE and NTRIP state for the main unit's USB status and log).
- **Version mismatch:** both sides compare the protocol version in `HELLO`. On a mismatch, only `HELLO`, `HEARTBEAT` and OTA are served. The web page then shows "main unit firmware does not match", with an update button. Main and coprocessor images are released as a pair from the same commit.
- The framing, the retransmit logic and the message structs go into `firmware/core/link/`. They are platform-free C with a host test (two endpoints joined by a lossy pipe in memory). A Teensy 4.1 could use the same coprocessor ([teensy41-aio-port.md](teensy41-aio-port.md)).

### Time across the link
The front unit's clock sync ([front-camera-unit.md](front-camera-unit.md), "Clock sync") and the TM171 batches need each UDP datagram's arrival time in main-unit time, to well under the sync's 300 µs window. NTP needs the same in the other direction.
- **A sync line**, main GP21 → co GP4. 10 times a second the main unit reads `time_us_64()` and raises the line, with interrupts off between the two (well under 1 µs), and sends the time in a `SYNC` message. It lowers the line a few µs later.
- **On the coprocessor the edge is stamped in its interrupt** (bare metal, about 1 µs). A line fit (offset and drift) over the pairs, like `clock_sync.c`'s, gives the coprocessor main-unit time.
- **The receiver's PPS goes to the coprocessor too** (decided 2026-12-13): co GP5, while it stays on main GP6. One output into two short inputs needs no buffer. It doesn't replace the sync line: there is no PPS before the receiver has time (indoors, cold start), and the front unit needs the link time from boot. What it adds:
  - **The NTP server stamps the second's edge in its own clock** ([ntp-server.md](ntp-server.md)), with no link time fit between the edge and the server. The main unit only labels the second (the receiver's UTC epoch, sent after each edge), which has a whole second to arrive.
  - **A check of the link time fit:** both boards stamp the same edge; the main unit sends its stamp, and the difference to the coprocessor's own stamp mapped through the fit is the fit's error, shown on the status page.
  - **Holdover on the coprocessor** while the link restarts: its clock rate against the PPS is known without the main unit.
- **Datagram arrival times:** on the W5500, by its `INTn` edge, as `eth.c` stamps on the one-board unit. On Wi-Fi, the stamp is taken in the lwIP receive callback, as `front_wifi.c` does. The coprocessor converts the stamp to main-unit time and sends it in `UDP_RX`, so `front_link.c` sees the stamp it got on the one-board unit. The datagram itself is delayed by the link (about 1 ms), which the clock-synced path doesn't care about.

## Pins

### Main unit (plain Pico 2)
Only the W5500 block of `board_pins.h` changes. Everything else stays as it is.

| Main GPIO | One-board unit | With the coprocessor |
|---|---|---|
| GP16 | W5500 MISO | link TX (PIO) → co GP1 (UART0 RX) |
| GP17 | W5500 CS | link RX (PIO) ← co GP0 (UART0 TX) |
| GP18 | W5500 SCLK | CTS in ← co GP3 (RTS, a GPIO) |
| GP19 | W5500 MOSI | RTS out → co GP2 (UART0 CTS) |
| GP20 | W5500 RSTn | co `RUN`, open drain |
| GP21 | W5500 INTn | sync out → co GP4 |
| GP22 | web-mode switch (Pico 2 W) | free |

The main unit holds the coprocessor in reset with GP20, and resets it if its heartbeat stops for 5 s.

### Coprocessor (Pico 2 W)
Wiring diagrams (from `firmware/tools/wiring_coproc_svg.py`): [docs/wiring-coproc.svg](../docs/wiring-coproc.svg) with the TM210, the UM982's COM1 and PPS, the microSD on the main unit and the W5500 on the Pico 2 W; [docs/wiring-coproc-full.svg](../docs/wiring-coproc-full.svg) adds the BMP581, the TF-Luna (rodless pole) and the wheel-speed input stage. The pins live in `firmware/coproc_pico/board_pins.h`.

| Pico 2 W GPIO | Use |
|---|---|
| GP0 / GP1 | UART0 TX → main GP17, RX ← main GP16 |
| GP2 / GP3 | UART0 CTS ← main GP19 (the UART's own CTS); GP3 → main GP18 as a GPIO, set from the DMA ring's fill level each loop (the UART's RTS follows its FIFO, which the DMA keeps empty) |
| GP4 | sync in ← main GP21 (edge interrupt stamp) |
| GP5 | PPS in ← the UM982's PPS (also on main GP6; edge interrupt stamp) |
| pin 3 (GND) | ground wire of the link ← main pin 23 |
| `RUN` (pin 30) | ← main GP20, open drain; 10 kΩ to the Pico 2 W's 3V3(OUT): `RUN`'s own pull-up is only about 50 kΩ, and GP20's default pull-down (36–113 kΩ) is on until the main firmware turns it off, and in BOOTSEL |
| GP10–15 | W5500 on SPI1: SCK, MOSI, MISO, CS, RSTn, INTn (2026-12-13; SPI1 so that SPI0's GP0-3 stay the link's for an SPI link). `app/eth.c` and `drivers/w5500` run on the coprocessor as on the one-board unit (`ETH_STACK=sockets`), with its traffic passed to the main unit over the link |
| `VSYS` (pin 39) | ← main VBUS through a Schottky diode; its own USB still works for flashing |
| 3V3(OUT) (pin 36) | → W5500 |

**Power:** the coprocessor's Wi-Fi transmit peaks run off its own 3.3 V regulator, not the main unit's 3.3 V rail, which is better for the IMU and the receiver than the one-board unit.

## Settings
- **The main unit stays the owner.** The settings record, its versions and migrations, and `settings_load()` stay as they are. The web page's POST goes over the link as `SETTINGS_POST`, and the main unit applies, stores and replies, as `httpd_post_finished()` does on the one-board unit.
- **The coprocessor caches the network part** (Wi-Fi SSID and password, AP, Ethernet addresses, NTRIP caster and mount point, Bluetooth name and on/off, UDP ports) in its flash. So it comes up on the station network even when the main unit is dead, which the OTA path needs. At every `HELLO` the main unit sends `SETTINGS_NET`, and the coprocessor rewrites its cache if it differs. The main unit's copy always wins.
- The page's settings form is built from the main unit's settings table, as today. The coprocessor needs no knowledge of the individual fields beyond the network part.

## Web page
- **Phase 1:** the main unit keeps today's JSON builders (`web.c`'s document functions). The coprocessor keeps the served copies and asks with `DOC_GET` when a copy is older than its refresh interval. The static pages (`www/`) live only in the coprocessor's flash.
- **Later, only if needed:** the main unit sends binary snapshots and the coprocessor formats the JSON. That moves the rest of the web server's RAM, but needs the snapshot structs to be shared, and every new status field then touches both firmwares. Not planned unless the main unit runs short again.
- When the main unit doesn't answer, the coprocessor serves a small page of its own: link state, both firmware versions and the OTA upload.

## OTA and recovery
- **One upload page, two targets:** `POST /update` is the main unit's UF2, `POST /update_co` the coprocessor's own (Phase 4).
- **The main unit's image** streams over the link as `OTA_DATA`. The main unit's `ota.c` writes its own other partition and does the try-before-you-buy reboot as on the one-board unit.
- **A pair update** (both images from one commit) does the main unit first and then the coprocessor, so that the protocol versions agree at the end. A failed image rolls back by itself (A/B), and the coprocessor keeps serving the page either way.
- **Recovery:** a board that doesn't boot is flashed over its own USB (BOOTSEL) or SWD.

## RAM and CPU (estimates, not yet measured)
- **Main unit:** out go the web server's buffers except the documents, lwIP (−47 KB), Bluetooth (−17 KB), CYW43 (−3 KB), the W5500 driver (−2 KB), NTRIP (−6 KB), the front-unit Wi-Fi link (−3 KB) and most of the OTA FIFO (−12 KB). In come the link buffers (RX ring, TX frames, retransmit window: about 8 KB). The `-DWEB_MODE=off -DBLUETOOTH=off -DOTA=off` build (heap 190.7 KB, measured) is the upper bound. Flash: no CYW43 firmware blob in the main unit's image.
- **Core 0 on the main unit** stops polling the CYW43, lwIP and BTstack, and gains COBS encoding and decoding (a few % of core 0 at 160 kB/s, estimate). Measure the change with the CPU load meters in `/status.json` (`cpu_load.h`), with the same load as the 2026-12-13 bench (page polled, NMEA at 10 Hz).
- **Coprocessor:** the network side's 135 KB of the one-board unit, without the sensors, the filter or the SD ring.

## Build layout
- **One build folder makes both images**: the main unit (`APP_ROLE=main`, `app.uf2`) and the coprocessor (`firmware/coproc_pico/`, `coproc.uf2`, a sub-build). `APP_ROLE` picks the link in place of the network sources. `check_ram_path.py` applies as today.
- **On the main unit**, thin `link_*` stand-ins replace the network calls where its modules reach the network (for example `field_io`'s NMEA sinks and `front_link.c`'s send). New: `firmware/core/link/` (the protocol) and `firmware/app/link_main.c` (PIO UART, DMA, the sync line).
- One-board builds (`APP_ROLE=all`) are out of scope for now. The plain `pico2` build with lwIP on the W5500 ([pico-variants-and-options.md](pico-variants-and-options.md)) is replaced by the split, since the W5500 moves to the coprocessor.

## Phases
0. **Link on the bench.** Code done 2026-12-13 (see Status; build and console in BUILDING.md, "Coprocessor link bench"); to do: the soak on the bench. `core/link/` with its host test (lossy pipe, retransmit, credits, version mismatch). The PIO UART with DMA and flow control on the Pico 2, UART0 with DMA on the Pico 2 W, the sync line with its edge stamp. Soak test with the coprocessor's Wi-Fi and BLE busy (Verification 1).
1. **Web page and settings.** Code done 2026-12-13: the main unit (`APP_ROLE=main`) keeps its JSON builders and three 7 KB documents and sends a document (`LINK_MSG_DOC`, in pieces by `core/link/link_blob.c`) when it changed and a page asked for it within 5 s (`DOC_GET`), or once per session; a POST goes as `SETTINGS_POST`, runs the existing handler in the main loop, and the reply (`POST_REPLY`) is released to the browser through httpd's delayed reads; the network settings go as `SETTINGS_NET` at every new session and the coprocessor keeps them in its flash; `CO_STATUS` at 1 Hz is the main unit's `web_get_info()`.
2. **RTCM and NMEA services.** Code done 2026-12-13, without the W5500: the main unit sends its whole `settings_t` (`SETTINGS_ALL`, so `app/ntrip.c` runs unchanged on the coprocessor), the GGA fix and NMEA (`NMEA_OUT` datagrams to Bluetooth or a UDP subnet broadcast); RTCM comes back on the RTCM stream as whole frames over consecutive messages (`RTCM_IN`, source NTRIP or Bluetooth), reframed per source on the main unit and offered to `rtcm_src`, with the stream's credit = COM1's TX room, so the client reads no faster from TCP; NTRIP (`ntrip_client_snap_t`) and Bluetooth (`bt_status_t`) status at 1 Hz. The host test (`test_link`, "RTCM over the link") found and fixed two link bugs: `link_send_room()` counted the open frame's tail and frames that could not be closed (a frame could be cut off partway), and the credit limit took the room against the bytes delivered when the credit went out rather than when the room was measured (overflow).
3. **UDP forwarding with time stamps.** Code done 2026-12-13: the coprocessor binds UDP 5800, stamps each datagram in lwIP's receive callback and sends it on (`UDP_RX`) in main-unit time from the sync line's fit (`link_co_to_main()`; unstamped before the fit, then the main unit takes its arrival); the main unit's `front_link.c` sees the coprocessor as its Wi-Fi via (`svc_link_front_init()`), its datagrams go as `UDP_TX` from port 5800, and a time request's send time comes back (`UDP_STAMP`) to replace the provisional one (`clock_sync_sent_at()`), so the clock sync measures the radio path only. The network console's TCP server (`app/net_console.c`) runs on the coprocessor, its bytes on the CONSOLE stream paced by each end's room (`app/console_link.c` is `net_console.h` on the main unit).
4. **OTA for both boards** and the pair update. Code done 2026-12-13. `POST /update` on the coprocessor is the main unit's UF2: passed on over the link (`OTA_BEGIN`, the bytes on the OTA stream paced by the main unit's `ota.c` FIFO as the credit, the browser's TCP window opened only as they leave) and answered with the main unit's result (`OTA_END`); the main unit writes it with its usual `ota.c` (`ota_set_ack()` in place of httpd's window). `POST /update_co` is the coprocessor's own UF2, written by `ota.c` there (same partition table, TBYB). Each board buys a new image only once the other has answered on the link (`ota_set_buy_gate()`), so an image that can't reach its partner, or the other board's image sent to the wrong URI, falls back at the bootrom's 16.7 s watchdog. The update messages are frozen (numbers and payloads never change) and taken whatever the peer's `LINK_PROTO_VERSION`; every other message is dropped on a mismatch, and the coprocessor's status page says to update the other board. A pair update that changes the message set: update either board, then the other.
5. **Main image without network code.** Done 2026-12-13 for `APP_ROLE=main`: no lwIP, CYW43, BTstack or httpd since Phase 1, and the W5500 driver and `eth.c` left out (`app/eth_link.c`: Ethernet reads as off). Static figures in [docs/ram-usage.md](../docs/ram-usage.md), "Main unit with a network coprocessor"; the run-time ones (heap use, stacks, CPU load) wait for the bench. Measure heap, stack and CPU load as in [docs/ram-usage.md](../docs/ram-usage.md), "Re-measuring", and update that report.
6. Later, with their own plans: the NTP server on the coprocessor ([ntp-server.md](ntp-server.md), "Coprocessor"; code 2026-12-13, `coproc_pico/co_ntp.c`: its own PPS edge, the second's label from the main unit's epochs) and remote log upload from the main unit's SD ([remote-log-upload.md](remote-log-upload.md)).

## Verification
1. **Link soak, 1 h at 4 MBaud:** main → co at full load (`$PAOGI` 50 Hz, console stream with RAW_IMU on, a document every 500 ms) and co → main (RTCM 5 kB/s, front-unit frames 100/s), with the coprocessor's AP serving a page and BLE connected. Expect 0 lost reliable messages, CRC errors counted and recovered, the RTCM byte count equal at both ends, and the main unit's core 1 timing (IMU samples per second, queue high-water marks) unchanged from a run without the coprocessor.
2. **Coprocessor failure:** hold its `RUN` low, or unplug it, while the unit runs. The filter, USB output and the SD log carry on, the main unit logs the link loss, and the link comes back by itself when the coprocessor does.
3. **Main unit failure:** hold the main unit in reset. The coprocessor's page says so and offers the update; nothing else hangs.
4. **Backpressure:** NTRIP from a caster at a high rate (or the raw TCP base stream at MSM7 multi-constellation) for 10 min. No byte is dropped in the COM1 ring, and the receiver reaches RTK fixed.
5. **Clock sync through the coprocessor:** the front unit on the W5500 behind the coprocessor. Offset at the shortest round trip within 20 µs of the result with the W5500 on the main unit (the one-board path), and flow frames still timed by the sync.
6. **Wi-Fi and BLE together:** BLE NUS to SW Maps at 10 Hz while the station is connected and a page is polled: no gaps in the NMEA on the phone and RTCM arriving.
7. **OTA:** update each board alone, and the pair; a bad image on either board rolls back.
8. **RAM and CPU:** Phase 5 numbers into [docs/ram-usage.md](../docs/ram-usage.md).

## Open points
- The PIO UART's flow control at 4 MBaud under Wi-Fi and BLE load on the coprocessor; Phase 0.
- RTS on both Pico ends is set from the DMA ring's level once per main-loop pass, so it can't stop the peer during a stall longer than the ring (20 ms on the main unit, 40 ms on the Pico 2 W); the link then loses those frames and sends them again. A hardware RTS would need the receive DMA to stop at a full ring. Measure the main loop's longest pass in the soak before deciding.
- The enclosure: the two boards on one carrier with the W5500.
