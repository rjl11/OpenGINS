# Pico 2 or Pico 2 W, and the optional parts of the unit

> **Status: step 1 done** (2026-11-26): `-DPICO_BOARD=pico2` builds (no CYW43 code, `fw` banner and `board` in `/status.json` name the board, Ethernet forced on in `settings_load()`, `WEB_MODE` limited to `off` until step 3), in CI too; not yet run on a Pico 2. **Step 2 written** the same day (`-DETH_STACK=lwip`, the default on `pico2`: MACRAW in `firmware/drivers/w5500`, the netif in `firmware/app/eth_netif.c`, ARP and ping only), built, not yet run on a W5500. **Step 3 written** the same day for the plain Pico 2 (the pages over the W5500), built, not yet run; **Step 4 written** the same day (the four UDP channels on lwIP), built, not yet run. Both interfaces on a Pico 2 W and steps 5–7 to do; open items in `TODO.md`.

## Context
> **Note (2026-12-13):** [coprocessor-split.md](coprocessor-split.md) plans a plain Pico 2 as the main unit with a Pico 2 W as network coprocessor. The W5500 then moves to the coprocessor, and the `pico2` build with lwIP on the W5500 described here would be replaced by it.

The OpenGINS unit (the Pico) is the focus of this repo. It must work **standalone**: the front camera unit ([front-camera-unit.md](front-camera-unit.md)), the barometer and wheel odometry are options a unit may not have.

The next tractor build prompted this plan. There the unit sits on the cab roof on an Ethernet LAN with AgOpenWeb (on a Raspberry Pi 5 that may also be the front camera unit), a 4G router with Wi-Fi for an Android tablet, and an autosteer board. On that LAN a **plain Pico 2** (RP2350 without the CYW43439, so no Wi-Fi and no Bluetooth) with a **W5500** is enough. The router, AgOpenWeb and the steering board are outside this repo; the unit's side of that LAN is only what [ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md) already defines.

The design stays universal (tractor, survey pole, UAV), so the Pico 2 W build stays as it is, and the board becomes a build option.

Requirements (user, 2026-11-26):
- **Basic configuration:** IMU (TM210) and GNSS receiver (UM980 / UM982, or a ZED-F9P). Everything else is optional.
- **Pico 2 or Pico 2 W:** chosen at build; what that board allows is then chosen on the web page.
- **Configuration only over the web page** (no USB configuration commands). So a plain Pico 2 needs the W5500 to be configurable.
- **The web page without Wi-Fi** runs on lwIP over the W5500 in MACRAW mode, so `firmware/app/web/` (httpd, the pages, `/status.json`, the settings POST) stays as it is.

Related: [web-config-server.md](web-config-server.md) (the page and its lwIP stack on the CYW43), [rtcm-over-bluetooth.md](rtcm-over-bluetooth.md), [rp2350-feasibility.md](rp2350-feasibility.md) (pins, CPU budget), [pico2-zero2w-usb-companion.md](pico2-zero2w-usb-companion.md) (the other plain-Pico-2 layout, with a Linux companion).

## Configurations
| Part | Pico 2 W | Pico 2 | Turned on by | When absent |
|---|---|---|---|---|
| TM210 IMU | required | required | always | INSLIB stops (mode NONE), outputs carry the receiver's position (`position_best()` in `core/position.c`, exists) |
| UM980 / UM982 or ZED-F9P | required | required | always; receiver and model detected at boot | no position |
| W5500 Ethernet | option | **required** | Pico 2 W: "Ethernet fitted" (`APP_ETH_FITTED`, exists); Pico 2: always on | Pico 2 W: no UDP outputs, page on Wi-Fi only |
| Wi-Fi (web page) | yes | — | build (`WEB_MODE`), page interfaces on the web page | — |
| Bluetooth (SW Maps) | yes (survey pole, built 2026-12-04) | — | build (`-DBLUETOOTH`), platform | RTCM from Ethernet or USB |
| BMP581 barometer | option | option | web setting `sensor_baro`, found on I2C (exists) | no barometric height aiding; the page shows "not fitted" or "not found" (exists) |
| Front camera unit | option | option | automatic: used while its frames arrive on USB or UDP 5800 (exists) | no flow, no TM171 backup IMU, no cab-roll ground point |
| Wheel / radar speed | option | option | web settings ([wheel-odometry-aiding.md](wheel-odometry-aiding.md)) | no speed input |

So the basic unit is TM210 + GNSS on a Pico 2 W, and TM210 + GNSS + W5500 on a Pico 2. Every other part must be allowed to be missing at boot and at run time with no error state beyond its own status chip.

## Board choice: Pico 2 or Pico 2 W
- **Build option:** `-DPICO_BOARD=pico2_w` (default, today's build) or `-DPICO_BOARD=pico2` on the cmake line; `firmware/CMakeLists.txt` already takes `PICO_BOARD` as a cache variable.
- **What the `pico2` build leaves out:** `pico_cyw43_arch_*`, the CYW43 firmware blob, the station / AP code and the AP's DHCP and DNS servers (`firmware/drivers/ap_servers/`), the GPIO22 web-mode switch, the `CYW43_PIO_CLOCK_DIV_INT=3` define (the 266 MHz overclock itself stays). CMake stops with an error on `pico2` with `WEB_MODE=switch`; the `WIFI_*` options are ignored there. `WEB_MODE=always` on a `pico2` means "the page on Ethernet", `off` builds no page (a test build only, since such a unit can't be configured).
- **Pins:** only `firmware/app/board_pins.h` changes. On the plain Pico 2 GP23 (SMPS power-save), GP24 (VBUS sense), GP25 (LED) and GP29 (VSYS/3 on ADC3) are the board's own pins; on the Pico 2 W GP23, GP24, GP25 and GP29 are wired to the CYW43, and the LED, VBUS sense and power-save sit on the CYW43's GPIOs. A status LED, if the firmware uses one, goes through one `board_led_set()` with the two implementations. Nothing else moves: TM210 on UART0 (GP0/1), UM98x COM1 on UART1 (GP4/5) with PPS on GP6, BMP581 on I2C1 (GP2/3, INT GP7), W5500 on SPI0 (GP16–21).
- **Status:** `/status.json` and the USB status say which board the image is for (`board`), and the page hides what that board can't do.
- **Why not one image for both:** a `pico2_w` image on a plain Pico 2 drives the CYW43 bus on GP23–25/29, which are other things there, and the SDK has no board detection. A runtime probe that times out cleanly, so one image serves both, is possible but not planned; to look at if two images become a burden.
- **Choosing on the web page** then means, within the board's limits:
  - Pico 2 W: which interfaces serve the page (Wi-Fi, Ethernet, both), "Ethernet fitted", and Bluetooth on or off (today Bluetooth is a build option started on the survey pole only, with no web setting).
  - Pico 2: nothing to choose about interfaces; Ethernet is always on.
  - Settings that don't apply to the board (Wi-Fi network, Bluetooth, correction source Bluetooth) are kept in the settings record, so a settings record moves between boards, but are not shown.

## The web page over the W5500: lwIP on MACRAW
Today the Ethernet path uses W5500 hardware UDP sockets 0–3 through our own register driver (`firmware/drivers/w5500`, `firmware/app/eth.c`), and the page runs on lwIP over the CYW43 (`firmware/app/web/web.c`, `firmware/app/lwipopts.h`). Instead of writing an HTTP server for a W5500 TCP socket, the W5500 becomes an lwIP network interface, so lwIP serves the same page on it.

### What to borrow from WIZnet
WIZnet's **W5500-EVB-Pico2** (https://docs.wiznet.io/Product/Chip/Ethernet/W5500/w5500-evb-pico2, read 2026-11-26) is an RP2350 board with the Pico 2's pinout and a W5500 on GP16 MISO, GP17 CS, GP18 SCK, GP19 MOSI, GP20 RST, GP21 INT: the pins `board_pins.h` already reserves for the W5500 (chosen in [ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md) to match WIZnet's boards). So:
- The W5500-EVB-Pico2 is a ready target for the `pico2` build, and a Pico 2 with a W5500 module wired the same way runs the same image.
- Its lwIP example, https://github.com/WIZnet-ioNIC/WIZnet-PICO-LWIP-C ("lwIP Example for RP2040, RP2350"; examples `dhcp_dns`, `loopback`, `lwiperf`), has the netif glue in `port/lwip/w5x00_lwip.c` / `w5x00_lwip.h` with its `lwipopts.h`. The file header says BSD-3-Clause; the repo shows no licence of its own, to check before copying.
  - `netif_initialize()`: sets `linkoutput`, `output = etharp_output`, the Ethernet / ARP flags and the MAC.
  - `netif_output()`: copies the pbuf chain into one frame, pads it to 60 bytes, writes it to socket 0 and issues SEND.
  - `recv_lwip()`: each received MACRAW frame starts with a 2-byte length.
  - It runs on ioLibrary (`port/ioLibrary_Driver`). Its SPI clock is a build define, 40 MHz in its README (`_WIZCHIP_SPI_SCLK_SPEED`); ours is about 30 MHz.
- **Plan:** take the glue (credited, its licence kept in the file) and put it on our register driver rather than adding ioLibrary: the driver gets socket 0 open in MACRAW, read one frame, write one frame, and the PHY link bit. Neither the frame format nor the FCS is in the datasheet; WIZnet's ioLibrary (submodule `external/ioLibrary_Driver`, MIT, at `e179197`, read 2026-11-26) shows them in `Ethernet/socket.c`:
  - **Receive** (`recvfrom()`, case `Sn_MR_MACRAW`): each frame in the RX buffer starts with a 2-byte big-endian length that counts itself, so the frame is that length less 2 bytes; it is read, `RECV` is issued, and a frame longer than 1514 bytes closes the socket (`SOCKFATAL_PACKLEN`). 1514 is a frame without its FCS, so the FCS is not handed over.
  - **Send** (`sendto()`): the frame is written to the TX buffer as it is and `SEND` issued, with no CRC added in software, so the chip adds the FCS. The CRC that WIZnet's lwIP glue computes is not needed.
  - The WIZnet-PICO-LWIP-C file licence (BSD-3-Clause header, no repo licence) is still to check before copying its glue.

### What the W5500 datasheet says about MACRAW
From `docs/datasheets/W5500_ds_v110e.pdf` (version 1.1.0; added 2026-11-26), §4.2 Socket Registers:
- **Socket 0 only** (`Sn_MR` P[3:0] = `0100`, "MACRAW mode should be only used in Socket 0"); after OPEN, `S0_SR` reads `SOCK_MACRAW` (0x42).
- **Hybrid stack allowed:** the `MFEN` description recommends it on "if user wants to implement Hybrid TCP/IP stack", so the hardware sockets 1–7 may run beside MACRAW on socket 0. Not needed with lwIP taking all traffic, but it would let a hardware UDP socket stay if one ever has to.
- **`MFEN` (bit 7, MAC filter):** on = only broadcast and frames to the W5500's own MAC; off = every frame on the wire. With it on, **multicast is dropped**, so mDNS (`opengins.local`, 01:00:5e:00:00:fb) would not work. So: `MFEN` off, `MMB` (bit 5, multicast blocking) off, `MIP6B` (bit 4) on to drop IPv6, and lwIP drops the remaining unicast to other hosts. With a plain switch a port sees little foreign unicast; if the load shows on the bench, the fallback is `MFEN` on and the page reached by IP address only.
- **`BCASTB` (bit 6)** blocks broadcast in MACRAW too; it must stay off (ARP, AgIO's scan on 8888).
- **Buffers:** 16 KB of RX and 16 KB of TX memory shared by the 8 sockets, 2 KB each by default, set per socket with `Sn_RXBUF_SIZE` / `Sn_TXBUF_SIZE`, the sum at most 16. With all traffic on socket 0, give it all 16 KB of RX (about 10 full 1514-byte frames) and the others 0, which also covers the RTCM burst the Ethernet plan sizes for.
- **SPI:** the chip is specified to 80 MHz (§1); the 40 MHz WIZnet uses and the RP2350's SPI limits at 266 MHz system clock decide what we run.

### Firmware layout
- **`firmware/drivers/w5500`:** MACRAW on socket 0 next to the register access that exists. In MACRAW all sockets' traffic goes through lwIP, so the hardware UDP sockets 0–3 are no longer used (the datasheet allows hardware sockets beside MACRAW, below; not needed with this layout).
- **`firmware/app/eth_netif.c`** (new): the netif from WIZnet's glue, static IP from the settings (`eth_ip`, `eth_mask`, `eth_gw`, exists), MAC from the RP2350 unique ID with the locally administered bit (as now), link up / down from the PHY. Polled from the core 0 main loop: drain the RX buffer each pass (at least every 1 ms, as `eth.c` now), `sys_check_timeouts()`.
- **lwIP without the CYW43:** `NO_SYS=1` as today; on a `pico2` build lwIP comes from the SDK's `pico_lwip` libraries without `pico_cyw43_arch`, and `lwipopts.h` is shared. On a `pico2_w` with both interfaces lwIP has two netifs, the CYW43's and the W5500's.
- **`firmware/app/web/web.c`:** split into the shared part (httpd, mDNS, the custom files and the settings POST) and the Wi-Fi part (CYW43 start, station, AP and its servers), built only for `pico2_w`.
- **`firmware/app/eth.c`:** its four hardware sockets become lwIP UDP PCBs bound to the Ethernet netif: `$PAOGI` to the subnet broadcast on 9999, RTCM in on 2233 (into `rtcm_frame.c` as now), the front unit on 5800 (flow frames, TM171 batches, the clock sync, `FLOW_MSG_UNIT_CFG`), AgIO's scan and hello on 8888 (`aog_pgn.c`). Their handlers stay; only the send and receive calls change. On a Pico 2 W with Wi-Fi only, nothing here runs, as today with "Ethernet fitted" off.
- **Clock sync** ([front-camera-unit.md](front-camera-unit.md), "Clock sync"): the reply's arrival time is taken when its frame is read out of the W5500 RX buffer, before lwIP handles it, so lwIP's own processing time drops out. The 0.1–0.3 ms accuracy stays an estimate until measured over the W5500.
- **Core split:** all of it on core 0 ([rtos-decision.md](rtos-decision.md)); core 1 is untouched. `python firmware/tools/check_ram_path.py firmware/build/app.dis` must still report nothing for both boards.

### Cost and risks (estimates, not yet measured)
- Flash and RAM: lwIP and httpd are linked today; the `pico2` build drops the CYW43 firmware (a few hundred KB of flash) and adds the netif glue (a few KB). lwIP's pbuf pool must hold a few full frames (1514 bytes each) for RTCM bursts and page loads.
- MACRAW with `MFEN` off hands every frame on the wire to the Pico (needed for mDNS, above), filtered in software. A tractor LAN carries little broadcast (10 Hz `$PAOGI` and AgOpenWeb's own traffic), so the 1 ms poll should keep up; to check with a laptop flooding broadcast.
- SPI: every frame is read whole over SPI, so a page load or a large RTCM burst costs more SPI time than the hardware sockets did. At 30 MHz a 1514-byte frame is about 0.4 ms; try 40 MHz, as WIZnet does.

## Corrections per board
- **Pico 2 W:** Ethernet (AgOpenWeb's NTRIP on UDP 2233, exists) Bluetooth from SW Maps ([rtcm-over-bluetooth.md](rtcm-over-bluetooth.md)) and USB; `rtcm_src` picks (auto / ethernet / bluetooth / usb).
- **Pico 2:** Ethernet or USB ("NMEA on USB" on the survey pole); no Bluetooth.

## Example: the tractor v2
The unit on the cab roof: Pico 2 (or W5500-EVB-Pico2), TM210, UM980 / UM982 and W5500, optionally the BMP581, powered with 5 V from a buck converter on the tractor's 12 V. On the cab's Ethernet switch it meets AgOpenWeb (`$PAOGI` on 9999, RTCM back on 2233, AgIO on 8888), optionally the front camera unit (UDP 5800), and the tablet, which opens the unit's page on port 80 through the router's Wi-Fi. Set up as in [ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md) (static 192.168.5.124, antenna height 0 in AgOpenWeb). The rest of that installation is not designed here.

## Steps
1. **Board option:** `PICO_BOARD=pico2` in `firmware/CMakeLists.txt` with the guards above, `board` in the status, both boards built in one go (a small script or the `BUILDING.md` commands with two build folders). **Done 2026-11-26:** both build without warnings and `check_ram_path.py` is clean for both; the `pico2` image is 401 KB against 826 KB with the CYW43 (`app.bin`) and has no `cyw43_` symbols; CMake refuses `pico2` with `WEB_MODE` always or switch. `board_pins.h` needed no per-board pins (the firmware uses none of GP23/24/25/29), only its comment. CI builds `pico2-tractor`. Not yet flashed on a Pico 2.
2. **MACRAW netif:** the driver additions, `eth_netif.c` from WIZnet's glue, lwIP on the W5500 alone in the `pico2` build; first test: ping and ARP. **Written 2026-11-26:**
   - Driver: `w5500_macraw_open()` (socket 0, `MFEN` off, `MIP6B` on), `w5500_macraw_send()` (waits up to 2 ms for the previous frame), `w5500_macraw_recv()` (the 2-byte length, a bad length drops the buffer and counts `raw_bad`, `rx_us` taken before the read for the clock sync later).
   - `firmware/app/eth_netif.c`: written on our driver after the pattern of WIZnet's `w5x00_lwip.c` rather than copied, so its licence question no longer arises. lwIP `NO_SYS` from `pico_lwip_nosys` (its `sys_now()`), `lwip_init()` once, frames drained 8 per main-loop pass, `sys_check_timeouts()` each pass, short frames padded to 60 bytes.
   - `eth.c` stays the chip's only owner: with `APP_ETH_LWIP` it gives socket 0 all 16 KB each way, sets only the MAC (the chip's IP stays 0.0.0.0 so it doesn't answer ARP or ping itself), opens MACRAW and passes the PHY link to lwIP. `eth_up()` is false in this mode, so the four UDP channels are off until step 4.
   - CMake: `ETH_STACK` `sockets` (default on `pico2_w`) or `lwip` (default on `pico2`); `lwip` needs `WEB_MODE=off` until lwIP runs on both interfaces. The USB `ETH` status has a `lwIP on MACRAW` line with frame counts.
   - Built without warnings for `pico2` (444 KB image, 213 KB bss), `pico2_w` and `pico2_w` with `WEB_MODE=off ETH_STACK=lwip`; `check_ram_path.py` clean on all three. **Not yet run on a W5500:** to check `ping 192.168.5.124` and `arp -a` from a PC on the same switch, the frame counts, and a pulled cable.
3. **Web page over Ethernet:** the `web.c` split; the page, `/status.json` and a settings save on a plain Pico 2; then both interfaces on a Pico 2 W. **Written 2026-11-26 for the plain Pico 2:**
   - `web.c` stays one file: the CYW43 parts (station, AP with its DHCP / DNS servers, LED, RSSI) are under `APP_BOARD_HAS_WIFI`, and the lwIP lock is a macro, the CYW43's lock on a Pico 2 W and nothing on a Pico 2, where lwIP, httpd and the POST handler all run in the main loop (`eth_poll()`). That is simpler than two files, since the shared part is most of it.
   - On a Pico 2 `web_init()` starts lwIP (`eth_netif_init()`), httpd and mDNS; `web_poll()` adds mDNS (`opengins.local`, `_http`) to the W5500's netif once `eth.c` has started it (`eth_netif_get()`). `/status.json` keeps its `wifi` object with state `off` and an empty SSID.
   - CMake: on `pico2`, `WEB_MODE=always` (the default) needs `ETH_STACK=lwip` and links httpd and mDNS without `pico_cyw43_arch` or `ap_servers`; `switch` is refused. USB status: a `WEB on Ethernet` line in place of `WIFI`.
   - Built without warnings: `pico2` with the pages (575 KB, 257 KB bss, no `cyw43_` symbols), `pico2` with `WEB_MODE=off`, `pico2_w`; `check_ram_path.py` clean on all three.
   - **Not yet run:** the pages, `/status.json` and a settings save from a browser on the same switch; `http://opengins.local/`. **Done 2026-11-26:** `config.html` reads `board` from `/status.json` and on a `pico2` hides the Wi-Fi section, the "Ethernet fitted" switch and the Bluetooth correction source, with a note that the W5500 serves the pages (checked in a browser against a mocked `/status.json`). The firmware refuses `eth_fitted` off and `rtcm_src` bluetooth on a Pico 2, and `settings_load()` turns a Bluetooth source from a Pico 2 W record into auto so the record still loads. **Not yet done:** both interfaces on a Pico 2 W.
4. **`eth.c` on lwIP:** the four UDP channels moved, then [ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md)'s verification on both boards. **Written 2026-11-26:**
   - `eth.c` has a small channel layer (`ch_open_all()`, `ch_send()`, `ch_recv()`, `ch_send_us()`) with two backends: the W5500's own sockets (channel k = socket k, as before) or lwIP UDP PCBs bound to any address. The `$PAOGI`, RTCM, front-unit (flow, TM171, clock sync, unit settings) and AgIO code runs on it unchanged in substance, so `eth_up()` is true again in lwIP mode.
   - lwIP backend: each PCB's receive callback runs inside `eth_netif_poll()` right after its frame left the chip, and copies the datagram (up to 600 bytes) into the channel's queue with that read time (`w5500_t.rx_us`): 8 deep for RTCM and the front unit, 2 for AgIO, none for `$PAOGI` (lwIP drops what others send to 9999). A full queue is counted (`rx_queue_full`, on the `lwIP on MACRAW` status line).
   - Clock sync on lwIP: a request's time is the last SEND on socket 0 after `udp_sendto()`. With the unit's MAC in lwIP's ARP table that is the request's own frame; while ARP is still resolving it is the ARP request, earlier, so that request shows a long round trip and the fit leaves it out (the same rule as before). Not yet measured over the W5500.
   - Built without warnings for `pico2` (580 KB, 277 KB bss), `pico2_w` (sockets) and `pico2_w` with `ETH_STACK=lwip WEB_MODE=off`; `check_ram_path.py` clean on all three. **Not yet run:** the Ethernet plan's verification (`$PAOGI` at 10 Hz on 9999, RTCM on 2233 to RTK fixed, AgIO's scan, `flow --udp` and the clock sync) on lwIP and, unchanged code but rebuilt, on the sockets path.
5. **SPI at 40 MHz,** with the frame error count checked.
6. **The basic unit on the bench:** a plain Pico 2 (or W5500-EVB-Pico2) with TM210, GNSS and W5500 only; then the BMP581 added; then the front unit over UDP.
7. **Docs:** `BUILDING.md` (the board option), `firmware/MODULES.md` (the new module), the plans below kept in step.

## Verification
- Both boards build without warnings, and `check_ram_path.py` is clean for both.
- **Pico 2 basic unit** (TM210 + GNSS + W5500): the page and `/status.json` load over Ethernet, a settings change is saved and survives a reboot, the INS runs, and the barometer and front unit show as absent with no other errors.
- Add the BMP581 (setting on): it shows on the page and feeds the height; remove it again: "not found", nothing else changes.
- **Pico 2 W:** unchanged on Wi-Fi alone; with "Ethernet fitted", the page answers on both interfaces and the UDP outputs run.
- On Ethernet, on both boards: `$PAOGI` at 10 Hz to a PC (`nc -ul 9999`), RTCM on 2233 reaches the receiver (RTK fixed), the clock sync with the front unit becomes valid, and a pulled cable leaves core 1's timing unaffected.
- A broadcast flood from a laptop doesn't stall the main loop (its pass time in the status) or drop RTCM frames.
