# Ethernet output with a W5500, compatible with AgOpenWeb

> **Status: code written, not yet tested with a W5500** (2026-11-20; on hold from 2026-11-06 until then). The driver is `firmware/drivers/w5500` (register level, UDP only, in place of ioLibrary), the app module `firmware/app/eth.c`. The web config page has an "Ethernet fitted" switch (off by default, `APP_ETH_FITTED`) and the static IP address, mask and gateway, all applied live (settings version 10). While it is off the pins are left alone. Fitted: `$PAOGI` goes to the subnet broadcast on UDP 9999 on any platform while the link is up (USB stays tractor-only, and `paogi off` / `log on` hold only USB); RTCM on UDP 2233 is put back into frames (`firmware/core/rtcm_frame.c`, host test `firmware/tools/test_rtcm_frame.c`) and queued whole for COM1 through `um980_send_rtcm()`, only while the receiver is in RUN. The GNSS port's UART TX ring went from 512 to 2048 bytes for whole frames (the size is set per port; the IMU port keeps 512). Status: the `ETH` and `RTCM` lines on USB, `eth` and `corrections` in `/status.json`. Also done: one correction source at a time (`firmware/core/rtcm_src.c`, web setting `rtcm_src`: auto / ethernet / bluetooth / usb; Bluetooth and USB feed it since 2026-12-04), socket 2 for the front camera unit (flow frames on UDP 5800 and the clock sync with it, [front-camera-unit.md](front-camera-unit.md)), socket 3 answering AgIO's scan and hello on UDP 8888 (`firmware/core/aog_pgn.c`; host test `firmware/tools/test_aog_pgn.c` covers both). Verification below is still to do.
>
> **The sentence is already sent on USB** (2026-11-16): on the tractor platform, `firmware/core/paogi.c` formats `$PAOGI` as described below and `main.c` sends it on the USB serial port at 10 Hz, between the status report's text lines (readers skip lines that don't start with `$`). The USB command `paogi off` stops it, `paogi on` starts it again, and the USB log mode (`log on`) holds it. The Ethernet channel will reuse the same formatter. Since 2026-11-20 the position is the true ground point when the antenna height is set ("Position point" below). Choices made there: PPP counts as quality 1; roll and pitch are sent whenever the filter has an attitude on a live IMU (also from the AHRS while the INS is not navigating), the heading only from the INS in FULL or COASTING and only while its yaw 1-sigma is at most `APP_PAOGI_HEADING_MAX_SD_DEG` (1°, an estimate; with a single antenna the yaw drifted 4° in a minute standing still in FULL, bench 2026-11-16); the yaw rate is the mean bias-corrected gyro over the 100 ms, turned into the NED yaw rate. Host test: `firmware/tools/test_paogi.c`.

> **Plain Pico 2 (planned 2026-11-26):** on a Pico 2 without the CYW43 the W5500 is required and always on, and the web page is served over it by lwIP on the W5500 in MACRAW mode; the four hardware UDP sockets below then become lwIP UDP PCBs with the same ports and handlers (written 2026-11-26 as `ETH_STACK=lwip`, the default there; the sockets stay the default on a Pico 2 W; not yet run on a W5500). See [pico-variants-and-options.md](pico-variants-and-options.md).

## Context
Add a WIZnet W5500 Ethernet module on SPI so the device sends its position over wired UDP to [AgOpenWeb](https://github.com/AgOpenGPS-Official/AgOpenWeb) (and AgOpenGPS/AgIO) on the tractor network. BLE output stays as it is. Ethernet is an extra channel, not a replacement.

## What AgOpenWeb expects
Read from AgOpenWeb's `develop` branch at commit `e68dcfee` (2026-11-10): `Docs/GPS_RECEIVERS.md`, `Docs/PGN.md`, `Plans/RTCM_FORWARDING_PLAN.md`, and in `Shared/AgOpenWeb.Services/`: `NmeaParserServiceFast.cs`, `UdpCommunicationService.cs`, `NtripClientService.cs` and `RtcmQueue.cs`.

- **UDP only.** AgOpenWeb opens no serial ports. GNSS text datagrams are received on port **9999**, the module port. Ports 2211 (GPS1) and 2222 (GPS2) are for a bridge that keeps two receivers apart; this device uses 9999.
- **Text input, not binary.** The accepted inputs are:
  - `$PANDA` (single antenna + IMU) and `$PAOGI` (dual antenna), the AiO board's sentences.
  - `$KSXT`.
  - The standard set: `GGA` or `GNS`, plus `VTG`, `HPR`, `HDT`, `THS` in any combination, grouped by epoch.
  - Unicore INS logs: `#INSPVAXA`, `#INSPVAA`, `%INSPVAXSA`, `%INSPVASA`, with the CRC-32 checked.
  - Binary PGN 214 is **not** accepted as input; AgOpenWeb only sends it.
- **Who owns the heading depends on the sentence:**
  - `$PANDA` field 12 is taken as a raw **IMU heading**. AgOpenWeb fuses it with its own fix-to-fix heading.
  - A `$PAOGI` heading and an `#INSPVAXA` azimuth are taken as ground truth, with no fusion on the host.
- **No hello is needed.** Any datagram starting with `$`, `#` or `%` marks its sender as the GPS source, for 10 s.
- **RTCM comes back** from AgOpenWeb's built-in NTRIP client on UDP port **2233**:
  - It is sent unicast to the GPS source's address. It goes to subnet .255:2233 instead when the source is unknown or the "broadcast only" setting is on, so listen for both.
  - The datagrams are at most 256 bytes, 25 ms apart on average. When the sender catches up, the gap shrinks to 10 ms. The bridge contract's ceiling is 512 bytes and a 10 ms gap.
  - The app frames the caster's stream into whole RTCM messages before queueing, but a datagram is a 256-byte chunk of that queue, so an RTCM message can span datagrams. If the mount point sends no RTCM 3, the stream is forwarded byte for byte.
- **Line format:** each datagram holds one or more whole lines, `$…*hh\r\n`. One line per datagram, sent as soon as it is complete, is preferred. NMEA checksum: 8-bit XOR of the bytes between `$` and `*`, two hex digits.

## Output format: `$PAOGI` at 10 Hz
The device sends **only `$PAOGI`**, on a UM980 and on a UM982 alike. `$PANDA` is not sent (decision 2026-11-10): AgOpenWeb would treat its heading as a raw IMU heading and fuse it with its own fix-to-fix heading, although ours is already the INS yaw. A `$PAOGI` heading is taken as it is. The AgOpenWeb-HAT daemon makes the same choice: it sends `$PAOGI` whenever the receiver has a dual heading or an INS (https://github.com/chriskinal/AgOpenWeb-HAT, `core/src/nav.cpp`, commit `e4bd9ef`, read 2026-11-10). The fields are below, numbered as in AgOpenWeb's parser:

```
$PAOGI,time,lat,N/S,lon,E/W,fix,sats,hdop,alt,age,speed,heading,roll,pitch,yaw_rate*XX
```

| # | Field | What to send | How AgOpenWeb reads it |
|---|---|---|---|
| 1 | time | UTC hhmmss.ss from the UM980 | not used for position |
| 2–3 | lat, N/S | DDMM.MMMMMMM (7 decimals ≈ 2 mm) | S negates |
| 4–5 | lon, E/W | DDDMM.MMMMMMM | W negates |
| 6 | fix | see "Fix quality" below | raw integer, GGA scale |
| 7 | sats | from the UM980 | raw |
| 8 | hdop | from the UM980 | raw |
| 9 | alt | metres **above mean sea level**, as in GGA: the INS ellipsoid height minus the receiver's undulation | raw |
| 10 | age | age of corrections, seconds. **Leave it empty when there are no corrections** | raw; empty shows "—" instead of 0.0 |
| 11 | speed | knots | ×0.514444 → m/s |
| 12 | heading | INS yaw in degrees, float (0–359.99). **Empty while the heading is not valid** | float, taken as the dual-antenna heading with no host fusion. Empty = no heading this epoch, and AgOpenWeb falls back to its fix-to-fix heading |
| 13 | roll | INS roll in degrees, float. Empty while the attitude is not valid | float. Empty = no roll. Read whether or not the heading is present |
| 14 | pitch | degrees | raw, no scaling |
| 15 | yaw rate | deg/s | raw, no scaling |

Pitfalls:
- **Never send 0 for an unknown heading.** 0 is read as north, and AutoSteer would steer on it. Leave the field empty. `$PAOGI` has no 65535 sentinel; that belongs to `$PANDA`.
- **Heading and roll are plain degrees**, not the ×10 integers of `$PANDA`.
- **Number formats that are known to work** (the AgOpenWeb-HAT daemon's `$PAOGI`, `core/src/nav.cpp`): time as `hhmmss.s`, minutes of latitude and longitude with 6 decimals, altitude with 3 decimals, heading with 1 decimal, roll and yaw rate with 2, pitch as a whole number. Round the coordinates in whole units of the last digit before splitting degrees and minutes, so 59.9999999' carries into the degrees and never prints as 60. We use 7 decimals of minutes for 2 mm resolution, which the parser also accepts.
- **Three things to avoid**, seen in the AiO v26 Teensy firmware's `$PAOGI` builder, which the HAT formats above come from (https://github.com/AgOpenGPS-Official/Firmware_Teensy_AiO_26, `lib/aio_navigation/NAVProcessor.cpp`, `NMEAMessageBuilder.h` and `GNSSProcessor.cpp`, commit `2551bff`, read 2026-11-10, GPL v3):
  - It hard-codes 18 leap seconds for GPS → UTC. Ours come from the binary header ([gnss-um98x-config.md](gnss-um98x-config.md)).
  - It holds the GPS seconds of week in a 32-bit float. Above 524288 s (the last day of the week) a float's step is 1/16 s, too coarse for a 10 Hz time field. Keep time as integer milliseconds or a double.
  - Its number formatter cuts off the extra decimals instead of rounding.
- The sentence ID must be exactly `$PAOGI`, with no talker prefix.
- All 15 fields must be present, so keep the commas of empty fields and send yaw rate even when it's 0.
- **AgOpenWeb settings to check on the bench:** `$PAOGI` counts as a dual-antenna source, so its heading source must be set to dual, and its "Dual Heading Offset" stays 0 because the INS yaw is already the vehicle heading. The AiO v4.5 firmware at https://github.com/renatorgr/Boards (README, "Output to the program", read 2026-11-10) sends `$PAOGI` with AgOpenGPS's heading source set to "Dual", which supports this; AgOpenWeb's own setting is still to be checked.

**Position point (changed 2026-11-20):** send the **true ground point** below the GNSS antenna whenever the antenna height (`ant_height_m`) is set. It is the INS position moved to the antenna by the IMU → antenna lever arm, then down by the antenna height along the body down axis (`firmware/core/ground_point.c`, `position_best()` in `firmware/core/position.c`). With no antenna height it is the antenna itself.
- **AgOpenWeb / AgOpenGPS:** run with an antenna height of 0, so their own roll compensation adds nothing. Their pivot offsets (forward and sideways from the pivot) stay as they are, since the point is still below the antenna.
- **Why:** this device has the attitude, and later the split between cab and chassis roll from a second IMU on the chassis ([front-camera-unit.md](front-camera-unit.md)). One roll times the antenna height on the host can't do that.
- **Bench check:** with the antenna height 0 in AgOpenWeb, the position shown must not move when the unit is rolled.

The earlier rule sent the antenna and left the roll compensation to AgOpenWeb.

**Fix quality:**
- Pass the UM980 quality through (4 = RTK fixed, 5 = float, 2 = DGPS, 1 = single) while GNSS updates are fresh.
- Send 6 (dead reckoning) when GNSS has been missing for more than about 1 s while the INS is coasting. AgOpenWeb's fix validator has a minimum quality that decides whether a quality-6 fix is used (`Plans/GPS_RECEIVER_SENTENCES_PLAN.md`); check its setting on the bench.
- While the filter isn't navigating (aligning, or the IMU lost), send the receiver's own fix at the antenna with the receiver's quality, as a plain RTK receiver would, with an empty heading; roll and pitch only while the filter has an attitude on a live IMU. Send 0 only when there is no position at all (decision 2026-11-16, replacing "0 whenever the filter isn't navigating": that would stop AgOpenGPS from steering on a good RTK fix every time the IMU drops). There is no output pause for a config change in the firmware (a settings write pauses core 1 for a moment only), so nothing is sent for one; if a pause is added, send 0 during it.
- Send an empty heading field while the filter is aligning, its yaw is not valid, or its yaw 1-sigma is above `APP_PAOGI_HEADING_MAX_SD_DEG` (single antenna before the vehicle has driven), and an empty roll field while the attitude is not valid.
- **What the AiO v26 firmware sends for a receiver with its own INS** (a UM981; `GNSSProcessor.cpp`, `parseINSPVAXA`, same repo and commit as above). It is a data point for the choice of 6, not a rule:
  - The position type sets the quality: `INS_RTKFIXED` 4, `INS_RTKFLOAT` 5, `INS_PSRDIFF` 2, `INS_PSRSP` 1.
  - A free-running INS (`INS_SOLUTION_FREE`) is sent as **1, not 6**, and `INS_INACTIVE` as 0. So AgOpenGPS setups fed by this firmware never see quality 6 from it. Whether AgOpenWeb steers on a 6 is still the bench check above.
  - It sends `$PAOGI` during INS alignment even without a fix. Satellites (12) and HDOP (0.9) are fixed placeholders, because INSPVAXA has neither, and the age field carries INSPVAXA's "time since update". We have the real values from BESTNAVB and STADOPB.

**Sign conventions (to verify on the bench):** heading clockwise from true north, roll positive with the right side down, yaw rate positive clockwise. Check each one against AgOpenWeb's display before trusting it. The AgOpenGPS V4.1 Teensy firmware (https://github.com/gunicsba/AgOpenGPS_Boards, `TeensyModules/V4.1/Firmware/Autosteer_gps_teensy_v4_1/zHandlers.ino`, commit `f57c395`, read 2026-11-10) documents the same conventions for these sentences: roll positive with the right side down, pitch positive nose up, altitude always in metres above mean sea level. It writes the `$PAOGI` heading and roll with two decimals and sends a yaw rate of 0.

**Not planned:** a choice of output sentence. `#INSPVAXA` (the Unicore INS log AgOpenWeb decodes for the UM981) would also hand over the INS solution as it is, but it has no HDOP or correction age and needs the Unicore header and a CRC-32. GGA+VTG+HPR would serve other AOG tools. Neither is needed while `$PAOGI` works. For reference, the AiO v4.5 firmware (same repo) switches to the standard set (`GGA`, `VTG`, `THS`, and `HPR` from an IMU talker, one line per datagram) while AgOpenWeb sends its hello, and to `$PAOGI` / `$PANDA` otherwise.

**Later option: the lever arm from AgOpenWeb.** AgOpenWeb sends the vehicle geometry (antenna and IMU positions) in PGN 247. The AgOpenWeb-HAT daemon turns it into a UM981's INS lever arm (`core/include/aow/ins_setup.h`), only with steering off and the vehicle stopped, and only when it differs by more than 1 cm. The same message could fill our `gnss_leverarm_b` instead of typing it on the web config page. Its frame is X right, Y forward, Z up, so it needs converting to FRD. Not planned for the first Ethernet build.

## Hardware and pins
**On the pair the W5500 is on the coprocessor's SPI1, GP10–15** ([coprocessor-split.md](coprocessor-split.md), "Pins"); the main unit's GP16–21 carry the link. The table is the one-board unit's wiring.

| W5500 | Pico 2 W |
|---|---|
| MISO | GP16 (SPI0 RX) |
| CS | GP17 |
| SCK | GP18 |
| MOSI | GP19 |
| RST | GP20 |
| INT | GP21 |

- These are the same pins as WIZnet's W5500-EVB-Pico and W5500-EVB-Pico2 (RP2350, Pico 2 pinout), so their examples run without changes, and the W5500-EVB-Pico2 is itself a target for the plain Pico 2 build ([pico-variants-and-options.md](pico-variants-and-options.md)).
- The BMP581 moves to I2C (e.g. I2C1 on GP2/GP3), so SPI0 is the W5500's alone.
- SPI clock about 30 MHz.
- The W5500 draws about 130 mA at 3.3 V when linked. Check the Pico 2 W 3V3 regulator budget, or power the module from its own regulator.
- Use a module with an integrated RJ45 and magnetics. For a tractor, use a sealed connector (e.g. M12 D-coded) on the enclosure.

## Software stack
- The W5500's hardware TCP/IP stack and its 8 sockets, driven by our own register-level driver (`firmware/drivers/w5500`, from the W5500 datasheet v1.1, `docs/datasheets/W5500_ds_v110e.pdf`) instead of WIZnet's `ioLibrary_Driver`: only static IPv4, UDP sockets and the PHY link bit are needed, which is about 300 lines. With `-DETH_STACK=sockets` (the default on a Pico 2 W) no lwIP is needed for Ethernet.
- Sending does not wait: SEND is issued and the next send on the socket checks that it ended. The retry is set to 100 ms × 5 instead of 200 ms × 8 (100 ms × 3 until 2026-12-10): ARP for a unicast destination gives up after 0.6 s, and the NTRIP client's TCP connection (socket 6, below), whose retransmissions double, after about 6.3 s without an answer.
- Everything runs on core 0, as in [rtos-decision.md](rtos-decision.md). The filter stays alone on core 1.
- The Wi-Fi web server ([web-config-server.md](web-config-server.md)) keeps using lwIP on the CYW43439. The two stacks are independent. Written 2026-11-26, not yet run on a W5500 (`-DETH_STACK=lwip`, the default on a plain Pico 2): lwIP on the W5500 in MACRAW mode instead of the hardware sockets (`firmware/app/eth_netif.c`), so the page is also served over Ethernet and a plain Pico 2 works without Wi-Fi ([pico-variants-and-options.md](pico-variants-and-options.md)).
- **Network settings:**
  - Static IP 192.168.5.124 (the AOG GPS-module address), mask /24, gateway 192.168.5.1, configurable from the web config page (`eth_ip`, `eth_mask`, `eth_gw`; the gateway may be 0.0.0.0).
  - Socket 0: UDP, sends `$PAOGI` to 192.168.5.255:9999.
  - Socket 1: UDP, listens on 2233 for RTCM, unicast and broadcast. Datagrams are up to 512 bytes, so give the socket at least a 2 KB RX buffer (it has 4 KB, polled every 1 ms, up to 8 datagrams a poll; 8 KB until 2026-12-10, when socket 6 took 4 KB).
  - Socket 2 (done 2026-11-20 for flow and the clock sync): UDP to and from the front camera unit ([front-camera-unit.md](front-camera-unit.md)): flow frames, TM171 sample batches, and the clock sync that replaces the camera's trigger and strobe wires. The unit has its own 12 V feed, and a small switch in the cab joins it, the Pico and the tablet.
  - Socket 6 (2026-12-10, a Pico 2 W only): the unit's own NTRIP client ([ntrip-client.md](ntrip-client.md), Phase 3): a DNS query over UDP to `eth_dns`, then TCP to the caster; 4 KB RX, 2 KB TX.
  - Socket 5 (2026-12-08): the NTP server on UDP 123, timed by the W5500's `INTn` (GP21) where it can be ([ntp-server.md](ntp-server.md), "Network paths").
  - Link up/down is read from the W5500 PHY status register and shown on the diagnostics page.
  - The MAC address is derived from the RP2350 unique ID, with the locally administered bit set.

## RTCM over Ethernet
- AgOpenWeb's datagrams are chunks of the RTCM stream, not whole messages, so frames are reassembled across datagrams, as on the Bluetooth path.
- Path: UDP 2233 → ring buffer → RTCM3 frame check → the `um980` driver's TX arbiter → UART1 TX → UM980 **COM1**. This is the same path that Bluetooth RTCM uses, and no port is locked ([gnss-um98x-config.md](gnss-um98x-config.md)).
- Bluetooth RTCM from the phone (SW Maps, [rtcm-over-bluetooth.md](rtcm-over-bluetooth.md)) goes into the same queue. Only one correction source may be active at a time; the arbiter takes frames from the selected source and drops the other's. The diagnostics page shows which source has delivered frames recently.
  - Done 2026-11-20 (`firmware/core/rtcm_src.c`, `rtcm_offer()` in `main.c`): web setting `rtcm_src`. `auto` takes the first source to deliver a frame and keeps it until it has sent nothing for `APP_RTCM_SRC_HOLD_S` (5 s, an estimate), then the next one to deliver wins; `ethernet` or `bluetooth` takes only that one. Whole frames only, so a switch never splits a frame. Counted per source (frames, dropped, age) under `corrections` in `/status.json` and on the `RTCM` status line.
- With this in place, AgOpenWeb's NTRIP client can replace the phone as the correction source.
- **Hold several datagrams between polls.** The AiO v26 Teensy firmware lost corrections in the field because its receive queue held a single datagram; it now queues 8 (its issue #32; details in [rtcm-over-bluetooth.md](rtcm-over-bluetooth.md), "Path into the UM980"). AgOpenWeb's datagrams come 10–25 ms apart, so the W5500 socket's RX buffer must be drained at least that often; it has 4 KB, polled every 1 ms.

## Discovery
- Nothing is needed for v1, because AgOpenWeb learns the GPS source from the first `$` datagram.
- **Done 2026-11-20** (socket 3, `firmware/core/aog_pgn.c`): the scan request is answered to 255.255.255.255:9999, so AgIO's scan also finds the unit when it sits on another subnet; the hello to the subnet broadcast on 9999. The CRC byte of the two requests is not checked, only their fixed bytes: AgIO is remembered to send them with a constant 0x47 in place of the sum, which is not verified here. Not tried against AgIO or AgOpenWeb yet. PGN 201 (AgIO setting the module's subnet) is not handled; the address is set on the web page.
- The layouts (from `Docs/PGN.md`; every PGN starts `80 81`):
  - Scan request, PGN 202 (0xCA): source 0x7F, length 3, data `202, 202, 5`, CRC.
  - Reply, PGN 203 (0xCB): source 0x78 (120, the GPS module), length 7, data = the four IP bytes and the first three subnet bytes, CRC.
  - Not yet tried against AgOpenWeb.
  - The AiO v26 Teensy firmware's GPS module answers the same way (`GNSSProcessor.cpp`, `handleBroadcastPGN`, same repo and commit as above): the scan reply has this layout, with the first three IP bytes as the subnet bytes. It also answers the hello, PGN 200, with `80 81 78 78 05 00 00 00 00 00` + CRC (source 120, PGN 120, length 5).

## Cost (estimate, not yet measured)
- CPU: negligible. The traffic is 10 × ~120 B/s out plus RTCM at ~1–2 kB/s in, over 30 MHz SPI.
- Flash: about 20–30 KB for ioLibrary and the glue code (estimate from before the decision; ioLibrary is not compiled, our register driver is much smaller). RAM: under 10 KB.

## Verification (when implementing)
1. A PC on 192.168.5.x running `nc -ul 9999` (or Wireshark) receives `$PAOGI` at 10 Hz with valid checksums. AgOpenWeb's `Tools/nmea-capture.py` records the stream with arrival times, and `Tools/nmea-replay.py` plays a capture back, so the sentence can be tested without the hardware.
2. AgOpenWeb on the same network shows the position, RTK fixed, the heading (as a dual heading) and roll. While the filter is aligning, the heading field is empty and AgOpenWeb reports the dual heading as missing instead of showing north. Its System Data card (Network IO → GPS → More) shows the source as `192.168.5.124 · 9999`, the GPS rate at 10 Hz, and zero under "Not accepted" and "Lines joined". Tilt and turn the unit, and check that the roll sign and heading direction match the display.
3. Turn on AgOpenWeb's NTRIP client with the phone's corrections off. RTCM bytes arrive on 2233, and the UM980 reaches RTK fixed.
4. Pull the Ethernet cable while running. Core 1 filter timing is unaffected (bench replay from [rp2350-feasibility.md](rp2350-feasibility.md)), and output resumes when the cable is plugged back in.
