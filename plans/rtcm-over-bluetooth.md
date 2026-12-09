# RTCM corrections from SW Maps (Android) over Bluetooth

## Context
Only on a Pico 2 W: a plain Pico 2 has no Bluetooth and takes RTCM over Ethernet, from AgOpenWeb's NTRIP client on UDP 2233, or over USB ("NMEA on USB") ([pico-variants-and-options.md](pico-variants-and-options.md), [ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md)).

The external correction radio (formerly on UM980 COM2) has been dropped. RTK corrections now come from **SW Maps** on an Android phone:
- SW Maps connects to the device as a Bluetooth GNSS receiver (a "Generic NMEA" device, over Bluetooth LE or Classic) and reads our NMEA.
- SW Maps runs its own NTRIP client, using the phone's mobile data.
- It sends the RTCM it receives back to the device over the same Bluetooth link.

This plan covers that link on the Pico 2 W (CYW43439 + BTstack) and the path from Bluetooth into the UM980. The NMEA output side was already planned in [rp2350-feasibility.md](rp2350-feasibility.md).

## One Bluetooth link, both directions
| Direction | Content | Rate |
|---|---|---|
| Device → phone | NMEA as built: GGA, RMC and GST at 10 Hz, the receiver's GSA and GSV at 1 Hz; `$GNHDT` in dual-antenna mode (UM982) is still to add ([gnss-um98x-config.md](gnss-um98x-config.md)) | ~1.5–2 kB/s |
| Phone → device | RTCM3 from the NTRIP caster | ~1–3 kB/s (MSM4/MSM7, 4 constellations, 1 Hz) |

Both fit easily in BLE throughput with a 247-byte MTU. RTCM arrives in arbitrary chunks that don't line up with frame boundaries, so the firmware has to reassemble the frames.

## GGA to the caster
- SW Maps forwards our GGA to the caster when "Send NMEA GGA to Caster" is on. Network/VRS casters need this; without GGA the receiver stays in float.
- So **GGA must carry a real position as soon as the UM980 has a fix**, even before the INS is navigating. Until then, fall back to the UM980's own position.
- SW Maps throttles how often it sends GGA to the caster, so our 10 Hz rate is fine.

## Bluetooth profile
- **First choice: BLE with the Nordic UART Service (NUS)** via BTstack (`pico_btstack_ble`), as already planned for the output.
  - The TX characteristic (notify) carries NMEA out.
  - The RX characteristic (write without response) carries RTCM in.
  - **To verify:** that SW Maps' "Generic NMEA (Bluetooth LE)" driver finds a NUS device and writes RTCM to its RX characteristic. SW Maps' docs don't confirm this.
- **Fallback: Bluetooth Classic SPP (Serial Port Profile).**
  - SW Maps also supports Classic Bluetooth GNSS receivers, and this is the most common way Bluetooth RTK receivers work with it.
  - The CYW43439 and BTstack support dual mode, so the Pico 2 W can offer SPP.
  - Use it if SW Maps' BLE path doesn't send RTCM. A config-page choice between BLE and SPP would come with it (neither exists yet).
  - An ESP32-S3 has no Bluetooth Classic, so this fallback doesn't exist there ([esp32-s3-feasibility.md](esp32-s3-feasibility.md)).

## Path into the UM980
1. **BTstack receive callback (core 0) → ring buffer** (4 KB is several seconds of RTCM).
2. **RTCM3 frame check:**
   - Each frame is a 0xD3 preamble, a 10-bit length and a CRC-24Q.
   - Forward only whole frames that pass the CRC. Count and drop bad ones.
   - Note the message type of each frame for diagnostics.
3. **UART1 TX → UM980 COM1 at 460800**, the same port that carries commands and binary logs.
   - The `um980` driver's TX arbiter owns UART1 TX. It writes only whole RTCM frames or whole command lines, so the two never interleave. Details in [gnss-um98x-config.md](gnss-um98x-config.md).
   - **No port is locked.** `CONFIG RXTYPE` is never sent, because of the risk of bricking. COM1 stays at the default `AUTO`, and in rover mode the receiver recognises RTCM by itself.
   - Only one cable is needed, and no PIO state machine. COM3 is the module's USB-C port, left for a PC, and the COM2 pins are not connected.
- **Rejected alternative:** a PIO UART TX to COM2, locked with `CONFIG RXTYPE COM2 RTCM`. It keeps COM1 free of corrections, but it needs a port lock (bricking risk) and a second wire.
- **Zero 2 W companion variant:** RTCM goes from the Zero's UART into COM2, but with **no** port lock. COM2 stays `AUTO` and the Zero writes only CRC-checked RTCM frames ([pico2-zero2w-usb-companion.md](pico2-zero2w-usb-companion.md)). The rejected variant above needed `RXTYPE`; this one doesn't.

**Reference: how the AiO v26 firmware forwards RTCM.** The AgOpenGPS AiO v26 Teensy firmware (https://github.com/AgOpenGPS-Official/Firmware_Teensy_AiO_26, `lib/aio_system/RTCMProcessor.cpp` and `QNEthernetUDPHandler.cpp`, commit `2551bff`, read 2026-11-10, GPL v3) takes RTCM from UDP port 2233 or a radio and writes it to the receiver's UART at 460800. Facts from its code; no code is taken.
- **No frame check:** it writes each datagram to the UART as raw bytes. Its only test is a length of at least 5 bytes. Our CRC-24Q check is stricter, and it is what lets commands and corrections share COM1.
- **A field bug it fixed** (its issue #32, commit `bfa824f`): corrections were lost because the receive queue held one datagram, and a second one arriving before the next poll replaced the first. It now queues 8 datagrams.
- **Never block on the UART:** since that fix it forwards one datagram per loop pass, and only when the UART TX buffer has at least 256 bytes free, so the write can't stall the main loop. The same rule applies to `um980_send_rtcm()`: write a frame only when it fits, and let a burst wait in the ring buffer (4 KB here).

## Monitoring and failure behaviour
- **Correction age and RTK status** come from BESTNAVB (differential age, position type), which the UM980 parser already reads.
- **If Bluetooth drops:**
  1. Corrections stop.
  2. After its correction-age timeout, the UM980 drops to float, then single.
  3. The fix quality in our GGA follows automatically (and in `$PAOGI`, on USB and Ethernet).
  4. The filter keeps running.
- **Diagnostics page** ([web-config-server.md](web-config-server.md)):
  - Bluetooth connected, and whether it's BLE or SPP.
  - RTCM bytes and frames received, CRC errors, time since the last frame.
  - Message types seen, e.g. 1005, 1074/1077, 1084/1087, 1094/1097, 1124/1127, 1230.
  - Correction age as reported by the UM980.
  - Candidate, not in the log set: `RTCMSTATUSB ONCHANGED` (N4 manual §7.5.86) reports each RTCM message type the receiver decoded, with its count, base ID and satellite counts. Beside our own frame counts it would show that the forwarded frames were accepted by the receiver ([gnss-um98x-config.md](gnss-um98x-config.md), "More from the manual (R1.16)").

## Timing
Everything runs on core 0, as laid out in [rtos-decision.md](rtos-decision.md). The filter on core 1 is unaffected. Bluetooth receive load is small (1–3 kB/s, in chunks of up to a few hundred bytes).

## Field notes
- The phone must stay within Bluetooth range, so mount it in the cab, not in a pocket outside.
- The phone needs mobile data for NTRIP.
- Android battery optimisation can stop SW Maps in the background. Keep it in the foreground, or exempt it from battery optimisation.
- Only one app can hold the Bluetooth link. SW Maps must be both the NMEA reader and the NTRIP client; a second NTRIP app can't share the connection.

## Implementation (2026-12-04, bench-tested without a receiver, not yet with SW Maps)
- **BLE NUS only**, in `firmware/app/bt/bt_nus.c` (the NUS GATT from BTstack's `nordic_spp_service.gatt` in `bt/opengins.gatt`, served by our own write callback; `bt/btstack_config.h`). BTstack's `nordic_spp_service_server` is not used: it acknowledges a long write (Prepare Write + Execute Write) and drops it, and Android makes one whenever an app writes with response more than MTU - 3 bytes (20 at the default MTU). Ours puts long writes of up to 512 bytes together (`rx_long_writes` in the status). Classic SPP is not written; it stays the fallback if SW Maps does not write RTCM to NUS.
- **When:** built on a Pico 2 W by default (`-DBLUETOOTH=on`), and started at boot only when the survey pole is the platform in effect, whatever the Wi-Fi mode (also `WEB_MODE=switch` with the switch open, and `WEB_MODE=off`). `firmware/app/radio.c` starts the CYW43439 once for Wi-Fi and Bluetooth. The tractor keeps `$PAOGI` on USB and Ethernet instead.
- **Advertising:** `OpenGINS-xxxx` (the last two bytes of the board ID) with the NUS UUID in the scan response, every 100 ms, no pairing or bonding. One phone at a time. ATT MTU up to 247.
- **NMEA out** (what SW Maps reads: GGA and RMC for position and time, GSA and GSV for the skyplot, GST for accuracy):
  - `$GNGGA`, `$GNRMC` and `$GNGST` at **10 Hz**, built on the Pico (`firmware/core/nmea_out.c`) at the `$PAOGI` tick from the same fields (`paogi_fill()`): the pole tip when the antenna height is set, so **SW Maps runs with an antenna height of 0**; the receiver's own position until the filter navigates (so GGA to the caster has a position as soon as the receiver has a fix); quality 6 / RMC mode `E` while the filter runs on with no fresh receiver position. RMC's course comes from the velocity, only from 0.3 m/s.
  - GST carries the 1-sigma north, east and down in metres: while the filter navigates, its own position sigma (from INSLIB's U-D covariance, `pos_sd_ned` in `nav_filter.c`) plus the tilt term (antenna height times the attitude sigma) for the tip; otherwise the receiver's BESTNAV sigmas. The ellipse is given as north-south / east-west, the RMS field is empty.
  - `$GNGSA` and `$GPGSV` / `$GLGSV` / ... at **1 Hz**: the receiver's own (`GPGSA COM1 1`, `GPGSV COM1 1`, [gnss-um98x-config.md](gnss-um98x-config.md)), checksum-checked by the `um980` parser and passed through unchanged. They describe the antenna, not the tip, which is right for a skyplot.
  - Sent only while the phone has notifications on; an 8 KB ring (a few seconds of all of it), whole sentences dropped (counted) if it is full.
  - The receiver's GSA / GSV go in at low priority (`bt_send_low()`): only while less than 2 KB is waiting in the ring, so they are dropped first when the link falls behind and GGA / RMC / GST keep their 10 Hz. A GSV group goes whole or not at all from its first part on (a skyplot from half a group is wrong). Counted apart (`pass_sent` / `pass_dropped`).
  - Our own sentences may wait at most 2.5 KB (`BT_MAX_BACKLOG`, about 1.2 s at the slowest link seen): past it the unsent lines are dropped, the oldest other lines first and a GGA only when no other is left, so on a link slower than the NMEA SW Maps still gets every position, at most that late, instead of ever later. A line already partly sent stays whole. Counted as `late_dropped`.
- **NMEA on USB** (web setting "NMEA on USB", `nmea_usb`, any platform since settings version 15; USB command `nmea on|off`): the same sentences on the USB port at the web page's NMEA rate (default 10 Hz, up to 50 Hz; Bluetooth stays at 10 Hz) for a phone on a USB OTG cable, and nothing else: the status text stops while it is on (`log on` still takes over the port). RTCM written to the USB port is reframed and offered to `rtcm_src.c` as a third source, `usb`. The Pico SDK's USB serial only reads and writes while the host raises DTR, so the phone app must raise it (not yet checked with SW Maps).
- **RTCM in:** the write callback copies each chunk into a 4 KB ring; the main loop reframes it with `rtcm_frame.c` and offers each good frame to `rtcm_src.c` as source `bluetooth` (the web setting `rtcm_src` chooses auto / Ethernet / Bluetooth / USB), then `um980_send_rtcm()` to COM1.
- **Flash:** BTstack's TLV bank would by default take the last two sectors, where the settings are; CMake moves it to the two sectors at -8 (below the pole-mount record at -6).
- **Diagnostics:** the `BT` line in the USB status report, `bt` in `/status.json` (connected, subscribed, MTU, sentences sent and dropped, RTCM bytes, frames, CRC errors, forwarded / other source / refused, last message type and age) and a Bluetooth chip on the status page.
- **Bench, 2026-12-04** (Pico 2 W on miniPi, pole platform, no receiver connected; BlueZ `gatttool` on miniPi's Raspberry Pi as the phone): advertising as `OpenGINS-34B0` with the NUS UUID; after the CCCD write, GGA / RMC / GST at 10 Hz each (75 of each in 7.5 s, empty fields without a receiver), none dropped; RTCM 1005 test frames written to RX, as 20-byte writes and as 25-byte long writes: every good frame counted, a frame with one CRC bit flipped counted as a CRC error, source `bluetooth` selected, refused for COM1 only because no receiver was in RUN. The same over USB in NMEA mode: only the three sentences at 10 Hz, RTCM frames from USB counted and source `usb` selected, `nmea off|on` switching back and forth. Core 0 load about 20 % with Bluetooth and Wi-Fi up against 19 % without Bluetooth (its background interrupt lengthens the idle pass from about 13 to 21 us); core 1 unchanged at 5.4 %. With a client subscribed, each 10 Hz burst costs core 0 about 1.5-2 ms in one loop pass, at MTU 23 and 247 alike: before every HCI write the CYW43 driver wakes the Bluetooth core and polls it in 1 ms busy-waits (`cybt_wait_bt_awake()` in the SDK's `cybt_shared_bus.c`), and incoming events take about 0.5 ms in the background interrupt; the longest core 0 pass is then about 4 ms against 2 ms without a client. Not patched (it is in the SDK). Not yet tested: the receiver's GSA / GSV pass-through, an MTU above 23, SW Maps itself.
- **Bench, 2026-12-04, with a ZED-F9P** (the F9P bridged to the Pico's UART1, RTK fixed with RTCM through the Pico's USB, pole platform; `gatttool` on miniPi, whose adapter is the Raspberry Pi's own Bluetooth 4.2 controller):
  - **Content right:** in 40 s 1144 sentences, none with a bad checksum: `$GNGGA` quality 4, 24-27 satellites, HDOP 1.0-1.1 (the F9P's PDOP, `gnss_rx.h`), age 0.1-0.8 s; `$GNRMC` status A, mode R; `$GNGST` sigmas 1.1 / 1.1 / 5.8 cm (median); the F9P's own `$GNGSA`, `$GPGSV`, `$GLGSV`, `$GAGSV` passed through unchanged.
  - **Not all of it fits:** the F9P gives about 21 GSA / GSV lines a second (NMEA 4.10: a GSA per system, and GSV per system and signal), about 1.5 kB/s on top of GGA + RMC + GST (about 2.4 kB/s). The link carried 2.1 kB/s at MTU 23 and 2.9 kB/s at MTU 247 (full 244-byte notifications, about 12 a second); a 7.5-15 ms connection interval asked by miniPi made it no better (2.2 kB/s). So the TX ring filled and whole sentences were dropped, 38 % at MTU 23 and 21 % at MTU 247, our 10 Hz sentences among them (GGA 8.8/s, RMC 8.2/s, GST 6.5/s at MTU 23). The limit is likely this adapter (few link-layer packets per connection event, no larger data length); a phone with Bluetooth 5 should carry more, not yet tried.
  - **GSA / GSV at low priority** (the change above, same bench): at MTU 23, in 30 s, 900 of our sentences sent and none dropped, 30 GSA / GSV sent and 713 dropped; at MTU 247, in 60 s, 1800 sent and none dropped, 359 GSA / GSV sent and 907 dropped, about 2.5 kB/s on the link.
  - **GGA latency** (arrival time at miniPi, NTP-synced, minus the sentence's UTC time): at MTU 247 steady, median 1.45-1.60 s and at most 1.75 s over 60 s. At MTU 23 it starts at 1.3 s and grows by about 0.5 s every 10 s to 4.0 s after 60 s: GGA + RMC + GST alone (about 2.0 kB/s) are as much as this adapter carries at MTU 23, so the ring fills with them and only its size bounds the delay. Where the base 1.3-1.5 s goes (receiver output, the bridge, the filter's output time, the BLE link, BlueZ) is not yet split up.
  - **Backlog capped at 2.5 KB** (the change above, same bench, 75 s each): at MTU 23 GGA delay steady at 1.21-1.32 s, GGA and GST at 9.8/s, RMC 8.7/s (87 lines dropped late, all RMC), none with a bad checksum; at MTU 247 none dropped late, delay 1.41-1.72 s, higher than at MTU 23 because the GSA / GSV fill the backlog up to their 2 KB (`BT_LOW_MAX_BACKLOG`, the knob to turn if the delay matters more than the skyplot). So most of the delay is the backlog; the rest (receiver, bridge, filter output, BlueZ) is not yet split up.
  - **Still open:** send fewer of the F9P's GSA / GSV (NMEA 4.0 has no per-signal GSV); try a phone with Bluetooth 5 and SW Maps itself.
- Not yet: `$GNHDT`, the list of message types seen (only the last).

## Verification (when implementing)
1. SW Maps connects over BLE as a Generic NMEA device and shows the device's position.
2. With the NTRIP client on, RTCM frames are counted on the diagnostics page with zero CRC errors.
3. The UM980 reaches RTK fixed, and correction age stays under 5 s.
4. Turn Bluetooth off on the phone. Correction age rises, the fix drops to float and then single, and core 1 filter timing (bench replay from [rp2350-feasibility.md](rp2350-feasibility.md)) doesn't change.
5. If step 1 or 2 fails over BLE, repeat everything over Classic SPP.
