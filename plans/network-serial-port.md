# The USB port over the network (serial over TCP)

## Context
Today the Pico's USB CDC port is the one link that carries everything a host needs in a session: the 1 s status report and driver messages, the text commands (`log on`, `nmea on`, `paogi on`, `flow …`), the binary field log for `firmware/tools/field_log.py` (about 54 kB/s), NMEA mode for SW Maps, `$PAOGI` for AgOpenGPS, and RTCM in from a phone app (`firmware/app/usb_log.h`). That needs a PC or a Raspberry Pi within a cable's reach, as on the bench (dietpi, miniPi, flow) and in [pico2-zero2w-usb-companion.md](pico2-zero2w-usb-companion.md). The goal here is a unit that works with nothing mounted next to it: a laptop, phone or base-station PC reaches it over the network instead.

The model is an "RS232 over Ethernet" module (a serial device server in TCP server mode): the Pico listens on a TCP port, and whatever connects gets the same byte stream the USB port carries, in both directions. A pass-through to the GNSS receiver's COM1 (the Zero 2 W plan's `gnss_tcp`) is not part of this plan: not needed (decision 2026-12-12).

What the network already covers and is not repeated: configuration and status on the web page ([web-config-server.md](web-config-server.md)), `$PAOGI`, NMEA and RTCM over UDP on the W5500 ([ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md)), the NTRIP client ([ntrip-client.md](ntrip-client.md)), firmware update ([ota-update.md](ota-update.md)), the lossless record on the SD card and its upload ([sd-card-logging.md](sd-card-logging.md), [remote-log-upload.md](remote-log-upload.md)). Board and stack options: [pico-variants-and-options.md](pico-variants-and-options.md). Measured Wi-Fi throughput on the Pico 2 W: 22 Mbit/s each way (`wifi_iperf`, 2026-12-12).

Every rate, size and load below is an estimate, not yet measured.

**Status (2026-12-12):** built (steps 1–5) and run on flow's Pico 2 W over Wi-Fi ("Bench results"). The W5500 paths (socket 7 on a Pico 2 W, lwIP on a plain Pico 2) are built but not yet run: no W5500 is fitted. Code: `firmware/core/log_fan.c` (host test `test_log_fan.c`), `firmware/app/usb_log.c` (the two ends), `firmware/app/net_console.c` (the TCP server), `w5500_tcp_listen()` in the W5500 driver, settings version 20, `field_log.py` on `serial_for_url()`.

Changed from the plan while building:
- **Text uses the log ring.** The 16 KB ring is idle in text mode, so it holds the printf text for the console (lines mode in `log_fan.c`) instead of a 2 KB ring of its own: the 1 s status report is about 4–5 KB in one burst, more than 2 KB, and a new client now gets up to 16 KB of whole lines. printf from an interrupt goes through a 256-byte side buffer, since the ring belongs to the main loop.
- **Room for the fastest reader, kept from the start of its unit** (the unit's length is read from its header): a reader in the middle of a unit that is about to be overwritten gets its rest from a copy set aside.
- **At most 1460 B to TCP per main-loop pass** (`NET_PASS_MAX`): `tcp_output()` sends over the CYW43's SPI in the same pass, and up to 5.7 KB at once made the longest pass 5.8 ms.
- **The network end's command line is 48 bytes** (the `flow <hex>` lines come only on USB); its RTCM framer is its own. RAM: about 2 KB more `.bss` in all.

## Decisions
- **Raw TCP server, no RFC 2217.** The baud rates are fixed in the firmware, so there is nothing for a client to set; a raw socket is what pyserial (`socket://`), PuTTY and `socat` open directly. A Windows tool that insists on a COM port uses a virtual-COM driver that speaks raw TCP (com0com + hub4com, or a serial-server vendor's VCOM).
- **One port, the console** (TCP 9900, a mirror of the USB port), on Wi-Fi (station or the `OpenGINS` AP) and on the W5500 (below). No GNSS pass-through port.
- **The console mirrors USB, it does not replace it.** Same bytes, same modes, commands accepted from either. USB stays for the bench and the boot banner; nothing on the USB side changes when no client is connected.
- **One client; a new connection replaces the old one.** A phone that walks out of Wi-Fi range leaves no FIN, and waiting minutes for keepalive to notice would lock the port. The replaced client is counted.
- **TCP, not UDP,** for the console: the field log needs order and completeness on the wire. Loss happens only in the Pico's ring when the client is slower than the stream, and it is reported the way USB reports it (DROPPED records).
- **Security as the web page:** no authentication, like the config page itself on the open AP. The console's commands change nothing stored.
- **The field log over the network is for live sessions,** not the archive. The SD card stays the lossless record for a unit with no host; a Wi-Fi stall longer than the ring (about 0.3 s at 54 kB/s with the 16 KB ring) costs log records on the network reader.

## Console (TCP 9900)

### What it carries
Whatever the USB port carries at the time, by mode:

| Mode | USB today | Console |
|---|---|---|
| Text (default) | printf output (status report, driver messages), `$PAOGI` on the tractor | the same lines |
| `log on` | framed `log_rec` records, printf in TEXT records | the same records |
| NMEA (`nmea_usb` or `nmea on`) | NMEA only | the same NMEA |
| In | text commands, RTCM 3 frames (SW Maps) | the same |

The mode is one state for both ends: `log on` typed on the console also turns the log on for USB, as if typed there. That is the serial-server behaviour (one device, one stream) and keeps one copy of the mode logic.

### How
- **Log and NMEA modes:** the `usb_log.c` ring gets a second read cursor. Each cursor is drained by its own endpoint (USB CDC, TCP); when the writer would overrun a cursor, that cursor alone skips forward to the next record boundary and its endpoint gets a DROPPED record with the byte count. A slow Wi-Fi client then never causes drops on USB, and no second 16 KB ring is needed (heap is about 39 KB on the pole build, [web-config-server.md](web-config-server.md)). Record boundaries: the writer keeps the offset of the oldest whole record it has written, so a skip lands on a frame start; `field_log.py` resyncs on frames anyway.
- **Text mode:** a second Pico SDK stdio driver (`stdio_net`) next to `stdio_usb`, writing into a 2 KB text ring drained to the client. The ring is kept while no client is connected, so a new client first gets the last 2 KB of output: the boot banner and reset reason if it connects soon after boot, which is what USB loses today when the cable goes in late.
- **In:** console bytes go through the same line reader and `command()` as USB, with their own RTCM framer instance (a framer holds partial-frame state). RTCM from the console enters the correction arbiter as source `usb` ([ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md), `rtcm_src`), relabelled "USB / console" on the page, so the settings record does not change for it.
- **DTR:** a connected client counts as DTR raised. The log's "off after 2 s without DTR" becomes "off after 2 s with neither USB DTR nor a client".
- **Module:** `firmware/app/net_console.c` (core 0, polled from the main loop), on a small transport interface with an lwIP implementation (`tcp_listen` on Wi-Fi, and on the W5500 when `ETH_STACK=lwip`) and a W5500-socket implementation. The ring and the mode logic stay in `usb_log.c`, generalised to N endpoints; the endpoint-independent part (cursors, skip, DROPPED) moves to `firmware/core/` with a host test.

### Clients
- **`field_log.py`:** open the port with `serial.serial_for_url()` instead of `serial.Serial()`, so `--port socket://opengins.local:9900` (or the IP) works with no other change; reconnect on a dropped connection as it now does on a USB re-enumeration.
- **A terminal:** `nc <ip> 9900`, PuTTY (raw), or `socat`.
- **SW Maps on a phone:** NMEA mode over TCP, if SW Maps' TCP client connection works with it (to check); Bluetooth stays the first choice on the pole ([rtcm-over-bluetooth.md](rtcm-over-bluetooth.md)).
- **AgOpenGPS:** keeps UDP ([ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md)); the console's `$PAOGI` is for a tool that reads a serial port.

## Transports
| Board / stack | Wi-Fi | W5500 |
|---|---|---|
| Pico 2 W, `ETH_STACK=sockets` (default) | yes (lwIP) | on W5500 socket 7 (0–4 are the UDP channels, 5 NTP, 6 NTRIP) |
| Pico 2 W, `ETH_STACK=lwip` (`WEB_MODE=off`) | none | yes (lwIP) |
| Pico 2, `ETH_STACK=lwip` | none | yes (lwIP) |

- **W5500 sockets:** the driver has TCP client only (`w5500_tcp_connect`); it needs `w5500_tcp_listen()` (Sn_MR TCP, OPEN, LISTEN; the socket becomes the connection, and is put back to LISTEN when the client goes). Socket 7's buffer is 2 KB each way in the default split; the ring stays the buffer.
- **lwIP:** `MEMP_NUM_TCP_PCB` 8 today: one listening PCB and one connection are two more next to httpd, NTRIP and OTA; check the peak use and raise it if needed. `TCP_SND_BUF` (4 × MSS, about 5.7 KB) comes out of the 16 KB `MEM_SIZE` heap; at a few ms Wi-Fi RTT that is several hundred kB/s, well above 54 kB/s (estimate).
- **Discovery:** the IP is on the web page and the USB report; mDNS adds `opengins.local` and, new, a service record (`_opengins-console._tcp`) so a tool or `avahi-browse` finds the unit.

## Settings (one version bump)
| Field | Values | Default | Notes |
|---|---|---|---|
| `net_console` | off / on | on | applied live |
| `net_console_port` | 1024–65535 | 9900 | |

Status (`/status.json` and the USB report, a `NET` line): the transport, client address, connected time, bytes in and out, dropped bytes, replaced clients.

## Core split and timing
All of it runs on core 0, polled from the main loop like `usb_log`; nothing touches core 1 or the timestamping ISRs, and no timestamp is taken on the network path. Each poll sends at most what the transport takes without blocking (`tcp_sndbuf()`, the W5500's free TX size), and at most a fixed chunk per pass so the loop's longest pass stays within the SD plan's bound. Extra core 0 load (estimate): a few percent for the console in log mode over Wi-Fi, on top of the 51 % measured with `log on` at 20 Hz GNSS (2026-12-09); measure before deciding whether log mode on both USB and console at once is allowed.

## Not covered by the network
- **Power:** USB also powers the Pico on the bench; a unit without a host needs its own supply (as on the tractor and pole).
- **SWD and BOOTSEL:** debugging and recovery of a broken image still need the Debug Probe or the cable. OTA's try-before-you-buy ([ota-update.md](ota-update.md)) is the field path for updates.
- **Output before the network is up:** covered partly by the 2 KB text history.

## Steps
1. Ring with N cursors in `firmware/core/` (skip to a record boundary, DROPPED per cursor) and its host test; `usb_log.c` on it with one cursor, USB behaviour unchanged (field log 10 min, 0 dropped, as in the bench of 2026-12-09).
2. `net_console.c` on lwIP over Wi-Fi: text mode with `stdio_net` and history, commands, then log and NMEA modes on the second cursor; settings and status.
3. `field_log.py` on `serial_for_url()`, with reconnect.
4. W5500: `w5500_tcp_listen()` and the socket transport (socket 7); the console over lwIP on `ETH_STACK=lwip`.
5. mDNS service records; docs (`BUILDING.md` "Log tools" for the URL form, the web page help).

## Bench results (2026-12-12)
flow's Pico 2 W (pole build from the PC, UM982 at 20 Hz with RTK from the unit's own NTRIP client, TM210 at 803 Hz, BMP581, Wi-Fi station on MyWiFi at 192.0.2.52, PC client on the same Wi-Fi network; updated with `ota_upload.py`, settings record version 19 migrated in RAM, not saved):
- **Text:** a new client gets the history from a whole line (about 16 KB, whole status reports), then the live text; the `NET` line and `console` in `/status.json` count clients and bytes.
- **Field log over TCP alone:** `field_log.py record socket://192.0.2.52:9900`, 129.7 s, CRC errors 0, dropped 0, skipped 0; IMU 801.7/s, GNSS 20/s, about 54 kB/s.
- **USB and TCP at once** (flow recording USB, the PC TCP): 95 s and 85 s, both CRC 0 and dropped 0, 53.8 kB/s each.
- **Slow client** (about 20 kB/s against the 54 kB/s stream) while flow recorded USB: the client's file has CRC errors 0 and every gap reported by DROPPED records (28077 records, 1.49 MB skipped); USB 70 s, dropped 0.
- **Second client** replaces the first (closed by the Pico), `replaced` 1. A client's `log off` sent just before it closes is still read (it was lost in the first build). `nmea on` over TCP: only NMEA (GGA, RMC, GST, GSA, GSV), 303 lines in 5 s. RTCM from the base (raw TCP) written to the console: 168 frames, CRC 0, offered to the arbiter as source `usb` (not selected: NTRIP was).
- **Load** (`/status.json`, 5 s apart): core 0 27 % with the log off, 35–37 % with `log on` to USB, 42–43 % to USB and TCP; longest pass 3.3–3.6 ms USB only, 4.0–4.5 ms with TCP after the per-pass cap (5.4–5.8 ms before it). Core 1 12.5 % throughout; IMU and GNSS ring overflows 0, nav queue drops 0.
- **Heap** (`MEM`): 15.9 KB on the PC's build with this change. The heap shows peak = size (0 never taken) in both builds with it, at 13.9 and 15.9 KB, so the figure follows the size rather than a fixed demand; still to check whether `main` shows the same and whether an allocation is being refused.
- **Not yet:** the AP `OpenGINS`, range through walls, a phone app (SW Maps' TCP client in NMEA mode), the W5500 transports, a plain Pico 2, a 10 min run.
- **Small:** a client that connects to a running log and then sends `log on` gets two START records (field_log.py shows an empty first session).

## Verification
1. USB unchanged with no client: the 10 min `log on` bench with 0 dropped and the ring peak as before.
2. Console over Wi-Fi station, `log on`, `field_log.py --port socket://…`, 10 min: bytes dropped on each cursor, core 0 load and longest pass, IMU and GNSS ring overflows 0, core 1 worst case unchanged; then with `/status.json` polled 5/s alongside.
3. The same on the `OpenGINS` AP, and at 20–30 m through a wall (where drops start).
4. A client that disappears (phone Wi-Fi off) and a new one connecting: replaced at once, USB unaffected.
5. Text history: connect 5 s after boot and get the banner.
6. RTCM from the console reaches COM1 (arbiter source `usb`), RTK fix with SW Maps or `str2str` as the sender.
7. W5500: the console on socket 7 on a Pico 2 W, and over lwIP on a plain Pico 2.
