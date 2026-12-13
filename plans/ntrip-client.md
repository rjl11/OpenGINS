# NTRIP client on the Pico (Wi-Fi and Ethernet)

## Context
Today the receiver's RTK corrections come from someone else's NTRIP client: SW Maps on the phone over Bluetooth or USB on the survey pole ([rtcm-over-bluetooth.md](rtcm-over-bluetooth.md)), AgOpenWeb over UDP 2233 on the tractor ([ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md)). This plan puts an NTRIP client on the Pico itself, so the unit gets corrections straight from a caster, or from our own base, over the Pico 2 W's Wi-Fi station or the W5500, with no phone or tablet in between. It feeds the same path as the other sources: `rtcm_frame.c` → `rtcm_src.c` → `gnss_rx_send_rtcm()` → COM1.

Earlier plans said this was not coming to the Pico ([rtos-decision.md](rtos-decision.md), [rp2350-feasibility.md](rp2350-feasibility.md), "Later option"). It was planned on 2026-12-06 after checking the resources below.

**Status (2026-12-09):** Phases 1 and 2 written: `core/ntrip_proto.c` (host test `test_ntrip.c`), `app/ntrip.c`, `app/ntrip_net_lwip.c`, settings version 19, the config page's "NTRIP client" section, the `ntrip` correction source, the `NTRIP` status line and `ntrip` in `/status.json`. The firmware builds for `pico2_w`, `pico2_w` with `WEB_MODE=off` and `pico2`, and `check_ram_path.py` is clean; nothing has run on a Pico yet, so every bench check in "Verification" is open. Since then (2026-12-12) it has fed the UM982 RTK from a base's raw TCP stream over Wi-Fi on flow's Pico 2 W, during the network console's bench run ([network-serial-port.md](network-serial-port.md), "Bench results"); the checks in "Verification" were not run one by one. Phase 3 (Ethernet on a Pico 2 W, the W5500's own TCP) written 2026-12-10, see "Phase 3 as built"; it builds for `pico2_w` and `pico2` with `check_ram_path.py` clean and has not run on a W5500.

The behaviour is taken from AgOpenWeb's NTRIP client (`Shared/AgOpenWeb.Services/`, `develop` at `a5387de09`, 2026-12-06): `NtripClientService.cs`, `Ntrip/NtripSession.cs`, `Ntrip/NtripConnection.cs`, `Ntrip/NtripRequest.cs`, `Ntrip/NtripHeaderScanner.cs`, `NtripResponse.cs`, `Ntrip/NtripOutcome.cs`, `Ntrip/ConnectionErrors.cs`, `ChunkedDecoder.cs`, `NtripCredentials.cs` and `Plans/RTCM_FORWARDING_PLAN.md`. It is C# under Apache-2.0; we port the behaviour and write our own C.

## Resources
Measured on 2026-12-09 from `app.elf` of `main` at `c3313e1` (pole, `pico2_w`, web on, Bluetooth on, the SD logger built in, `arm-none-eabi-size -A` and `nm`):
- **SRAM:** `.data` 136.1 KB + `.bss` 336.6 KB; the heap, from the end of the static data (`end`, `0x20078234`) to `__HeapLimit` (`0x20080000`), is **31.4 KB**; core 0's stack and the scratch banks take the last 8 KB. The heap's run-time peak was 11.9 KB on 2026-12-07, before the SD logger ([sd-card-logging.md](sd-card-logging.md)); if it is still about that, about **19 KB** is really spare. Check with the `MEM` status line on a unit logging to a card before relying on it.
- **Flash:** `.text` 368.5 KB + `.rodata` 447.8 KB = 816 KB of 4 MB.
- **Largest SRAM users**, where room can be found if needed: the SD log ring 32 KB (48 KB until 2026-12-13, [sd-card-logging.md](sd-card-logging.md)), the USB log ring 16 KB (32 KB until 2026-12-09; heap then 47.4 KB, 44.6 KB after the static calibration buffers of the same day, [web-config-server.md](web-config-server.md), "Memory layout"), the web page's JSON buffers 42 KB (`s_doc` and `s_slot` in `web.c`), lwIP's pbuf pool 23.9 KB and heap 16 KB, the core 1 stack 20 KB (live peak 10 KB, INSLIB's worst case about 13 KB: leave it).
- **Core 0 CPU:** 15–19 % with the log off ([wheel-odometry-aiding.md](wheel-odometry-aiding.md), "Field testing"; [rp2350-feasibility.md](rp2350-feasibility.md)). RTCM is 1–3 kB/s; framing it costs nothing measurable. Core 1 is not touched.
- **lwIP** already has `LWIP_TCP`, `LWIP_DNS`, `LWIP_TCP_KEEPALIVE`, 6 TCP PCBs, a 16 KB heap, 16 pool pbufs and a 4 × MSS TCP window (`firmware/app/lwipopts.h`).

Cost (estimate, not yet measured): flash 12–20 KB for the protocol core, two transports, settings, page and status; SRAM 5–6 KB of our own state (session, header buffer, RTCM framer), plus lwIP's share (one more TCP PCB, about 200 bytes; the receive window is held in the pool pbufs already counted above). That leaves about 13 KB of the 19 KB, so the client fits next to the SD logger. Raising the pbuf pool ("lwIP sizing") would use most of that margin; trim one of the buffers above first.

TLS (NTRIPS, port 2102) is left out. mbedTLS needs roughly 40–60 KB of SRAM per session (estimate), more than is left next to the SD logger; casters and RTKBase serve plain NTRIP on 2101.

## Limits found in the code
1. **A Pico 2 W drives the W5500 through the chip's own sockets** (`ETH_STACK=sockets`; `lwip` on a Pico 2 W needs `WEB_MODE=off`, [pico-variants-and-options.md](pico-variants-and-options.md)). The `w5500` driver had UDP and MACRAW only (`w5500_udp_open()`, `w5500_macraw_open()`), so NTRIP over Ethernet on a Pico 2 W needed a TCP mode in the driver and a DNS query of our own (Phase 3, done 2026-12-10). On a plain Pico 2 (`ETH_STACK=lwip`) it is the same lwIP code as on Wi-Fi.
2. **The W5500 settings had no DNS server**, only `eth_ip`, `eth_mask` and `eth_gw`. A caster given by name needs one: `eth_dns` (settings version 19).
3. **The receiver's TX ring is 2 KB** (`GNSS_TX_BITS`, `firmware/app/main.c`), COM1 at 460800 baud, about 46 kB/s. After a pause TCP can hand over a whole window (about 5.8 KB) at once; pushed straight into `gnss_rx_send_rtcm()`, most of those frames would be refused (`rtcm_dropped`). AgOpenWeb met the same backlog (its issue #169) and built a paced, epoch-aware queue; here TCP flow control does the job ("Backpressure").
4. **The Wi-Fi AP fallback has no internet.** NTRIP over Wi-Fi works only while the station is joined; with `WIFI_MODE=auto` the unit falls back to the AP after 30 s and stays there until a reboot.

## What is taken from AgOpenWeb

| AgOpenWeb | Taken | Here |
|---|---|---|
| Request (`NtripRequest.Build`): NTRIP 2.0 `GET /<mount> HTTP/1.1`, `Host` (with the port unless 80), `Ntrip-Version: Ntrip/2.0`, `User-Agent`, Basic auth, `Ntrip-GGA`, `Connection: close`; NTRIP 1.0 `HTTP/1.0` without `Host` or the GGA header | yes | `User-Agent: NTRIP OpenGINS/<fw>`; mount point percent-escaped; Basic value is Base64 of the UTF-8 `user:password`, left out when both are empty |
| NTRIP 2.0 first; a reply that says 2.0 was not understood (400 without key words, 505, a first line that is not HTTP) gets one NTRIP 1.0 retry; the version that delivered is remembered per service | yes | kept in RAM until reboot |
| End of the reply header (`NtripHeaderScanner`): the blank line; or `ICY 200 OK` and one line break when the next byte is not text (RTKLIB and RTKBase send no blank line, also to a 2.0 request); or an `ICY` line alone after 250 ms; header capped at 8 KB | yes | cap 1 KB; a real header is a few hundred bytes. Over the cap: not understood |
| Reply classes (`NtripResponse.Classify`): a source table (`SOURCETABLE`, `Content-Type: gnss/sourcetable`, a body starting `STR;`, `CAS;` or `NET;`) means an unknown mount point, not success; `ICY 200` or HTTP 200 is accepted unless the body starts with `<` (a web page); 401 and 403 login; 404 mount point; 429, 502, 503, 504 busy; `ERROR …` and other text matched on key words (busy, login, e-mail, mount) | yes | the same rules |
| Outcomes: accepted, no network, caster unreachable, login rejected, unknown mount point, caster busy, no corrections, stream lost, not understood. Login and mount point are final: no retries until the settings change | yes | final ones end in "gave up" until the settings are saved again |
| Chunked transfer decoding (`ChunkedDecoder`), passing bytes through once a caster that announced chunking turns out not to use it | yes | a byte state machine, no allocation |
| Backoff 1, 2, 4, 8, 15 s, the last step repeating, back to the first once corrections flow | yes | the same |
| Timeouts: resolve and connect 10 s, header 15 s, no data 30 s; after a network change, a stream quiet for 3 s is taken as lost | partly | no data **10 s**: RTK is lost after 10–30 s without corrections anyway, and a faster reconnect matters more. The 3 s rule applies after a netif or link down→up |
| No corrections vs stream lost, told apart by whether a whole RTCM message was framed | yes | from the NTRIP framer's `frames` |
| GGA every N s (default 10, 0 = never); none before the first fix, the last fix after losing it; NTRIP 1.0 sends it right after the reply | yes | from the receiver's own fix, not the pole tip, written with the `nmea_fmt.h` field writers. A manual position only if asked for later |
| Paced queue keeping the newest epoch and station messages (`RtcmQueue`, 256-byte datagrams 25 ms apart) | no | not needed: UDP to the AiO board cannot push back, TCP can ("Backpressure") |
| A stream that is not RTCM 3 forwarded byte for byte after 4 KB | no | the receiver path takes whole RTCM 3 frames only; such a mount point shows as "no corrections" with skipped bytes |
| Main and fallback service, background probe, source-table browser, Test button, event log, redaction of the login in logs | not now | one service; the password is never sent back (page or status) |

## Design

### Modules
All on core 0, from flash; nothing is reachable from core 1 or the ISRs.

- **`firmware/core/ntrip_proto.c` / `.h`**: plain C with no SDK calls, host-tested, in the platform-free core so the Teensy port can use it too ([teensy41-aio-port.md](teensy41-aio-port.md)). Request builder, Base64, header scanner, reply classifier, chunk decoder, GGA builder, and the session state machine. It is driven by events (connected, bytes received, closed, a tick with the time) and acts through callbacks (connect to host and port, send, close, body bytes). Backoff, timeouts and the 2.0 → 1.0 retry live here, so everything in the table above sits in one tested file.
- **`firmware/app/ntrip.c` / `.h`**: the glue. One session; picks the transport; body bytes through `rtcm_frame_push()` into `rtcm_src_accept(…, RTCM_SRC_NTRIP, …)` and `gnss_rx_send_rtcm()`; the GGA from the receiver's fix; status for USB and `/status.json`. `ntrip_poll()` runs in the core 0 main loop beside `bt_poll()` and `eth_poll()`.
- **Transport** (`ntrip_net.h`: open host and port, write, read what has arrived, mark bytes consumed, close, state), two backends:
  - **`ntrip_net_lwip.c`**: lwIP raw TCP (`dns_gethostbyname()`, `tcp_connect()`, `tcp_recv()`, `tcp_sent()`, `tcp_err()`, `tcp_poll()`), keepalive on. Used for the CYW43 station on a Pico 2 W and for the W5500 netif on a plain Pico 2. Every call is under the lwIP lock macro `web.c` already uses (the CYW43 lock on a Pico 2 W, nothing on a Pico 2).
  - The log upload ([remote-log-upload.md](remote-log-upload.md), planned 2026-12-11) generalises this transport into a shared `net_tcp` with one session per client; the NTRIP client then changes only its includes.
  - **`ntrip_net_w5500.c`** (Phase 3): the W5500's hardware TCP on a free socket (4 of the 8 are unused with `ETH_STACK=sockets`) and a small DNS A-record query on a UDP socket to `eth_dns`.

### Backpressure
The lwIP receive callback keeps the pbufs and does not call `tcp_recved()`. `ntrip_poll()` feeds bytes to the framer and hands a frame to `gnss_rx_send_rtcm()` only while the UART TX ring has room for it (a new `gnss_rx_tx_free()`). Only consumed bytes are acknowledged with `tcp_recved()`, so the caster's TCP slows down instead of frames being dropped. The window bounds what is held, about 5.8 KB, which COM1 drains in about 130 ms; a stale epoch costs at most that. On the W5500 the same: read the socket's RX buffer only as far as can be sent on. Counters: the most bytes held and the passes that waited for TX room.

### Raw TCP mode
Setting `ntrip_mode`: `ntrip` (default) or `tcp`, a plain TCP stream with no request and no header (an RTKBase / `str2str` TCP server such as our base's). Only a branch in the state machine.

### Settings
Appended to `settings_t`, older records migrated by size (`settings.c`). All apply live; a save restarts the session.

| Setting | Default | Meaning |
|---|---|---|
| `ntrip_on` | off | run the client |
| `ntrip_net` | auto | `auto` (the Wi-Fi station while joined, else Ethernet), `wifi`, `ethernet` |
| `ntrip_mode` | ntrip | `ntrip` or `tcp` |
| `ntrip_host` | empty | caster name or address, up to 63 characters |
| `ntrip_port` | 2101 | |
| `ntrip_mount` | empty | up to 47 characters |
| `ntrip_user`, `ntrip_pass` | empty | up to 47 characters each; the password is write-only |
| `ntrip_gga_s` | 10 | GGA interval, 0 = never |
| `eth_dns` | `eth_gw` | the W5500's DNS server |

About 230 bytes more in the flash record. `config.html` gets an "NTRIP client" section on all platforms; `/config.json` returns `ntrip_pass_set` and never the password; the refusals while on the open AP (`config_web.c`) cover these fields too. `rtcm_src` gets the source `ntrip` (`RTCM_SRC_NTRIP`, mode 4), with the auto rule unchanged: the first source to deliver, until it has been silent for 5 s.

### Status
- USB `NTRIP` line: state (off, waiting for the network, resolving, connecting, reading the reply, streaming, waiting N s, gave up), the last failure and its message, the caster's first reply line, the version in use, bytes, frames, CRC errors, skipped bytes, seconds since data, reconnects, the most bytes held.
- `/status.json`: an `ntrip` object with the same, shown on the diagnostics page beside `corrections`.

### lwIP sizing
To measure, not assumed: `MEMP_NUM_TCP_PCB` from 6 to 8 (httpd's listener, browsers, NTRIP). The NTRIP window can hold about 4 of the 16 pool pbufs; watch for page stalls while streaming, and raise `PBUF_POOL_SIZE` to 20–24 (6–12 KB more) only if the bench shows it, and then only after freeing as much elsewhere ("Resources"): with the SD logger built in, the heap's margin would otherwise drop to a few KB.

### As built (2026-12-09)
- **Measured cost** (`pico2_w` pole build, `arm-none-eabi-size` of the objects): code 13.7 KB in flash (`ntrip_proto.c` 9.8 KB, `ntrip.c` 2.6 KB, `ntrip_net_lwip.c` 1.3 KB); SRAM 3.6 KB of `.bss` (the session with its 1 KB header and 768-byte request buffers, the RTCM framer) plus about 330 bytes for the two extra TCP PCBs. Heap after the build: 43.1 KB on `pico2_w` (on `main` at `dca3eed`, with the USB log ring at 16 KB), 48.8 KB on `pico2`. `/config.json` with long NTRIP strings: 3.9 KB of the 7 KB document buffer (host harness).
- **Built only with the web server** (`APP_NTRIP_BUILT` = `APP_WEB_BUILT`): it needs lwIP, and the settings come from the page. With `WEB_MODE=switch` and the switch open, the client does not start.
- **Network:** `ntrip_net_ready()` checks the Wi-Fi station's netif (up, link, address; not the AP) on a Pico 2 W, `eth_netif_get()` on a plain Pico 2, every main-loop pass; the TCP pcb is bound to that netif. A network that goes down closes the session ("no network"); its return starts an attempt at once. AgOpenWeb's "quiet for 3 s after a network change" rule is not built: the 10 s no-data timeout and TCP keepalive (15 s idle, 3 probes 5 s apart) catch a dead path.
- **DNS:** the station gets its server by DHCP; on a plain Pico 2 `eth_dns` (default the gateway) is set with `dns_setserver()`.
- **Backpressure** as planned: `ntrip.c`'s body callback hands the framer at most `gnss_rx_tx_free()` minus the bytes the framer already holds; the rest stays in the pbufs, unacknowledged. A close from the caster is reported only after the bytes before it are taken.
- **GGA:** the receiver's own epoch (`ntrip_client_note_fix()` from `main.c`: position, GGA quality, satellites used, HDOP from STADOP), UTC from the GPS time of week less the leap seconds; the last fix stays after it is lost; none before the first.

### Phase 3 as built (2026-12-10)
- **Driver** (`firmware/drivers/w5500`): `w5500_tcp_connect()` (TCP with no delayed ACK, keep-alive `Sn_KPALVTR`), `w5500_tcp_poll()` (state from `Sn_SR`; at the close, `TIMEOUT` in `Sn_IR` or else a reset, as ioLibrary's `connect()` tells them apart), `w5500_tcp_send()` (non-blocking: busy until the previous `SEND_OK` or while the TX buffer has no room), `w5500_tcp_avail()` / `w5500_tcp_read()`, `w5500_tcp_disconnect()`. The common retry count `RCR` went from 3 to 5 (100 ms base): TCP retransmissions double, so a connection with no answer is dropped after about 6.3 s instead of 1.5 s; ARP for a unicast UDP send now gives up after 0.6 s instead of 0.4 s.
- **Socket 6** (`ETH_NTRIP_SOCK` in `eth.h`): 4 KB RX, 2 KB TX. The RTCM-in socket 1 went from 8 to 4 KB RX to make room (still 8 of AgOpenWeb's 512-byte datagrams between 1 ms polls). `eth.c` closes socket 6 whenever it sets the chip up again and bumps `eth_setup_gen()`, which ends the session.
- **DNS** (`core/dns_query.c`, host test `test_dns_query.c`): an A query with recursion desired, sent over UDP on socket 6 to `eth_dns`, 3 tries 2 s apart; the reply's id must match, CNAMEs before the A record are skipped, compression pointers followed. A dotted address skips it. Then socket 6 is reopened as TCP on a new local port (49152–65535).
- **Transport** (`app/ntrip_net_w5500.c`): `ntrip_net_lwip.c` hands every call there while the session is on the W5500 (`NTRIP_NET_HAS_W5500`: a Pico 2 W with `ETH_STACK=sockets`, the only Pico 2 W build with the client). `ntrip_net` = auto takes the Wi-Fi station while joined, else the W5500; an open session stays on its network and, when that goes down, is closed as "no network" so the next attempt takes the other one. Received bytes are read out of the chip into a 1 KB staging buffer only when it is empty, so the chip's 4 KB window holds the rest (backpressure as with lwIP). A FIN from the caster is reported after the bytes before it are taken; a reset or timeout at once.
- **Page:** the Ethernet choice of `ntrip_net` shows whenever the W5500 is fitted, and the DNS server field whenever the client may use the W5500.
- **Cost** (`pico2_w`, `arm-none-eabi-size` of the objects): `ntrip_net_w5500.c` 1.9 KB code and 2.1 KB `.bss` (the staging buffer and the static DNS buffers, kept off core 0's stack), `dns_query.c` 0.7 KB, the driver's TCP functions about 1.3 KB. Heap after the build 34.1 KB (`pico2_w`), 33.7 KB (`pico2`, unchanged: the module is empty there).

## Phases
Each phase is one commit. No code before it is asked for.

0. **This plan** (2026-12-06), with `plans/README.md`, [rtos-decision.md](rtos-decision.md), [rp2350-feasibility.md](rp2350-feasibility.md) and `TODO.md` brought in line.
1. **Protocol core and host test:** `ntrip_proto.c`, `firmware/tools/test_ntrip.c`, added to `firmware/tools/run_host_tests.sh` and listed in `BUILDING.md`. Cases from AgOpenWeb's behaviour: the 2.0 request with and without a login and GGA; `ICY 200 OK` and one line break followed by `0xD3…`; an `ICY` line alone, then a pause; `SOURCETABLE 200 OK`; HTTP 200 with `Content-Type: gnss/sourcetable`; HTTP 200 with `<html`; 401, 404, 503, `ERROR - Bad Password`; 400 then the 1.0 retry; a chunked body split at every byte offset, and a "chunked" stream that is not; a header over 1 KB; the backoff steps and their reset; no corrections against stream lost; the GGA's checksum and hemispheres.
2. **lwIP transport (Wi-Fi, and Ethernet on a plain Pico 2):** `ntrip_net_lwip.c`, `ntrip.c`, `gnss_rx_tx_free()`, the settings, the config page, the `rtcm_src` source, the status. Builds: `pico2_w`; `pico2_w` with `WEB_MODE=off` (NTRIP left out, no lwIP); `pico2`.
3. **W5500 TCP on a Pico 2 W:** `w5500_tcp_*()` in `firmware/drivers/w5500` (register sequence after `external/ioLibrary_Driver/Ethernet/socket.c`, reference only), `firmware/core/dns_query.c` (the host-tested parser; the socket calls in the app), the `eth_dns` setting, `ntrip_net_w5500.c`; the TCP socket gets 4 KB of the chip's 16 KB RX memory.
4. **Docs:** `docs/settings.md`, the links bullet in `CLAUDE.md`, the module entries in `firmware/MODULES.md`.

## Verification
- Host: `test_ntrip`, and the existing `test_rtcm_frame` and `test_aog_pgn` (which covers `rtcm_src.c`).
- Builds: `pico2_w`, `pico2_w` with `WEB_MODE=off`, `pico2`, without warnings; `arm-none-eabi-size -A` before and after, recorded here in place of the estimates; `check_ram_path.py` clean.
- Bench (Pico 2 W, UM982 on UART1, Wi-Fi station):
  1. Raw TCP mode against the base's TCP stream: frames counted, the receiver reaches RTK fixed, `rtcm_dropped` stays 0.
  2. NTRIP mode against a caster (RTKBase's own caster on the base, or a public one; RTK2go wants an e-mail address as user name): 2.0 accepted or the 1.0 retry taken, GGA arrives at the caster, RTK fixed.
  3. A wrong mount point ends in "mount point not found" without retries; a wrong password in "login rejected"; a caster that is off gives the 1, 2, 4, 8, 15 s backoff.
  4. Wi-Fi pulled or the router power-cycled: the client reconnects within the backoff and corrections resume; core 0 load within a few % of before; the bytes held and the TX waits stay sane; the web pages still load while streaming.
  5. Over the W5500: steps 1–4 on a plain Pico 2 (Phase 2) and on a Pico 2 W (Phase 3). Needs a W5500 module; none has been tested yet. On a Pico 2 W also: a caster given by name (the DNS line in the log), a pulled Ethernet cable with auto and the Wi-Fi station joined (the session moves to Wi-Fi), a router reboot (the chip's 6.3 s retransmission limit or the 15 s keep-alive ends the session), and AgOpenWeb's RTCM on UDP 2233 alongside with no `rtcm_dropped` from the smaller socket 1 buffer.
