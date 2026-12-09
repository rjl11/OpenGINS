# NTRIP client on the Pico (Wi-Fi and Ethernet)

## Context
Today the receiver's RTK corrections come from someone else's NTRIP client: SW Maps on the phone over Bluetooth or USB on the survey pole ([rtcm-over-bluetooth.md](rtcm-over-bluetooth.md)), AgOpenWeb over UDP 2233 on the tractor ([ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md)). This plan puts an NTRIP client on the Pico itself, so the unit gets corrections straight from a caster, or from our own base, over the Pico 2 W's Wi-Fi station or the W5500, with no phone or tablet in between. It feeds the same path as the other sources: `rtcm_frame.c` → `rtcm_src.c` → `gnss_rx_send_rtcm()` → COM1.

Earlier plans said this was not coming to the Pico ([rtos-decision.md](rtos-decision.md), [rp2350-feasibility.md](rp2350-feasibility.md), "Later option"). It was planned on 2026-12-06 after checking the resources below. No code is written yet.

The behaviour is taken from AgOpenWeb's NTRIP client (`Shared/AgOpenWeb.Services/`, `develop` at `a5387de09`, 2026-12-06): `NtripClientService.cs`, `Ntrip/NtripSession.cs`, `Ntrip/NtripConnection.cs`, `Ntrip/NtripRequest.cs`, `Ntrip/NtripHeaderScanner.cs`, `NtripResponse.cs`, `Ntrip/NtripOutcome.cs`, `Ntrip/ConnectionErrors.cs`, `ChunkedDecoder.cs`, `NtripCredentials.cs` and `Plans/RTCM_FORWARDING_PLAN.md`. It is C# under Apache-2.0; we port the behaviour and write our own C.

## Resources
Measured figures from the other plans:
- **SRAM:** 97 KB of main SRAM free after the 2026-12-05 trim, pole build with Wi-Fi and Bluetooth ([web-config-server.md](web-config-server.md), "Memory layout").
- **Flash:** about 760 KB used of 4 MB (same build).
- **Core 0 CPU:** 15–19 % with the log off ([wheel-odometry-aiding.md](wheel-odometry-aiding.md), "Field testing"; [rp2350-feasibility.md](rp2350-feasibility.md)). RTCM is 1–3 kB/s; framing it costs nothing measurable. Core 1 is not touched.
- **lwIP** already has `LWIP_TCP`, `LWIP_DNS`, `LWIP_TCP_KEEPALIVE`, 6 TCP PCBs, a 16 KB heap, 16 pool pbufs and a 4 × MSS TCP window (`firmware/app/lwipopts.h`).

Cost (estimate, not yet measured): flash 12–20 KB for the protocol core, two transports, settings, page and status; SRAM about 4 KB of our own state, plus lwIP's share (one more TCP PCB, the receive window held in pool pbufs).

TLS (NTRIPS, port 2102) is left out. mbedTLS needs roughly 40–60 KB of SRAM per session (estimate), too much of the 97 KB; casters and RTKBase serve plain NTRIP on 2101.

## Limits found in the code
1. **A Pico 2 W drives the W5500 through the chip's own sockets** (`ETH_STACK=sockets`; `lwip` on a Pico 2 W needs `WEB_MODE=off`, [pico-variants-and-options.md](pico-variants-and-options.md)). The `w5500` driver has UDP and MACRAW only (`w5500_udp_open()`, `w5500_macraw_open()`), so NTRIP over Ethernet on a Pico 2 W needs a TCP mode in the driver and a DNS query of our own. On a plain Pico 2 (`ETH_STACK=lwip`) it is the same lwIP code as on Wi-Fi.
2. **The W5500 settings have no DNS server**, only `eth_ip`, `eth_mask` and `eth_gw`. A caster given by name needs one.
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
To measure, not assumed: `MEMP_NUM_TCP_PCB` from 6 to 8 (httpd's listener, browsers, NTRIP). The NTRIP window can hold about 4 of the 16 pool pbufs; watch for page stalls while streaming, and raise `PBUF_POOL_SIZE` to 20–24 (6–12 KB more) only if the bench shows it.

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
  5. Over the W5500: steps 1–4 on a plain Pico 2 (Phase 2) and on a Pico 2 W (Phase 3). Needs a W5500 module; none has been tested yet.
