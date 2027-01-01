# Remote diagnostics and log upload (incomplete)

## Context
The SD logger ([sd-card-logging.md](sd-card-logging.md)) records the filter's inputs, the raw sensor bytes and the RTCM in to a microSD card with no host. Logs come off by taking the card out, and that plan's step 8 left "upload of finished files to a server over the internet … its own plan when it is wanted". This is that plan.

The tractor case sets the shape: in the field there is no internet, so the card is the buffer and nothing is lost; parked at home the unit joins the home Wi-Fi and uploads what it has not uploaded yet. While in use, a W5500 on a tractor router with internet ([ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md)) lets it upload in the background and keep logging. The same applies to the survey pole and a UAV (Wi-Fi at the office or the field station). The server, on a Linux host on the home LAN, keeps the files, decodes them with the existing log tools, and shows tracks and diagnostics on a map and in dashboards. It also shows the unit live while it is online (heartbeat), and can push settings and a firmware image to it.

Reused from other plans: the TCP transport, the state-machine shape and the backoff of the NTRIP client ([ntrip-client.md](ntrip-client.md)); the Wi-Fi station and AP rules and the settings record ([web-config-server.md](web-config-server.md)); the W5500's hardware TCP on a Pico 2 W ([ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md), [pico-variants-and-options.md](pico-variants-and-options.md)); the card driver, the record framing and `field_log.py` ([sd-card-logging.md](sd-card-logging.md), `BUILDING.md`, "Log tools"). The SD specification's CMD18 / CMD24 / CMD12 behaviour is from the SD Physical Layer Simplified Specification, still to be added as `docs/datasheets/sd-physical-layer-simplified-spec.pdf` (as the SD plan already asks). The RP2350's partition table, `rom_reboot` and try-before-you-buy are in `docs/datasheets/RP-008373-DS-3-rp2350-datasheet.pdf` (boot ROM chapter).

Every rate, size and time below is an estimate, not yet measured.

**Status (2026-12-22): INCOMPLETE, do not build from it yet.** Planned 2026-12-11, no code. A review on 2026-12-22 found errors in the design and parts overtaken by the two-Pico split ([coprocessor-split.md](coprocessor-split.md)) and by the OTA code ([ota-update.md](ota-update.md)). The findings are in the next section. "Protocol" and "Server" were rewritten on 2026-12-25, with "File identity" and "Length of a file", and the server is written for uploads, decoding, dashboards and backup, in its own repository, `OpenGINS-server`; signed commands, remote settings and OTA (the `sign` tool, the `commands` table's use) are not. Its `docs/protocol.md` is the protocol as built and applies where this plan differs. The other sections are still the 2026-12-11 text and are wrong where an open finding says so.

## Review findings (2026-12-22, open)
Checked against `main` at `5d020a8`. Tick a finding off when the section it names is rewritten.

### Written since (2026-12-25)
On the ESP32 port the logs can be downloaded by hand on the web page's Logs tab (`APP_SD_FILES`: `app/sd_log.h` "Files", `core/log_end.c`, `app/web/www/logs.html`). Usable here: the file list, reading a closed file while logging, keeping it from the full-card rule, and the end of a file after a power cut (the first finding below). Measured on the ESP32-P4 over Ethernet: 5.4 MB/s with the log on.

### The unit's side on the ESP32 port (2026-12-25)
Written and run on an ESP32-P4: the protocol in `core/upl/`, the summary in `core/log_sum.c` and `app/sd_log.c`, behind `APP_UPLOAD`. Its plan and results are in the ESP32_GNSS_SMART repository, `plans/log-upload-firmware.md`. Where it differs from "On the card" and "Firmware" below: no upload mode, no archive bit (the server says what it has), the summary holds one GNSS and one NAV record a second and no status text (212 bytes/s), 1/16 of the log's size is reserved for it. The Picos have none of it yet.

### Errors in the design
- [x] **End of a file after a power cut** ("On the card", "Length of a file"). The search for the first all-zero sector is wrong: `f_expand()` reserves space without clearing it, so once old logs have been deleted the tail holds their data and would be uploaded as new. There is no FILL record either; `sd_log.c` pads with MARK. The end is the last MARK carrying the nonce of the file's own FILE record, the rule `field_log.py` already uses. MARKs come about once a second, not in every sector, so each step of a search has to scan ahead for one. Also to handle: a file reserved but never written (its first sector may be an old log's; the file number in the FILE record then doesn't match the name), and a cleanly stopped file, which is truncated to its real length.
- [x] **File identity** ("On the card"). There is no boot counter in the START record. The FILE record's random nonce identifies the file; use it with the volume serial number and the name.
- [x] **Replies are not authenticated** ("Protocol", "Signing"). Only commands are signed. On the plain-HTTP port forward someone on the path could fake `complete: true`; the unit would clear the archive bit and the full-card rule could then delete a log the server never got. The bearer token is readable on the same path, and so are any passwords in a remote settings document. Proposed: an HMAC-SHA256 over every request and reply with a per-unit key that is never sent, with a nonce or counter against replay. That does not hide the contents.
- [ ] **OTA self-test** ("OTA"). Two minutes for the self-test does not fit the boot ROM's 16.7 s try-before-you-buy watchdog. The code as built buys after 4 s of main loop and then erases the previous image, so there is no way back after the buy. Either the self-test fits in 16.7 s or a later fallback needs another mechanism.
- [x] **Summary file size on the card** ("On the card"). 64 MiB reserved beside each 256 MiB log wastes a fifth of the card. Size it from the summary's real rate and the log file's duration.
- [x] **Summary rate** ("Volumes and times"). The 1 s status report is 4–5 KB ([network-serial-port.md](network-serial-port.md)), so a summary holding it is about 160 MB per 10 h day, not 7 MB. Use a compact binary summary record, with the text report left out or written rarely.
- [x] **Whole-file check** ("Protocol"). The server is to compare a sha256 that no request carries. Send it with the final chunk (the unit must then read the whole file again after a resume), or rely on the per-chunk check.
- [x] **Decoding a growing summary** ("Server"). `field_log.py` needs the FILE record at the start of the file, so the worker has to decode the whole summary again, not only the new part.
- [ ] **FatFs options.** `f_chmod()` needs `FF_USE_CHMOD` and the volume serial number (`f_getlabel()`) needs `FF_USE_LABEL`; both are 0 in `drivers/sd_card/ffconf.h`.

### Overtaken by the two-Pico split
- [ ] **Split of the work** ("Firmware"). The card is on the main unit (Pico 2), the network on the coprocessor (Pico 2 W). The HTTP client, the protocol core, the Wi-Fi rescan and the W5500 socket go on the coprocessor; the main unit serves card reads over the link (`LINK_MSG_SD_READ` / `LINK_MSG_SD_DATA`, numbers reserved, not written), the inventory and the archive bit.
- [ ] **Upload time** ("Volumes and times"). The link is the bottleneck: 4 MBaud is 400 kB/s raw, about 250 kB/s left for the upload (estimate). A 10 h day then takes about 2.6 h without RAW_IMU and 5.2 h with it, not 25–160 min. Wi-Fi measured 15–22 Mbit/s with iperf (`firmware/tools/wifi_iperf/README.md`), so it is not the limit. 8 MBaud would roughly halve the time; SPI would be faster (coprocessor-split.md, "SPI or UART between two Picos"). The link's window of 4 frames of 512 bytes may also limit the rate; measure.
- [ ] **RAM** ("Resources", "Decisions"). The heap is about 142 KB on the main unit and 300 KB on the coprocessor (static figures, [docs/ram-usage.md](../docs/ram-usage.md)). The margins here are out of date, and RAM no longer rules out TLS on the coprocessor; the plain-HTTP decision should be taken again.
- [ ] **Switch pin** ("Upload mode"). The split freed GP22 on the main unit. Use it instead of GP27, which then stays free as an ADC input for the wheel angle ([rp2350-feasibility.md](rp2350-feasibility.md) still names GP27).
- [ ] **OTA** ("OTA"). The partition table, the write path and the update of both boards are written. This plan should add only the pull from the server, the signature, and updating the two boards as a pair (the link protocol version must match). The slots are 2012 KB, not 1.5 MB, and the 512 KB geoid region does not fit beside them.

### Gaps
- [ ] **Power after key-off.** Not solved, and it matters more with uploads of hours: the unit has to stay powered with the key off, or upload much less.
- [ ] **Phase 1 has no real test files.** The SD logger has not run on a card yet; its bench steps ([sd-card-logging.md](sd-card-logging.md)) come first.
- [ ] **Local update path.** Signing covers only commands from the server. Anyone on the station network can still install firmware with `POST /update` or change settings on the web page, so "cannot be used to change a unit" holds for the server path only.

### Second review: the server (2026-12-25)
Found while planning the server's containers; "Protocol" and "Server" are rewritten with them.
- [x] **"Fetch first" by byte range** cannot work with a server that only appends: the range would be answered 409. A want is a whole file.
- [x] **1 Hz track.** `field_log_1s.py` writes no latitude or longitude, and it ignores the MARK nonce, so after a power cut it reads an older log's tail. The worker takes its rows from `field_log.py`.
- [x] **Expired logs came back.** What the server has received is kept in the database, apart from the file, so a log removed by retention is not uploaded again.
- [x] **Reindex does not rebuild everything:** units, keys, commands, wants and heartbeats exist only in the database, so it is backed up.
- [x] **Rate limit and PostGIS.** Stock Caddy has no rate limit; ingest limits per unit. `postgis/postgis` is built for amd64 only and no planned query needs it: plain PostgreSQL.
- [x] **Reserved summary files.** `field_log.py` knew a reserved, never written file only by the name `LOGnnnnn.BIN`; extend `LOG_NAME` to `SUM` with the summary file.
- [ ] **`field_log_1s.py`** should follow the MARK rule, or refuse SD files.

### Decided 2026-12-25
- **HMAC on every request and reply** ("Protocol").
- **By default the summaries and only the logs asked for** from the server go up; full upload is an option. This also eases the key-off problem.

Still proposed: the link at 8 MBaud first.

## Decisions (2026-12-11)
- **Upload mode:** a switch on a GPIO or a button on the web page puts the unit in upload mode: logging stops cleanly, the IMU, GNSS and RTCM paths stop, and the unit uploads with the whole card and core 0 to itself. Leaving upload mode reboots the unit.
- **Upload while in use:** when a network with a route to the server is up while the unit is in use (typically the W5500 on a tractor router), the unit uploads in the background and keeps logging.
- **Server:** on the home LAN, as a Docker Compose stack that runs on any Linux host. From outside, a port forward on the home router to a reverse proxy; plain HTTP, with a per-unit token (changed 2026-12-25: a per-unit key that is never sent, "Protocol"). No TLS on the Pico: mbedTLS needs 40–60 KB of SRAM per session ([ntrip-client.md](ntrip-client.md), "Resources"), more than is left next to the SD ring. Logs and the token travel in clear over the internet path; accepted. Commands to the unit are signed ("Signing"), so the clear path cannot be used to change a unit.
- **What goes up** (changed 2026-12-25: the full files only when asked for, or with full upload set)**:** a small 1 Hz summary file first, so the server shows the day within minutes; the full `LOG*.BIN` files after, in the background.
- **Scope:** upload, live heartbeat, map and dashboards, remote settings, firmware update (OTA). Alerts are not part of this plan.

## Goals
- **Nothing lost to the upload:** logging never pauses for it outside upload mode. A file leaves the card only once the server holds all of it, unless the card is full and logging needs the room (then the oldest uploaded file goes first; see "On the card").
- **Resumable at any byte:** a power cut, a dropped link or a key-off in the middle of a file costs only time.
- **The same bytes on the server as on the card.** The server decodes with `field_log.py` and `field_log_1s.py`, never a second parser.
- **No effect on the filter:** core 1 untouched; core 0's longest pass within the SD plan's bound, the IMU and GNSS DMA rings never overflow.
- **Commands signed:** a unit applies settings or a firmware image only if signed by a key that never sits on the server.

## Volumes and times
| Item | Size (estimate) |
|---|---|
| Full log, 10 h day, raw IMU off / on (SD plan, "Volume") | 2.3 GB / 4.7 GB |
| Summary file (1 Hz), 10 h day | about 7 MB (200 B/s) |
| Upload rate, CYW43 Wi-Fi or W5500, lwIP / chip TCP | 0.5–1.5 MB/s, to measure in phase 3 |
| Full day at that rate | 25–160 min |
| Summary of a day | under 1 min |
| Server disk per unit and season (200 days), before compression | 0.5–1 TB |

The full log is mostly IMU samples, so `zstd` on the server after a file is decoded should gain something (ratio to measure). The server keeps full logs for a set retention (default 90 days) and summaries and the database for good. Raw IMU off halves both the card and the upload; it can stay off once the TM210 parser and corrections are trusted.

## On the card
**Summary file `SUMnnnnn.BIN`.** Same framing and record types as the log, so `field_log.py` reads it unchanged:
- NAV decimated to 1 Hz, the 1 s status report (TEXT), CONFIG at each START and settings save;
- event records, written when they happen: DROPPED, card errors, RTK fix-type changes, INS mode changes, IMU health changes ([imu-health.md](imu-health.md)), the reset reason at boot, entering upload mode.

It is written by the same `sd_log` writer, not FatFs: at a 512-byte block boundary of the main stream the writer stops the CMD25 multi-block write (stop token), writes one summary block with CMD24 to the summary file's next sector, and starts CMD25 again at the main file's next sector. A summary block fills about every 2.5 s, and a partial block is padded with a FILL record and written every 10 s, so a power cut loses at most about 10 s of summary (the full log still has them). The summary file is preallocated and contiguous like a log file (64 MiB, about 90 h, so one per log file is plenty), and carries the log file's number.

**Uploaded mark: the FAT archive attribute.** `f_chmod(name, 0, AM_ARC)` clears it once the server confirms it holds the whole closed file; FatFs creates files with it set. One metadata write per file, done when the writer is between files (FatFs runs only at those moments, as in the SD plan). A PC sees the mark too (`attrib` on Windows). This changes the SD plan's full-card rule: when the next file does not fit, delete the oldest `LOG*.BIN` / `SUM*.BIN` pair with the archive bit cleared; only if there is none, the oldest pair regardless, counted as "deleted before upload" in the status and in an event record. Files renamed by the user (not matching `LOG*` / `SUM*`) stay out of both, as now.

**File identity:** the card's volume serial number, the random nonce of the file's FILE record, and the file name. Numbers restart after a card is formatted, and a card can move between units; the three keep the files apart on the server.

**Length of a file.** The active file's length is the writer's sector count in RAM. A file cut by a power loss has a full-size reservation whose tail may hold an older log: its end is the last MARK carrying its own nonce, found by `core/log_end.c`. A file whose FILE record does not carry its own number was reserved and never written; it is not listed.

**Reading:** from the file's first sector (taken from the FatFs object at mount, as the writer does at open), raw, never through FatFs per chunk. The card driver (`firmware/drivers/sd_card`) gets a CMD18 multi-block read by DMA (SPI1 RX, TX channel sending 0xFF), with the start-token wait and the CMD12 stop polled from the main loop like the writer's busy wait.

## Firmware

### Upload mode (`firmware/app/upload_mode.c`)
- **Entry:** a switch to ground on a free GPIO, **GP27 proposed** (`PIN_UPLOAD_SWITCH` in `board_pins.h`, internal pull-up, debounced 200 ms; a setting turns it on). GP27 was kept free as an ADC input for the wheel-angle idea in [wheel-odometry-aiding.md](wheel-odometry-aiding.md); if that is built, the switch moves (or shares GP22's web-mode switch on a unit built with `WEB_MODE=always`). Or the button on the web page's status tab (refused from the open AP, like other actions).
- **At run time:** `sd_log` stops cleanly (last partial block written), then the sensor polls, the NTRIP client, the Bluetooth and USB RTCM paths and the position outputs stop. Core 1 gets no IMU samples, runs its IMU-less epochs and drops to mode NONE by itself; nothing changes on core 1. The UART DMA keeps running into its rings, which just overrun (counted, harmless).
- **At boot with the switch closed:** straight into upload mode, without probing the IMU or configuring the receiver (no receiver commands at all).
- **Leaving:** open the switch or press "back to normal" → reboot. A reboot re-initialises the receiver, the IMU and the filter cleanly, which a live restart of all of them would not.
- **Wi-Fi in upload mode:** station only, retried for ever with the existing backoff; the AP does not start. With no station in 5 min the LED says so; the USB status line still works.
- **Buffers:** the SD log ring (32 KB) is idle and becomes the read buffer, 32 KB per read (64 sectors, one CMD18).
- **When done:** all files uploaded → LED "done", heartbeat continues, the unit stays in upload mode until the switch is opened or it is powered off.

### Upload while logging
When a network with a route to the server is up in normal mode (see "Which network"):
- **Order:** heartbeat; summary files, newest first; files the server asked for ("want" list); then, with full upload set, the other logs oldest first, so the full-card rule finds uploaded files to delete. A setting chooses how far it goes: off / summary only / all.
- **Interleaved reads:** at a block boundary the writer stops CMD25, reads up to 16 sectors (8 KB) with CMD18 into a 4 KB × 2 buffer, and restarts CMD25. A read window is only started while the SD ring is under 25 % full; the card's write busy after a restarted CMD25 is the risk, so the bench (phase 5) measures the busy histogram with reads in between and the ring's peak fill, as the SD plan's step 2 does without them.
- **Rate cap** (`upl_rate_kbs`, default 200 kB/s while logging): leaves the card and core 0 their margin; the full logs catch up at home.
- **Free space:** the full-card rule above is the only interaction; logging always wins.

### Which network
- The upload uses the same rule as the NTRIP client's `ntrip_net`: `auto` (Wi-Fi station while joined, else the W5500), `wifi`, `ethernet`. It runs only when `upl_host` resolves and `/api/v1/hello` answers; a failed hello backs off 1, 2, 4, 8, 15 s, then 60 s.
- **Wi-Fi AP fallback, changed:** today the unit falls back to the open AP `OpenGINS` 30 s after boot without a station link and stays there until a reboot ([web-config-server.md](web-config-server.md), decided 2026-11-13). A unit that boots in the field would then never rejoin the home network on arrival. New rule: while in AP fallback with no client associated, scan for the station SSID every 60 s; when it is seen, stop the AP and join. A connected phone keeps the AP (the 2026-11-13 reason: no channel change under a connected phone). Revises that decision; [web-config-server.md](web-config-server.md) points here.
- **W5500 on a Pico 2 W:** the chip's own TCP on **socket 7**, alongside the NTRIP client's socket 6 (`ETH_NTRIP_SOCK`). TX buffer 8 KB for socket 7 (the chip has 16 KB of TX in all; take it from sockets that have no TX traffic), RX 2 KB. On a plain Pico 2 and on Wi-Fi: lwIP raw TCP, one more PCB (`MEMP_NUM_TCP_PCB`). `TCP_SND_BUF` bounds lwIP's upload rate; raise it in upload mode only, if the heap allows (measure).

### Modules
- **`firmware/core/upl_proto.c` / `.h`** (platform-free, host-tested, the Teensy port can use it): the session state machine in the shape of `core/ntrip_proto.c`: events in (connected, bytes in, sent, closed, tick), callbacks out (connect, send, close, read sectors). HTTP/1.1 request builder, response parser (status line, `Content-Length`, JSON reply read with a small scanner, no allocation), the chunk scheduler (which file, which offset, in the order above), backoff and timeouts (connect 10 s, reply 30 s).
- **`firmware/core/net_tcp.h`** with `net_tcp_lwip.c` and `net_tcp_w5500.c` in `firmware/app/`: the NTRIP transport (`ntrip_net.h`, `ntrip_net_lwip.c`, `ntrip_net_w5500.c`) generalised to more than one session, used by NTRIP and upload. The NTRIP client changes only its includes.
- **`firmware/app/upload.c`:** glue: card inventory, reads through `sd_log`, the archive-bit change, settings, status, the heartbeat body from the existing `/status.json` builder (`web_set_status_json()`).
- **`firmware/app/upload_mode.c`:** entry, exit, the switch, the LED pattern.
- **`firmware/core/sig_ed25519.c`:** the signature check ("Signing").
- All on core 0, in flash. No new ISR, nothing reachable from core 1; `check_ram_path.py` must stay clean.

### Identity and settings
- **Unit id:** the RP2350's 64-bit unique id (`pico_get_unique_board_id()`), behind a new `core/port` call so the core stays platform-free; shown on the status page for registering the unit on the server.
- **Settings** (appended to `settings_t`, version bump, migrated by size as before; refused from the open AP like the other network fields):

| Setting | Default | Meaning |
|---|---|---|
| `upl_on` | off | upload and heartbeat at all |
| `upl_host`, `upl_port` | empty, 8080 | the server (name or address); from outside the proxy's name and port |
| `upl_tls` | off | HTTPS, only on units that can (the ESP32-P4; record version 23) |
| `upl_key` | empty | per-unit key, 32 bytes as hex, write-only like `ntrip_pass` |
| `upl_net` | auto | auto / wifi / ethernet |
| `upl_while_logging` | summary | off / summary / all |
| `upl_rate_kbs` | 200 | cap while logging |
| `hb_s` | 10 | heartbeat period, 0 = off |
| `upl_switch` | off | the GP27 upload switch is fitted |

About 150 bytes more in the flash record.

### Status
- USB `UPL` line and an `upl` object in `/status.json` (status page): mode (off / normal / upload mode), network, server state (no network, unreachable, rejected token, ok), files pending and done, bytes left, rate now, estimated time left, last error, files deleted before upload, the last command applied.
- LED in upload mode: slow blink uploading, steady done, fast blink no server.

### Resources (estimates)
- **SRAM while logging:** the 8 KB read double buffer, the session with its header buffers (about 2 KB), one TCP PCB. Against the margin left after NTRIP (about 13 KB, [ntrip-client.md](ntrip-client.md), "Resources"): tight; take the read buffer from the USB log ring when USB logging is off, or shrink it to 4 KB. Check on the `MEM` line. In upload mode the 48 KB SD ring is free.
- **Flash:** 15–25 KB for protocol, glue and signature check.
- **Core 0:** HTTP framing is cheap; the cost is the CMD18 waits, all polled. Measured in phase 3 and 5.

## Protocol
Version 1, rewritten 2026-12-25. HTTP/1.1 over plain TCP, JSON for control, raw bytes for file data. One request at a time on one connection, kept open. The contents are not hidden; they cannot be changed, forged or replayed.

### Authentication
Each unit has a random 32-byte key `K`, given at registration and never sent. MAC is HMAC-SHA256, written as lower-case hex. Lines are joined with a single `\n`, with none at the end.

| Header | Request | Reply |
|---|---|---|
| `X-Unit` | the unit id, lower-case hex, 12 to 32 digits (the RP2350's is 16) | |
| `X-Session` | the session id; left out of `POST /session` | |
| `X-Count` | decimal; 0 for `POST /session`, then higher in each request of the session | |
| `X-Body-SHA256` | SHA-256 of the body (of nothing, if empty) | the same for the reply's body |
| `X-Auth` | MAC of `OG1-REQ`, method, path with query as sent, unit, session (empty line if none), count, body hash | MAC of `OG1-REP`, the request's `X-Auth`, status code, body hash |

- **Session:** `POST /api/v1/session`, body `{"nonce": "<32 hex digits>"}`, signed with `K`. The reply, signed with `K`, gives `session` and the server's own `nonce`. Everything after is signed with the session key, the MAC under `K` of `OG1-SES`, the unit's nonce, the server's nonce. The unit needs no clock and stores no counter: a new session starts after each boot or connection loss. A session ends after 1 h without a request.
- **Replay:** a count not higher than the last one accepted in the session is refused. A replayed `POST /session` only opens a session whose key the sender cannot compute; it does not end another.
- **Refusal:** the server answers 401 without `X-Auth`. The unit takes any reply without a valid `X-Auth` as a lost connection: it backs off and opens a new session, and never changes a file's archive bit on it.
- **A lost reply** is not repeated by the server. The unit sends the request again with a new count; a chunk that had arrived then gets 409 with the length, and the unit goes on from there.

### Requests
A file is `<vol>/<nonce>/<name>`: volume serial and FILE nonce as 8 hex digits each, and the name, `LOGnnnnn.BIN` or `SUMnnnnn.BIN`.

| Request | Body | Reply |
|---|---|---|
| `POST /api/v1/session` | see above | see above |
| `POST /api/v1/hello` | firmware version, settings hash, free space, and for each file: id, length, closed or active, uploaded mark | for each file the bytes received and whether complete; `want`: the files to send first; the sequence number of a pending command, if any |
| `PUT /api/v1/file/<id>?offset=N` | up to 64 KB of the file | 200 `{"length": n, "complete": false}`; 409 with `length` if `offset` is not the server's length; 400 if the body does not match its hash (send it again) |
| the same with `&final=1&size=S[&sha256=H]` | the last chunk of a closed file; may be empty | 200 with `complete: true` and the server's `sha256` once it holds S bytes; 422 if the size or the hash is wrong (the server drops the file and its length is 0 again) |
| `POST /api/v1/status` | the `/status.json` document | 200, with a pending command's sequence number if any |
| `GET /api/v1/cmd/<seq>` | | the signed command (settings document, or a firmware manifest) |
| `GET /api/v1/fw/<sha256>?offset=N` | | up to 64 KB of a firmware image |
| `POST /api/v1/cmd/<seq>/ack` | result, new settings hash or firmware version | 200 |

- The server appends a chunk and `fsync`s before answering, so a 200 means the bytes are on disk. Only an authenticated `complete: true` lets the unit clear the archive bit.
- **Whole-file hash:** optional. Each chunk is checked at its offset, so a unit that resumed need not read the file again; `upload-card` always sends the hash.
- **Active file:** uploaded up to its current length without `final`, and resumed later.
- **Received stays received:** length, hash and `complete` are kept when retention removes the file.
- `GET /api/v1/health` needs no authentication and says only whether the server works.

## Signing, remote settings and OTA

### Signing
An Ed25519 key pair made once on the PC; the private key stays on the PC (with a backup), never on the server. The public key is compiled into the firmware (`APP_CMD_PUBKEY`). A command is a small JSON document with the unit id, a sequence number higher than the last applied (kept in the flash record), the kind and its content, signed as a whole. The server only stores and hands out signed commands. The check is Monocypher's `crypto_eddsa_check` (vendored in `external/` with its licence in `external/README.md`; a few KB of flash, under 1 KB of stack). So a stolen upload key, or someone on the clear path, can upload junk or read logs, but cannot change a unit.

### Remote settings
- The command carries a settings document in the format the config page posts, applied through the same parser (`config_web.c`), with the same checks and refusals.
- Applied only in upload mode or at standstill (speed under 0.2 m/s for 10 s), never mid-run; settings that apply at reboot today (antenna mode, …) still do.
- The ack carries the new settings hash; the server shows the unit's settings as applied, and the config page shows "changed remotely at …, command <seq>".

### OTA
The local update (a UF2 sent to the unit's `POST /update`) is written: [ota-update.md](ota-update.md), with the partition table, the write path and the TBYB cycle. What this plan adds on top is the pull from the server and the signature.
- **Flash layout:** RP2350 partition table with two image slots (A/B). The image is about 0.82 MB today (`.text` + `.rodata`, [ntrip-client.md](ntrip-client.md), "Resources"); two 1.5 MB slots, the 512 KB geoid region planned in [geoid-formats.md](geoid-formats.md) and the flash records at the end (`firmware/port/pico/flash_rec.c`) fit the 4 MB flash with room to spare. Check the record sectors and the geoid region's place against the table before fixing it. Moving a unit to the partition table is a one-time `picotool` step over USB or SWD (to be written up in `BUILDING.md`).
- **Fetch:** only in upload mode. The command names the image's version, length and sha256; the unit downloads it to the card (`FWnnnnn.BIN`, preallocated, resumable like an upload), checks the sha256, then programs the inactive slot from the card in 4 KB sectors (`flash_safe_execute`, core 1 idle in upload mode anyway), reads it back and checks the sha256 again.
- **Switch:** reboot into the new slot with try-before-you-buy (`rom_reboot` with the flash-update flag). The new image runs a self-test (IMU found, receiver answers, web up, server reached, within 2 min) and then calls `rom_explicit_buy()`; if it does not, the next reboot (watchdog) returns to the old slot, which reports the failed update in its next hello.
- The receiver's own firmware stays out of scope (UPrecise over COM3, `CLAUDE.md`).

## Server (repository `OpenGINS-server`, containers)
Rewritten 2026-12-25. The code, its use (`README.md`) and the protocol as built (`docs/protocol.md`) are in `OpenGINS-server`, not here; this section is the design. Everything runs in containers, from one `compose.yaml`; the host needs only a container engine: Docker with Compose v2 (the reference), or rootless Podman with Docker's Compose as its provider (`podman-compose` does not work). The host is chosen at install, amd64 or arm64. Names, addresses and the forwarded port of the actual install stay in the private notes and out of the public export, not in this plan or the code.

| Service | Image | Job |
|---|---|---|
| `proxy` | Caddy | the forwarded port: only `/api/v1/*`, body limit 70 KB, timeouts |
| `ingest` | ours: Python, FastAPI + uvicorn | the protocol above; append + `fsync` per chunk; limit per unit |
| `migrate` | ours | brings the database schema up to date and exits; the others wait for it |
| `worker` | ours | decodes with `field_log.py`: a summary whole each time it has grown, a full file when complete; fills the database; compresses with zstd; retention |
| `db` | PostgreSQL | tables below; also the worker's queue |
| `grafana` | Grafana | provisioned data source and dashboards, on the LAN port only |
| `backup` | PostgreSQL | nightly `pg_dump` |

Our image is one, with several commands. It uses an unchanged copy of `firmware/tools/field_log.py` (`vendor/` there), never a fork: a record type added to the firmware and the tool reaches the server when that copy is updated and the image rebuilt. `worker reindex` rebuilds the tracks and events from the files; units, keys, commands, wants and heartbeats exist only in the database and need its backup. The unit keys are stored encrypted with a master key kept in a secret file, which must be backed up apart from the dump.

**Tables:** `units` (id, name, encrypted key, last seen, firmware, settings hash), `sessions`, `files` (unit, volume, nonce, name, length received, sha256, complete, state of the file on disk, first and last UTC from the TIME records), `track_1hz` (file, time, latitude, longitude, height, fix type, satellites, position sigmas, speed, heading, INS mode, RTK age), `events` (unit, time, kind, details as `jsonb`), `heartbeats` (unit, time, status `jsonb`, position), `commands` (unit, sequence, kind, signed blob, state, acked at), `wants` (file). Full-rate data (10 Hz NAV, 800 Hz IMU, raw bytes) stays in the files; the dashboards link to a file and time for replay on the PC.

**Dashboards:**
- **Map:** the tracks of a day or a unit on a Geomap panel, coloured by fix type (RTK fixed / float / DGPS / single / INS only), events as markers.
- **Diagnostics per day:** position sigmas, RTK age, satellites, INS mode, dropped records, card errors, IMU health, from `track_1hz` and `events`.
- **Live:** units seen in the last minute with their heartbeat (mode, fix, upload backlog, card free space).
- **Upload backlog** per unit: bytes on the card not on the server.
- **Fetch first:** a link that adds a file to `wants`, which the unit uploads before the rest at its next hello.

**Tools** (containers from our image, started on demand):
- `upload-card`: uploads a card or folder, mounted read-only, with the unit's protocol. It never writes to the card; it lists the files the server has complete. The server is useful before any firmware exists.
- `admin`: register a unit (prints its key once), list files, queue a command or a firmware image.
- `sign`: signs a command, with the private key mounted read-only and no network; run on the PC, never on the server.
- `sim-unit`: a unit in software for the tests, with cuts, resends and bad data; a generator writes SD-format logs, power cuts included, so the server's tests do not wait for the SD logger's bench steps.

## Phases
1. **Server:** the containers, `ingest`, `worker`, schema, dashboards, `upload-card`, `admin` (register only). Tests on generated SD files, at the end on real ones from the SD plan's bench runs. Written 2026-12-25 and tested with generated files, a simulated unit and one real USB log wrapped as an SD file; real SD cards are still to do.
2. **Card side:** summary file, CMD18 read, inventory and end search, archive bit, the full-card rule. Host tests for the inventory, end search and the summary decimation; bench on miniPi's Pico.
3. **Upload mode over Wi-Fi:** `upl_proto`, the `net_tcp` split (NTRIP retested), the switch and the web button, the Wi-Fi rescan rule, status and LED. Measure the upload rate and core 0's longest pass.
4. **Heartbeat** and the live dashboard.
5. **Upload while logging** (interleaved reads, the rate cap) over the W5500, then the port forward and the proxy.
6. **Remote settings** with signing.
7. **OTA:** partition table, download to card, program, try-before-you-buy.

Each phase updates `firmware/MODULES.md`, `BUILDING.md` ("Log tools": the server; "Host tests"), `TODO.md` and this plan's status line. A change to the protocol or the log format also goes to `OpenGINS-server`.

## Verification
- **Phase 1:** upload a card with `upload-card`; kill it mid-file 10 times and resume; each file on the server is byte-identical (sha256) to the card's; the worker's CSVs equal `field_log.py decode` run locally; the track shows on the map. A wrong key and a replayed request are refused; a chunk with a bad hash is resent.
- **Phase 2:** a bench log with summary on: the summary decodes, its 1 Hz NAV matches every tenth NAV of the full log; 20 power cuts (as SD plan step 4) leave both files readable and the end search finds each end within one sector of the last record; the full-card test deletes uploaded pairs first.
- **Phase 3:** on miniPi's Pico, a card with 1 GB of logs uploads in upload mode; pull the Wi-Fi and the power mid-file and it resumes; boot with the switch closed configures no sensor; the rate and core 0's longest pass are recorded here; `check_ram_path.py` clean; NTRIP still runs on the `net_tcp` split.
- **Phase 5:** 1 h on the bench logging all records while uploading over the W5500: 0 dropped records, SD ring peak fill, the card busy histogram with reads in between, IMU and GNSS ring overflows 0, core 1's late count unchanged.
- **Phase 6:** a settings command with a wrong signature, a wrong unit id or an old sequence number is refused and reported; a good one applies only at standstill.
- **Phase 7:** an image that fails its self-test returns to the old slot after the watchdog reboot and says so; a power cut while programming the inactive slot leaves the running slot untouched.
- **Field:** a day on the tractor with no internet, then home: the summary is on the map within minutes of joining, the full logs within the time measured in phase 3.

## Open items
- The CYW43's and the W5500's real TCP upload rates, which decide whether a full day fits an evening (phase 3).
- Card write busy with interleaved reads (phase 5); if it is bad, upload while logging stays at summaries only.
- Whether the tractor router's uplink is fast enough for more than summaries while driving.
