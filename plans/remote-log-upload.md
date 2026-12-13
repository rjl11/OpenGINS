# Remote diagnostics and log upload

## Context
The SD logger ([sd-card-logging.md](sd-card-logging.md)) records the filter's inputs, the raw sensor bytes and the RTCM in to a microSD card with no host. Logs come off by taking the card out, and that plan's step 8 left "upload of finished files to a server over the internet … its own plan when it is wanted". This is that plan.

The tractor case sets the shape: in the field there is no internet, so the card is the buffer and nothing is lost; parked at home the unit joins the home Wi-Fi and uploads what it has not uploaded yet. While in use, a W5500 on a tractor router with internet ([ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md)) lets it upload in the background and keep logging. The same applies to the survey pole and a UAV (Wi-Fi at the office or the field station). The server, on a Linux host on the home LAN, keeps the files, decodes them with the existing log tools, and shows tracks and diagnostics on a map and in dashboards. It also shows the unit live while it is online (heartbeat), and can push settings and a firmware image to it.

Reused from other plans: the TCP transport, the state-machine shape and the backoff of the NTRIP client ([ntrip-client.md](ntrip-client.md)); the Wi-Fi station and AP rules and the settings record ([web-config-server.md](web-config-server.md)); the W5500's hardware TCP on a Pico 2 W ([ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md), [pico-variants-and-options.md](pico-variants-and-options.md)); the card driver, the record framing and `field_log.py` ([sd-card-logging.md](sd-card-logging.md), `BUILDING.md`, "Log tools"). The SD specification's CMD18 / CMD24 / CMD12 behaviour is from the SD Physical Layer Simplified Specification, still to be added as `docs/datasheets/sd-physical-layer-simplified-spec.pdf` (as the SD plan already asks). The RP2350's partition table, `rom_reboot` and try-before-you-buy are in `docs/datasheets/RP-008373-DS-3-rp2350-datasheet.pdf` (boot ROM chapter).

Every rate, size and time below is an estimate, not yet measured.

**Status (2026-12-11):** planned, no code.

## Decisions (2026-12-11)
- **Upload mode:** a switch on a GPIO or a button on the web page puts the unit in upload mode: logging stops cleanly, the IMU, GNSS and RTCM paths stop, and the unit uploads with the whole card and core 0 to itself. Leaving upload mode reboots the unit.
- **Upload while in use:** when a network with a route to the server is up while the unit is in use (typically the W5500 on a tractor router), the unit uploads in the background and keeps logging.
- **Server:** on the home LAN, as a Docker Compose stack that runs on any Linux host. From outside, a port forward on the home router to a reverse proxy; plain HTTP with a per-unit token. No TLS on the Pico: mbedTLS needs 40–60 KB of SRAM per session ([ntrip-client.md](ntrip-client.md), "Resources"), more than is left next to the SD ring. Logs and the token travel in clear over the internet path; accepted. Commands to the unit are signed ("Signing"), so the clear path cannot be used to change a unit.
- **What goes up:** a small 1 Hz summary file first, so the server shows the day within minutes; the full `LOG*.BIN` files after, in the background.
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

**File identity:** the card's volume serial number, the file name, and a CRC-32 of the file's first sector (its START record, with the boot counter and firmware version). Numbers restart after a card is formatted, and a card can move between units; the triple keeps them apart on the server.

**Length of a file.** The active file's length is the writer's sector count in RAM. A file closed by a power cut has a full-size reservation with a zero tail; its length is found at mount by a binary search for the first all-zero sector (about 19 single-sector reads for 256 MiB), kept in RAM. This works because every written sector holds at least one record sync byte (a partial block is padded with a FILL record, never zeros). A file closed cleanly gets the same treatment, so there is one rule.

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
- **Order:** heartbeat; summary files, newest first; ranges the server asked for ("want" list); then full logs oldest first, so the full-card rule finds uploaded files to delete. A setting chooses how far it goes: off / summary only / all.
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
| `upl_host`, `upl_port` | empty, 8080 | the server (name or address); from outside the forwarded port |
| `upl_token` | empty | per-unit token, write-only like `ntrip_pass` |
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
HTTP/1.1 over plain TCP, JSON for control, raw bytes for file data. Every request carries `Authorization: Bearer <token>` and `X-Unit: <uid hex>`. One request at a time on one connection, kept open (`Connection: keep-alive`).

| Request | Body | Reply |
|---|---|---|
| `POST /api/v1/hello` | firmware version, settings hash, boot counter, card volume serial, inventory: for each file its id (name + first-sector CRC), kind (LOG / SUM / FW), length, archive bit, closed or active | for each file the bytes the server has; the "want" list (file and byte range the dashboard asked for); the sequence number of a pending command, if any |
| `PUT /api/v1/file/<vol>/<name>?offset=N` | up to 64 KB of the file; headers `X-First-CRC`, `X-CRC32` of the body, `X-Final: 1` on the last chunk of a closed file | 200 with the server's new length, and `complete: true` after a final chunk whose total length and sha256 match; 409 with the server's length if `offset` is not where the server is (the unit continues from there); 400 on a CRC mismatch (the chunk is sent again) |
| `POST /api/v1/status` | the `/status.json` document | 200, with a pending command's sequence number if any |
| `GET /api/v1/cmd/<seq>` | | the signed command (settings document, or a firmware manifest) |
| `GET /api/v1/fw/<sha256>?offset=N` | | up to 64 KB of a firmware image |
| `POST /api/v1/cmd/<seq>/ack` | result, new settings hash or firmware version | 200 |

The server appends a chunk to the file and `fsync`s it before answering, so a 200 means the bytes are on disk. On `complete: true` the unit clears the file's archive bit. A file the unit is still writing is uploaded up to its current length, without `X-Final`, and resumed later.

## Signing, remote settings and OTA

### Signing
An Ed25519 key pair made once on the PC; the private key stays on the PC (with a backup), never on the server. The public key is compiled into the firmware (`APP_CMD_PUBKEY`). A command is a small JSON document with the unit id, a sequence number higher than the last applied (kept in the flash record), the kind and its content, signed as a whole. The server only stores and hands out signed commands. The check is Monocypher's `crypto_eddsa_check` (vendored in `external/` with its licence in `external/README.md`; a few KB of flash, under 1 KB of stack). So a stolen token, or someone on the clear path, can upload junk or read logs, but cannot change a unit.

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

## Server (`server/`, Docker Compose)
Runs on any Linux host with Docker; the host is chosen at install. One folder in the repo, `server/`, with `docker-compose.yml`, the services' code and Dockerfiles, the SQL schema, the Grafana provisioning and the tools. Names, addresses and the forwarded port of the actual install stay in the private notes and out of the public export, not in this plan or the code.

| Service | Image / code | Job |
|---|---|---|
| `proxy` | Caddy | the forwarded port: only `/api/v1/*`, body size limit (70 KB), per-IP rate limit; plain HTTP (the units cannot do TLS). Grafana and the admin page only on the LAN port |
| `ingest` | Python, FastAPI + uvicorn | the protocol above; files under `/data/<uid>/<vol>/<name>`, append + `fsync` per chunk; tokens stored as hashes |
| `worker` | Python | decodes: on summary growth, `field_log.py decode` / `field_log_1s.py` on the new part; on a full file complete, the whole file; loads the database; compresses the raw file with zstd after decode; enforces retention |
| `db` | PostgreSQL + PostGIS | tables below |
| `grafana` | Grafana | provisioned data source and dashboards |

The worker copies `firmware/tools/field_log.py` and its helpers into its image at build (build context: the repo root), never a fork, so a record type added to the firmware and the tool reaches the server with the next image build. The files are the truth: `worker reindex` rebuilds the database from them.

**Tables:** `units` (uid, name, platform, token hash, last seen, firmware, settings hash), `cards` (volume serial, last unit), `files` (unit, card, name, kind, length, sha256, first and last UTC from the TIME records, state: partial / complete / decoded / compressed), `track_1hz` (file, time, `geometry(PointZ, 4326)`, fix type, satellites, HDOP, position sigmas, speed, heading, INS mode, RTK age), `events` (unit, time, kind, details as `jsonb`), `heartbeats` (unit, time, status `jsonb`, position), `commands` (unit, sequence, kind, signed blob, state, acked at), `wants` (unit, file, range). Full-rate data (10 Hz NAV, 800 Hz IMU, raw bytes) stays in the files; the dashboards link to a file and time for replay on the PC.

**Dashboards:**
- **Map:** the tracks of a day or a unit on a Geomap panel, coloured by fix type (RTK fixed / float / DGPS / single / INS only), events as markers.
- **Diagnostics per day:** position sigmas, RTK age, satellites, INS mode, dropped records, card errors, IMU health, from `track_1hz` and `events`.
- **Live:** units seen in the last minute with their heartbeat (mode, fix, upload backlog, card free space).
- **Upload backlog** per unit: bytes on the card not on the server.
- **Fetch first:** a link that adds a file and time range to `wants`, which the unit uploads before the rest at its next hello.

**Tools** (run on the PC, in `server/tools/`):
- `upload_card.py`: uploads a card read on the PC with the unit's protocol (and sets the archive bits as the unit would). The server is useful before any firmware exists, and the protocol is tested against real files.
- `opengins_admin.py`: register a unit (prints its token once), sign and queue a settings command or a firmware image (holds the private key's path, never sends the key).

## Phases
1. **Server:** the Compose stack, `ingest`, `worker`, schema, dashboards, `upload_card.py`, `opengins_admin.py` (register only). Tests on real SD files from the SD plan's bench runs.
2. **Card side:** summary file, CMD18 read, inventory and end search, archive bit, the full-card rule. Host tests for the inventory, end search and the summary decimation; bench on miniPi's Pico.
3. **Upload mode over Wi-Fi:** `upl_proto`, the `net_tcp` split (NTRIP retested), the switch and the web button, the Wi-Fi rescan rule, status and LED. Measure the upload rate and core 0's longest pass.
4. **Heartbeat** and the live dashboard.
5. **Upload while logging** (interleaved reads, the rate cap) over the W5500, then the port forward and the proxy.
6. **Remote settings** with signing.
7. **OTA:** partition table, download to card, program, try-before-you-buy.

Each phase updates `firmware/MODULES.md`, `BUILDING.md` ("Log tools": the server; "Host tests"), `TODO.md` and this plan's status line. When `server/` gets its first code, `CLAUDE.md` "Other parts of the repo" gets a line for it.

## Verification
- **Phase 1:** upload a real card with `upload_card.py`; kill it mid-file 10 times and resume; each file on the server is byte-identical (sha256) to the card's; the worker's CSVs equal `field_log.py decode` run locally; the track shows on the map. A wrong token is refused; a chunk with a bad CRC is resent.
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
