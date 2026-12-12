# Firmware update over the network (OTA)

## Context

Until now a new build reached a unit only over USB (the BOOTSEL drive or `picotool`) or SWD. A unit on a tractor, a pole or a UAV is not near a PC with a cable, so a build should go over the network the web page already uses (Wi-Fi station, or the W5500 on a plain Pico 2). The RP2350's bootrom has what this needs: a partition table with an A/B pair, a FLASH_UPDATE boot into the newly written partition, and "try before you buy" (TBYB), which runs a new image once under a watchdog and keeps it only if it confirms itself ([docs/datasheets/RP-008373-DS-3-rp2350-datasheet.pdf](../docs/datasheets/RP-008373-DS-3-rp2350-datasheet.pdf), sections 5.1.7 "A/B versions", 5.1.16 "Flash update boot and version downgrade", 5.1.17 "Try before you buy", 5.4.8.4 `explicit_buy`). Raspberry Pi's `pico-examples/pico_w/wifi/ota_update` (a raw TCP server on port 4242 with a Python sender) is the pattern; this plan differs in the transport (HTTP on the existing web server), in when the image is bought, and in the flash writes (paced, core 1 locked out, verified).

The wider remote plan ([remote-log-upload.md](remote-log-upload.md), "OTA") wants an update pulled from a home server with a signed image. This is the local half it builds on: the layout, the write path and the boot cycle. Signing is not done here ([web-config-server.md](web-config-server.md), "Security").

Code written 2026-12-12, built for `pico2_w` and `pico2` (RAM path clean). Run on flow's Pico 2 W the same day (`94848c2`): table install, one network update and a reboot ("Bench results"); the rest of "Verification" is still open.

## Flash layout

`firmware/link/partition_table.json`, 4 MB flash, built into `firmware/build/partition_table.uf2` by `picotool partition create`:

| Range | What |
|---|---|
| `0x000000`–`0x001fff` | partition table (slot 0, and slot 1 unused) |
| `0x002000`–`0x1f8fff` | partition 0, A: 2012 KB, family `rp2350-arm-s` |
| `0x1f9000`–`0x3effff` | partition 1, B (linked to A): 2012 KB |
| `0x3f0000`–`0x3f7fff` | unpartitioned, free (32 KB, room for more records) |
| `0x3f8000`–`0x3f9fff` | BTstack's TLV bank (`PICO_FLASH_BANK_STORAGE_OFFSET`, -8) |
| `0x3fa000`–`0x3fffff` | flash records: pole mount -6, IMU calibration -4, settings -2 (`port/pico/flash_rec.c`) |

The image is about 1000 KB today (`binary end` 0x100f8b70 on the pole `pico2_w` build, 2026-12-12), half a partition. The records keep their offsets, so a unit moved to this layout keeps its settings and calibration. The 512 KB geoid region of [geoid-formats.md](geoid-formats.md) does not fit beside two 2012 KB partitions; when it comes, the partitions shrink (to about 1.75 MB each) in a new table.

The running partition is mapped at `0x10000000` by the bootrom's address translation (QMI `ATRANS`), and the rest of the flash is not reachable there. So everything that reads flash outside its own image goes through the untranslated alias `XIP_NOCACHE_NOALLOC_NOTRANSLATE_BASE` (`0x1c000000`): the flash records (`flash_rec.c`, changed for this) and BTstack's bank (the SDK does it already). Writes use storage offsets anyway. With that, an `OTA=off` image also runs from a partition.

## Build

`-DOTA=on` (the default whenever the web server is built; `WEB_MODE=off` builds `OTA=off`) adds `app/ota.c`, `PICO_CRT0_IMAGE_TYPE_TBYB=1` (the IMAGE_DEF is flagged TBYB), `pico_hash_binary()` (a SHA-256 of the image in its block loop, so the bootrom refuses a damaged copy) and the `partition_table.uf2` target. `picotool info -a app.uf2` shows `tbyb: not bought` and `hash: verified`.

A TBYB image starts only through a FLASH_UPDATE boot (the BOOTSEL drive, `picotool load -x`, or this update), never after a plain reset into it (datasheet, BOOT_DIAGNOSTIC `IMAGE_CONDITION_FAILURE`). So an SWD write of an `OTA=on` image does not boot: SWD flashing needs an `OTA=off` build (BUILDING.md).

## Update cycle

1. **Upload.** `POST /update` with the UF2 as the raw body (`Content-Type: application/octet-stream`), from `firmware/tools/ota_upload.py` or the "Firmware update" card on the config page. Refused with a 400 (reason in `/status.json`, `ota.why` / `ota.error`) over the open access point (as the config actions, `config_web.c`), without the partition table, while this image is still on trial, during another update, or when the size is not a whole number of UF2 blocks or exceeds the partition.
2. **Write** (`ota_poll()`, main loop). httpd runs with `LWIP_HTTPD_POST_MANUAL_WND`: the body goes into a 12 KB ring from lwIP's context, and the TCP window opens only as the main loop takes it (`httpd_post_data_recved()`), so the sender is paced by the flash. UF2 blocks are checked (magics, family `rp2350-arm-s`, in order, inside the partition; picotool's RP2350-E10 absolute block is skipped) and assembled into 4 KB sectors; each sector is erased, programmed and compared under `flash_safe_execute()` (core 1 locked out, core 0's interrupts off for its about 50 ms; one sector per loop pass). The first sector must hold an IMAGE_DEF for an Arm RP2350 executable flagged TBYB, or nothing is written: a build without the update (or another project's) can't be installed by mistake and leave the unit without it. Sectors skipped by the UF2 are erased.
3. **Reply.** The last window update makes httpd call `httpd_post_finished()`, after the last sector is written, so the reply is the result: `{"ok":true,"written_kb":…,"partition":"B","rebooting":true}` or `{"ok":false,"error":…}`. A failure mid-way drains the rest of the body (no flash writes) so the error reaches the sender.
4. **Reboot** 1 s later: `rom_reboot(FLASH_UPDATE, …, XIP_BASE + partition start)`. The bootrom checks the hash and launches the new image under its 16.7 s TBYB watchdog. A bad image is not launched; the old one boots and reports "update in partition B rejected by the bootrom" (`ota.last`).
5. **Buy.** Once the main loop has run 4 s (`BUY_AFTER_US`), `rom_explicit_buy()` clears the TBYB flag, the watchdog is stopped, and the first sector of the previous image's partition is erased, so the next boot picks the new one whatever the two images' versions (the bootrom erases it itself only for a downgrade). A new image that faults, hangs or resets before that boots the previous image on the next start, which is still bought.

The same buy runs after any TBYB boot: also for an image copied to the BOOTSEL drive, with or without the partition table, which otherwise would not boot again after its first reset.

## Status

`/status.json` `ota`: `partition` (A, B or `-` without the table), `trial` (not yet bought), `ready`, `why` (why an update would be refused), `state` (`idle`, `receiving`, `failed`, `rebooting`), during a transfer `rx` / `len` / `written_kb`, `error`, and `last` (how the update before this boot went). The USB log prints `[ota]` lines at boot, at each step and at the buy.

## Costs and risks

- **SRAM:** 16 KB of `.bss` (the 12 KB ring and one 4 KB sector buffer, which is also the bootrom's workarea for the buy and the table lookups).
- **During an update** each sector stops core 1 and core 0's interrupts for about 50 ms (estimate from the flash's typical 4 KB erase time, not yet measured), about 250 times for a 1 MB image. The UART DMA rings hold 146 ms of IMU data, so nothing should be lost, but the filter's output stalls; don't update a unit in use.
- **Time:** about 1 MB at the erase-bound rate, roughly 15–25 s (estimate, not yet measured).
- **Security:** any client on the station network can install firmware, as it can change the configuration. The image check above stops accidents, not attacks; a signed image (`pico_sign_binary()` with secure boot in OTP, or a signature checked by the firmware before the reboot) is the remote plan's step.
- **No rollback after the buy:** the previous image is erased once the new one is bought. Going back is another update with the old UF2.

## Moving a unit to the partition table

Once, over USB: hold BOOTSEL, `picotool load firmware/build/partition_table.uf2`, `picotool reboot -u` (back into BOOTSEL with the table loaded), then `picotool load -x firmware/build/app.uf2` (or copy both UF2s to the drive in turn). The records at the end of the flash are outside the table and survive. To leave the layout: `picotool erase` the first sector, or write an `OTA=off` ELF over SWD (it overwrites the table).

## Bench results (2026-12-12)

flow's Pico 2 W (pole build, `pico2_w`, `94848c2` built on flow, TM210 and UM982 wired, Wi-Fi station on MyWiFi at 192.0.2.52):

- **Before:** the whole 4 MB flash saved with `picotool save -a` to `~/pico_backup/flash_before_ota.bin` on flow (the old non-partitioned layout, settings and calibration included).
- **Table and first install** over USB from flow (`picotool reboot -f -u`, `load partition_table.uf2`, `reboot -u`, `load -x app.uf2`): `picotool partition info` shows A `0x2000`–`0x1f9000` and B `0x1f9000`–`0x3f0000`. The app went into B. 36 s after boot `/status.json` had `ota` = partition B, `trial` false (bought), `ready` true, `last` "updated into partition B".
- **Network update** with `ota_upload.py` run on flow (over its `eth0`, the Pico on Wi-Fi), the same build: 1994 KB of UF2, 1000 KB written into A in 12.2 s (about 82 KB/s, faster than the 15–25 s estimated). The unit came back on A at 6 s uptime, not on trial, `last` "updated into partition A"; the tool exited 0.
- **Plain reboot** (config page action, `watchdog_reboot`): back on A, so the erase of B's first sector after the buy holds the choice with two equal-version images.
- **After it:** INSLIB mode FULL, TM210 802 Hz with 0 CRC errors and 0 gaps, UM982 20 Hz with 0 CRC errors.
- **Not checked yet:** that the settings and IMU calibration records were kept (they are outside the table, but values weren't compared before and after); the IMU ring, nav queue and core 1 figures during the write (the 12 s of the transfer weren't watched); steps 3–6 below.

## Verification (when implementing)

1. Bench Pico 2 W: install the table and an `OTA=on` image over USB; `ota.partition` A or B (the bootrom puts the first download into an empty pair in B), `trial` false after 4 s, settings and IMU calibration still there.
2. `ota_upload.py` with a rebuilt image: time and rate, `ota.partition` A after, `last` "updated into partition A"; again back to B. During the upload: IMU ring overflow counters, nav queue drops, `idle_min` and core 1's load.
3. Interrupt the upload (Ctrl-C at half): `ota.error` names it, the unit keeps running, the next upload works.
4. A UF2 of an `OTA=off` build: refused at the first sector, nothing written.
5. A TBYB image that hangs in `main()` before the loop: falls back after 16.7 s, `reset` "watchdog timeout", partition unchanged.
6. A plain Pico 2 over the W5500 (lwIP on MACRAW); a `WEB_MODE=switch` unit with the switch off still buys.
