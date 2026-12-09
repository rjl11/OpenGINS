# Other geoid models: more input formats, then grids uploaded over the web page

## Context
The unit knows one geoid today: Lantmäteriet's SWEN17_RH2000, a GRAVSOFT text grid ([geoid/README.md](../geoid/README.md)). `firmware/tools/geoid_cut.py` cuts it to 100 km around the RTK base and writes `firmware/core/geoid_grid.c` (int16 millimetres from an offset, 182 × 172 points, 61 KB). `firmware/core/geoid.c` interpolates bilinearly in that one `geoid_grid_t`; `undulation_at()` in `firmware/app/main.c` falls back to the receiver's own undulation outside the grid, and `/status.json` carries `h_geoid_m` and `geoid_model`.

That fits one tractor in western Sweden. The unit is also a survey pole and a UAV and should work anywhere, where users have their own national model in another format, and a rebuild per site doesn't scale. This plan stages it:

- **Phase 1:** `geoid_cut.py` reads the common formats; the grid is still compiled in. Adds a coarse global fallback grid.
- **Phase 2:** a cut grid is uploaded through the web page into a reserved flash region, so a user needs no rebuild.

Planned 2026-12-07, no code yet. Related: [web-config-server.md](web-config-server.md) (POST handling, flash writes and the core 1 pause), [teensy41-aio-port.md](teensy41-aio-port.md) (`CORE_ROM`, the port layer), [pico-variants-and-options.md](pico-variants-and-options.md), [ntrip-client.md](ntrip-client.md) (flash budget figures).

Out of scope: any frame transformation (ITRF ↔ SWEREF 99 / ETRS89 / NAD83) in the firmware, and models that are not a regular lat/lon grid (spherical-harmonic coefficients, TIN).

## Input formats
The on-device format stays one (int16 mm, offset, south-to-north, west-to-east, node-registered). Only the cut tool learns new inputs.

| Format | Typical models | Notes for the reader |
|---|---|---|
| GRAVSOFT text (today) | SWEN17_RH2000, SWEN17_RH70, NKG models | Header `lat_s lat_n lon_w lon_e dlat dlon`; rows north to south |
| ISG 2.0 (ISG / IGeS text) | Most national models: NN2000 (Norway), FIN2005N00, DVR90 (Denmark), GCG2016 (Germany), ITALGEO | `begin_of_head` block with `lat min/max`, `lon min/max`, `delta lat/lon`, `nodata`, `coord type` (geodetic only), `data format` (grid only), `ellipsoid`, `tide system`, `ref frame`; rows north to south; DMS or decimal steps |
| PROJ `.gtx` | NOAA, older PROJ grids, EGM96 15′ | 40-byte big-endian header (lat0, lon0, dlat, dlon, rows, cols) + float32 rows south to north; lon may be 0–360; nodata −88.8888 |
| PROJ-CDN GeoTIFF (`.tif`) | GEOID18, AUSGeoid2020, NZGeoid2016, many European grids on cdn.proj.org | One float32 band; read through an optional `tifffile` (or `rasterio`) import, not a hand-written TIFF parser; pixel-is-area vs pixel-is-point from the GeoKey |
| GeographicLib `.pgm` | EGM84 / EGM96 / EGM2008 at 1′ to 30′ | 16-bit with `Offset` / `Scale` in the header comments; global, rows north to south, lon 0–360 |
| NGS `.bin`, Trimble `.ggf` | Survey software exports | Later, only if a user needs one |

For each reader: row order, lon convention (0–360 vs ±180, a cut across 0° or 180°), node- vs cell-registered, nodata value, units. The readers normalise to one grid object; cells with nodata inside a cut abort the cut unless `--fill nearest` is given, and the tool prints how many were filled.

## Frame and height system
A geoid height only gives the right height system when `h` is in the frame the model was fitted to. Today that caveat is written in `geoid.h` and `geoid/README.md` for SWEN17 alone. Every grid carries it instead:

- `name` (SWEN17_RH2000), `frame` (the ellipsoid frame `h` must be in: SWEREF 99, ETRS89, NAD83(2011), ITRF / WGS84 …), `height_system` (RH 2000, NN2000, NAVD88, EGM2008 …).
- `geoid_cut.py` takes them from the ISG header when present, else from `--frame` / `--height-system` (required for formats that don't carry them).
- `/status.json` gains `geoid_frame` and `height_system` beside `geoid_model`; the web page shows them under the height, so a user sees "RH 2000, valid with RTK from a SWEREF 99 base".

## Phase 1: build-time readers
- **`geoid_cut.py`:** split into one reader per format returning the normalised grid, then today's cut and int16 writer. `--format auto` sniffs the extension and first bytes. New cut options: `--bbox lat_s lat_n lon_w lon_e` beside `--radius-km`, and `--step N` to decimate (for EGM regions).
- **Range:** the int16-mm check stays (±32.7 m around the offset). A national model never comes near it inside 100 km; a global cut can (EGM2008 spans about −107 to +86 m). For those, a per-grid `scale_mm` (1, 2, 5 mm per count) in `geoid_grid_t`; add it only when the global grid is added.
- **Global fallback:** an optional second compiled grid, `geoid_grid_global`, an EGM2008 cut (e.g. 15′ over Europe: 141 × 241 points, about 68 KB, estimate, not yet measured) looked up after the local one. Order in `undulation_at()`: local grid → global grid → receiver. Worth it only if the receiver's own undulation is not already EGM2008 at a fine enough step; compare the UM980's and the F9P's undulation against GeographicLib's `GeoidEval` first (open question below).
- **Metadata:** `name`, `frame`, `height_system` in `geoid_grid_t`; `jw_geoid()` in `main.c` writes them.
- **Tests:** `firmware/tools/test_geoid.c` already checks every node against the source and the edges. Add a small fixture per format (a few KB, under `firmware/tools/testdata/`, generated from a public grid with a note of its source and licence, or synthetic), and a Python test that each reader returns the same values for the same synthetic grid written in every format. Check EGM96 / EGM2008 against `GeoidEval` at a handful of points.

## Phase 2: a grid uploaded over the web page
### Flash region
- The image uses about 760 KB of the 4 MB flash ([ntrip-client.md](ntrip-client.md), "Resources"); the flash records sit at sectors −2, −4 and −6 from the end (`firmware/port/pico/flash_rec.c`), and BTstack's TLV bank at −8 (`PICO_FLASH_BANK_STORAGE_OFFSET` in `firmware/CMakeLists.txt`). A geoid region below all of them, 512 KB (128 sectors), holds a 360 × 360 cut: about 200 km at SWEN17's 0.01° × 0.02° in Sweden, or a whole country at 1′ to 2′. Reserve it in the linker script so the image can't grow into it.
- `flash_rec` is the wrong tool (one record per sector). Instead a port call: `core/port/port_geoid.h` with `port_geoid_region()` (const pointer and size, readable in place), `port_geoid_erase()` and `port_geoid_write()`. The Pico maps it to XIP flash; the Teensy to its program flash (`teensy41-aio-port.md`).

### Blob format
`geoid_cut.py --blob out.ggrd` writes it, reusing the Phase 1 readers. A fixed little-endian header followed by the int16 data:

- magic `GGRD`, version, header size;
- `lat0`, `lon0`, `dlat`, `dlon` (double), `rows`, `cols`, `offset_m`, `scale_mm`;
- `name`, `frame`, `height_system` (fixed-length strings);
- payload size and CRC-32 of the payload, CRC-32 of the header.

At boot `geoid.c` checks magic, version, sizes and both CRCs, then builds a `geoid_grid_t` pointing into flash, so `geoid_height_m()` reads it in place with no copy and no heap (four flash reads per query, core 0 only). An invalid or half-written region is ignored and the compiled grid is used.

Converting ISG or GTX in the web page's own JavaScript, so no PC tool is needed, is a possible later step; noted only.

### Upload
- `WEB_POST_MAX` is 1 KB (`core/web/web.h`) and the POST handler copies the whole body, so an upload needs a streaming body call in `web.h` (a chunk callback with offset), implemented by `app/web/web.c` for lwIP and the W5500. The page sends the file with a `fetch` PUT / POST; the handler writes each 4 KB as it fills.
- **Flash writes stall core 1.** `flash_safe_execute()` pauses it with `multicore_lockout` ([web-config-server.md](web-config-server.md), "Flash write"). A 4 KB sector erase takes typically 45 ms, up to 400 ms (figures for the W25Q-class flash, estimate, not yet measured on this board), while core 1's IMU queue holds 160 ms (`IMU_QUEUE_LEN` 128 at 800 Hz in `nav_core1.c`). One erase per sector keeps the typical case inside the queue, but 128 erases in a row will overflow it sometimes. So the upload runs only when the user accepts that: the page warns that navigation pauses, the firmware refuses it while moving (speed above a threshold), and drops the filter to a clean restart after the last sector rather than run on with lost IMU samples. Measure the real erase time and queue high-water mark on the bench before deciding whether a filter restart is needed.
- Order: erase the whole region first (the header sector last written, so a cut-off upload leaves no valid header), write the payload, then the header. Read the blob back and check the CRC before reporting success.

### Runtime and page
- Lookup order: uploaded grid → compiled grid → global grid → receiver.
- The page shows the active grid's name, extent, size, frame and height system, the upload control and a delete button (erases the header sector).
- Whether the compiled SWEN17 cut stays in the default build once upload works is an open question; keeping it costs 61 KB of flash.

## Open questions
- Does the receiver's own undulation (UM980 / UM982, ZED-F9P) match EGM2008 to a few centimetres? If so, the global grid adds nothing and is dropped.
- Real sector-erase time and core 1 queue behaviour during a 128-sector upload; filter restart or not.
- Flash budget for the region on each variant once the image grows (Wi-Fi, Bluetooth, NTRIP client).
- Bilinear stays: `geoid/README.md` notes Lantmäteriet's bicubic recommendation and that bilinear adds little error next to the model's uncertainty; check the same for a coarse global grid, where bilinear on 15′ may not be enough in mountains.

## Steps
1. Phase 1 readers in `geoid_cut.py` (ISG, GTX, GeoTIFF, PGM) with their tests.
2. Frame and height-system metadata in `geoid_grid_t`, `/status.json` and the page.
3. Receiver undulation vs EGM2008 on the bench; then the global grid with `scale_mm`, or not.
4. Phase 2: the flash region and `port_geoid.h`, the blob format with its host test.
5. Streaming upload in `web.h` and the erase / write with the core 1 measurement.
6. The page's grid panel.
