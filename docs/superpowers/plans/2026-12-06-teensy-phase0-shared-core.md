# Phase 0: Shared Core — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Split the Pico firmware into a platform-free core (`firmware/core/`) and a Pico port layer (`firmware/port/pico/`). The Pico firmware must behave exactly as before, so that a Teensy build can later use the same core.

**Architecture:**
- The core is plain C11 with no Pico SDK, lwIP, TinyUSB or CYW43 includes.
- The core reaches the hardware only through a few port headers in `firmware/core/port/`. Each platform provides the inline parts in its own `port_impl.h`, plus `uart_dma.h` and a `flash_rec.c`.
- `nav_core1.c` keeps the core 1 loop and its queues. The filter logic moves to `firmware/core/nav_filter.c`.
- Logic that both platforms need moves out of `main.c` into core modules, which take their inputs as arguments instead of reading `main.c`'s globals.

**Tech Stack:** C11, Pico SDK 2.3.1, CMake + Ninja, host tests with gcc, INSLIB (`external/INSLIB`).

**Spec:** `plans/teensy41-aio-port.md`, sections "Code layout" (in this repo), "Phase 0", "Memory placement".

## Global Constraints

- **No behaviour change on the Pico.** Same status lines, same `/status.json` keys and values, same flash records, same CPU load within ±1 %, same `update_us` (Phase 0, "Done when").
- **Builds and checks:**
  - Both boards build: `pico2_w` (`firmware/build`) and `pico2` (`firmware/build-pico2`). The six CI configurations in `.github/workflows/build.yml` build too.
  - `python firmware/tools/check_ram_path.py firmware/build/app.dis` reports nothing.
  - Every host test passes.
- **Nothing under `firmware/core/` includes** `pico/*`, `hardware/*`, `lwip/*`, `tusb.h` or `cyw43*`. Task 1's script checks this.
- **Pins:** no GPIO number outside `firmware/app/board_pins.h`.
- **Flash records stay where they are:** settings at `PICO_FLASH_SIZE_BYTES - 2 * FLASH_SECTOR_SIZE`, the IMU calibration at `- 4 *`, the pole mount at `- 6 *`, BTstack's TLV at `- 8 *` (untouched). Records written by today's firmware load unchanged.
- **Commits and landing:**
  - One commit per task, in the worktree, ending with the attribution line.
  - Use `git mv` for moves, in commits of their own with no content changes, so history follows.
  - Land as the repo does: rebase on `main`, then `git -C <main checkout> merge --ff-only <commit>`.
- **Build on the Windows PC.** Reload `Path`, `PICO_SDK_PATH`, `picotool_DIR` and `pioasm_DIR` from the User environment first. Then:
  `cmake -S firmware -B firmware/build -G Ninja && ninja -C firmware/build`
  `cmake -S firmware -B firmware/build-pico2 -G Ninja -DPICO_BOARD=pico2 && ninja -C firmware/build-pico2`
- **The design doc says `CORE_HOT`; this plan uses `CORE_COLD`** (decided here). The Pico already puts its hot path in SRAM by whole files through `firmware/link/default_text_excludes.incl`, and the Teensy puts all code in RAM by default. So the attribute that's needed marks code that may stay in flash. It's empty on the Pico and `FLASHMEM` on the Teensy. Task 10 updates the design doc.

## Review Focus

1. **Flash records written by today's firmware must still load after the update.** If the record-to-sector map shifted, settings and calibration would silently reset. Task 4 pins the offsets with `_Static_assert`s, and Task 11 boots a Pico that holds old records.
2. **The filter must stay in SRAM.** If the new `nav_filter.c` isn't added to the linker excludes, the filter runs from flash and stalls during saves. Task 7 adds it, and `check_ram_path.py` must report nothing.
3. **PPS on both receivers after the two copies are merged.** One interrupt handler per pin: both the UM98x and the F9P must still get PPS times, with no second shared-IRQ slot used. Task 2 has a host test of `port_pps_read()` semantics; Task 11 checks `pps_edges` on the bench.
4. **The moved `main.c` logic must read its inputs at the same moments as before.** For example, `best_position()` reads the live settings but the boot settings' platform. A mixed-up argument gives a different ground point. Task 8's host tests pin both.
5. **Every path that names a moved file must be updated:** CI host tests, `inslib_replay.sh`, `BUILDING.md`, the linker excludes and `firmware/CLAUDE.md`. Task 1's script becomes the one list of host tests, which CI then calls.

---

### Task 1: Baseline and one host-test script

**Files:**
- Create: `firmware/tools/run_host_tests.sh`
- Modify: `.github/workflows/build.yml` (the host test step), `BUILDING.md` ("Host tests")

**Interfaces:**
- Produces: `firmware/tools/run_host_tests.sh`, run from the repo root. It builds and runs every host test listed in `BUILDING.md` today, exits non-zero on the first failure, and finally runs the core include lint: `grep -rlE '#include *"(pico|hardware|lwip|cyw43)/|#include *"tusb' firmware/core` must print nothing. The lint passes while `firmware/core/` doesn't exist yet.

- [ ] **Step 1:** `git submodule update --init --recursive` in the worktree.
- [ ] **Step 2:** Build both boards (Global Constraints). Record `app.elf`'s section sizes and the full output of `check_ram_path.py` in `temp/phase0_baseline.txt` (`arm-none-eabi-size firmware/build/app.elf firmware/build-pico2/app.elf`). Also record `ninja -C firmware/build -t commands | grep -c "\.c\.obj"` as the count of compiled C files.
- [ ] **Step 3:** Write `run_host_tests.sh` with the 23 commands from `BUILDING.md`, "Host tests" (plus `test_geoid` with its `geoid/SWEN17_RH2000.txt` argument). Use `set -e` and `CC="gcc -O2 -Wall -Wextra"`. Output goes to `temp/`.
- [ ] **Step 4:** Run `sh firmware/tools/run_host_tests.sh`. Expected: every test prints its pass line and the script exits 0.
- [ ] **Step 5:** Point `build.yml`'s host test step and `BUILDING.md` at the script, keeping the per-test lines in `BUILDING.md` as a reference comment.
- [ ] **Step 6:** Commit: `tools: one script for the host tests (Phase 0 baseline)`.

### Task 2: Port layer for time, interrupts and PPS

**Files:**
- Create:
  - `firmware/core/port/port.h`: includes `port_impl.h` and documents the contract below.
  - `firmware/core/port/port_pps.h`
  - `firmware/port/pico/port_impl.h`
  - `firmware/port/pico/port_pps.c`: the PPS interrupt, moved from `um980.c` lines 90–121 and deleted from `ublox_f9p.c` lines 45–80.
  - `firmware/core/port/port_pps_common.c`: the edge counter shared by every platform.
  - `firmware/tools/host/port_impl.h`: the host version for tests.
  - `firmware/tools/host/uart_dma.h`: a host `uart_dma_t` with the same fields and accessors, so headers that include `uart_dma.h` (`tm210.h`, `um980.h`, `ublox_f9p.h`) compile in host tests.
  - `firmware/tools/test_port_pps.c`
- Modify:
  - `firmware/drivers/uart_dma/uart_dma.h`: add two accessors.
  - `firmware/drivers/tm210/tm210.c`, `firmware/drivers/um980/um980.c`, `um980_cfg.c`, `um980.h`, `firmware/drivers/ublox_f9p/ublox_f9p.c`, `ublox_f9p.h`, `firmware/app/gnss_rx.c`: drop the SDK calls.
  - `firmware/CMakeLists.txt` and the three drivers' `CMakeLists.txt`: add the include dirs `core/port` and `port/pico`, and add `port/pico/port_pps.c` to `app`.

**Interfaces:**
- Produces (in each `port_impl.h`):
  - `static inline uint64_t port_time_us(void)`: Pico `time_us_64()`; host returns `extern uint64_t host_time_us`.
  - `typedef uint32_t port_irq_t; static inline port_irq_t port_irq_save(void); static inline void port_irq_restore(port_irq_t s)`: Pico `save_and_disable_interrupts()` / `restore_interrupts()`; host no-ops.
  - `#define CORE_ROM`, `#define CORE_COLD`: empty on the Pico and the host.
  - `#define CORE_NOINIT(name)`: Pico `__uninitialized_ram(name)`; host `name`.
- Produces (`port_pps.h`):
  - `bool port_pps_init(int pin)`: false for `pin < 0`. Configures rising-edge capture with a pull-down, as `um980.c` does today.
  - `uint32_t port_pps_read(uint64_t *t_us)`: same semantics as today's `um980_pps_read()`. It returns the edge count and writes the last edge time, both read under `port_irq_save()`.
  - `void port_pps_edge(uint64_t t_us)`: called by the platform's interrupt. It is public so the host test can inject edges.
- Produces (`uart_dma.h`, required of every platform's `uart_dma.h`):
  - `static inline bool uart_dma_rx_empty(const uart_dma_t *u)`: `rx_rd == rx_wr`.
  - `static inline uint64_t uart_dma_rx_time(const uart_dma_t *u)`: `rx_snap_us`.
  - The drivers no longer read `uart_dma_t` fields.
- Changes:
  - `um980_config_t.pps_pin` and `f9p_config_t.pps_pin` are removed.
  - Both configs take `uint32_t (*pps_read)(uint64_t *t_us)`. `um980_config_t` gains it; `f9p_config_t` already has it.
  - `gnss_rx_init()` calls `port_pps_init(cfg->pps_pin)` once and passes `port_pps_read`, or NULL when the pin is -1, to both drivers.
  - `um980_pps_read()` is removed.

- [ ] **Step 1: Write the failing test** `firmware/tools/test_port_pps.c`:
  - after `port_pps_edge(1000)` and `port_pps_edge(2001000)`, `port_pps_read(&t)` returns 2 with `t == 2001000`;
  - before any edge it returns 0 and leaves `t` untouched.

  Build line: `$CC -I firmware/core/port -I firmware/tools/host firmware/tools/test_port_pps.c firmware/core/port/port_pps_common.c`, where `port_pps_common.c` holds `port_pps_edge` / `port_pps_read`, and `port/pico/port_pps.c` holds only the GPIO interrupt that calls `port_pps_edge(time_us_64())`.
- [ ] **Step 2:** Run it. Expected: it fails to compile (no `port_pps.h`).
- [ ] **Step 3:** Write `port.h`, `port_pps.h`, `port_pps_common.c`, both `port_impl.h` and `port/pico/port_pps.c`.
- [ ] **Step 4:** Run the test. Expected: PASS.
- [ ] **Step 5:** Switch the drivers:
  - `time_us_64()` becomes `port_time_us()`;
  - `save_and_disable_interrupts` / `restore_interrupts` becomes `port_irq_save` / `port_irq_restore`;
  - the field reads become the two accessors;
  - the PPS goes through the config callback.

  Then `grep -nE '#include "(pico|hardware)/' firmware/drivers/tm210/*.c firmware/drivers/um980/*.c firmware/drivers/ublox_f9p/*.c firmware/app/gnss_rx.c` must print nothing.
- [ ] **Step 6:** Add `test_port_pps` to `run_host_tests.sh`. Build both boards; `check_ram_path.py` must report nothing.
- [ ] **Step 7:** Commit: `port: time, interrupt lock and PPS behind core/port; one PPS handler for both receivers`.

### Task 3: Extract the UM98x binary parser and the EasyProfile codec

**Files:**
- Create:
  - `firmware/drivers/um980/um980_bin.c` / `.h`: framing, CRC-32 and the BESTNAVB / STADOPB / UNIHEADINGB decoders now in `um980.c`.
  - `firmware/drivers/tm210/tm210_ep.c` / `.h`: framing, CRC-16 and the raw / status / Setting decode now in `tm210.c`.
  - `firmware/tools/test_um980_bin.c`, `firmware/tools/test_tm210_ep.c`
- Modify: `um980.c`, `tm210.c` (call the extracted functions), the drivers' `CMakeLists.txt`.

**Interfaces:**
- Produces: the extracted functions keep their current static names, made public with a `um980_bin_` / `tm210_ep_` prefix. The parser state structs move to the new headers. Neither new `.c` includes anything but the C library and its own header.
  - `uint32_t um980_bin_crc32(const uint8_t *p, size_t n)`
  - `uint16_t tm210_ep_crc16(const uint8_t *p, size_t n)`
  - the decoders' current signatures, renamed only.

- [ ] **Step 1: Write the failing tests:**
  - `test_um980_bin.c`: `um980_bin_crc32("123456789", 9) == 0xCBF43926`. A BESTNAVB frame built in the test (header + body + CRC from `um980_bin_crc32`) decodes to the lat / lon / height / sigmas written into it. Corrupting one body byte is rejected.
  - `test_tm210_ep.c`: `tm210_ep_crc16("123456789", 9) == 0x4B37`. The raw-packet bytes in `pi/flow/tests/test_tm171.cpp` (copy the array) decode to the same gyro / accelerometer values that test asserts. A wrong CRC is rejected.
- [ ] **Step 2:** Run both. Expected: they fail to compile.
- [ ] **Step 3:** Move the code: cut from `um980.c` / `tm210.c`, paste into the new files, and rename the moved statics.
- [ ] **Step 4:** Run both tests. Expected: PASS. Add them to `run_host_tests.sh`.
- [ ] **Step 5:** Build both boards. Commit: `drivers: UM98x binary parser and EasyProfile codec in files of their own, host-tested`.

### Task 4: Flash records by id

**Files:**
- Move: `firmware/app/flash_rec.h` to `firmware/core/port/flash_rec.h`, and `firmware/app/flash_rec.c` to `firmware/port/pico/flash_rec.c` (`git mv`, own commit).
- Create: `firmware/tools/host/flash_rec_host.c`, a RAM-backed fake for host tests.
- Modify: `firmware/app/settings.c:16,46`, `firmware/app/imu_calib.c:25,527`, `firmware/app/pole_mount.c:17,100`, `firmware/CMakeLists.txt`.

**Interfaces:**
- Produces (`flash_rec.h`):
  - `typedef enum { FLASH_REC_SETTINGS, FLASH_REC_IMUCAL, FLASH_REC_POLE_MOUNT } flash_rec_id_t;`
  - `void flash_rec_init(flash_rec_t *r, flash_rec_id_t id, uint32_t magic, uint16_t version, uint16_t size);`
  - every other `flash_rec_*` declaration unchanged.
  - `flash_rec_t` becomes `{ flash_rec_id_t id; uint32_t magic; uint16_t version, size; uint32_t seq; uint32_t plat[2]; }`, where `plat` is platform data: the two sector offsets on the Pico.
- The Pico's `flash_rec.c` maps the id to the first sector with the exact expressions from the three callers today. Pin them:
  `_Static_assert(SECTOR_OF(FLASH_REC_SETTINGS) == PICO_FLASH_SIZE_BYTES - 2u * FLASH_SECTOR_SIZE, "")`, and likewise `-4` for IMUCAL and `-6` for POLE_MOUNT.
- The host fake keeps up to 3 records in RAM: `load` returns false until a `save`, and `save` returns 0.

- [ ] **Step 1:** `git mv` both files and fix the include paths only. Build. Commit: `flash_rec: move into core/port and port/pico`.
- [ ] **Step 2:** Change the API to ids and update the three callers. Remove `hardware/flash.h` and `pico/time.h` from `settings.c`, `imu_calib.c` and `pole_mount.c`, and turn their `time_us_64()` calls (`imu_calib.c:1594,1603,1884`) into `port_time_us()`.
- [ ] **Step 3:** Write the host fake. Add `firmware/tools/test_settings.c`: `settings_load()` with an empty fake gives the defaults (`settings_platform()` equals `APP_PLATFORM` defaulted, `settings_ant_height()` equals `APP_ANT_HEIGHT_M`). After `settings_save()` and a reload, a changed `ant_height_m` survives.
- [ ] **Step 4:** Run `run_host_tests.sh` with the new test added. Expected: PASS. Build both boards: the static asserts hold.
- [ ] **Step 5:** Commit: `flash_rec: records by id, sector map pinned by static asserts; settings host test`.

### Task 5: Filter types and API out of `nav_core1.h`

**Files:**
- Create:
  - `firmware/app/nav_types.h`: `nav_antenna_t`, `nav_imu_t`, `nav_gnss_t`, `nav_baro_t`, the `NAV_SPEED_*` enum, `nav_speed_t`, `nav_att_source_t`, `nav_output_t`, `nav_params_t`, `nav_drops_t`.
  - `firmware/app/nav_api.h`: every function `nav_core1.h` declares except `nav_start()` and `nav_stack_used()`.
  - `firmware/app/cpu_load_result.h`: `cpu_load_result_t`, moved out of `cpu_load.h`.
- Modify: `nav_core1.h` (includes the two new headers and keeps `nav_start` / `nav_stack_used`), `cpu_load.h` (includes `cpu_load_result.h`). Also `imu_calib.c`, `field_io.h`, `usb_log.h`, `main.c` and the other users: include `nav_api.h` where they don't need `nav_start`.

**Interfaces:**
- Produces: the type and function names are unchanged. Only their headers change.

- [ ] **Step 1:** Make the split. `nav_types.h` and `nav_api.h` include only the C library, `pole_aid.h` and `cpu_load_result.h`.
- [ ] **Step 2:** `gcc -fsyntax-only -I firmware/app firmware/app/nav_api.h` (host). Expected: no errors, which proves the headers are SDK-free.
- [ ] **Step 3:** Build both boards and run `run_host_tests.sh`. Commit: `nav: types and the push/get API in headers of their own`.

### Task 6: Move the platform-free code into `firmware/core/`

**Files:**
- Move with `git mv`, in one commit with no content changes:
  - from `firmware/app/` to `firmware/core/`:
    - `aog_pgn`, `app_config.h`, `clock_sync`, `cpu_load_result.h`, `flow_nav`, `front_imu`, `front_link`, `geoid`, `geoid_grid.c`, `gnss_rx`, `ground_point`;
    - `imu_calib` and all its `imu_calib_*`;
    - `lidar_range`, `nav_api.h`, `nav_types.h`, `nmea_fmt.h`, `nmea_out`, `paogi`, `pole_aid`, `pole_mount`, `pole_mount_fit`, `rtcm_frame`, `rtcm_src`, `settings`, `speed_ppm`;
  - from `firmware/drivers/{tm210,um980,ublox_f9p}/*.{c,h}` to `firmware/core/drivers/{tm210,um980,ublox_f9p}/`. Their `CMakeLists.txt` are deleted, and their sources compile into `app`.
- Create: `firmware/core/flow_io_types.h`, with the `flow_event_t`, `flow_frame_t`, `flow_io_stats_t` and `flow_io_config_t` types from `firmware/drivers/flow_io/flow_io.h`. `flow_io.h` includes it, and `flow_nav.h` includes it instead of `flow_io.h`.
- Modify:
  - `firmware/CMakeLists.txt`: source paths; include dirs `core`, `core/drivers/*`, `core/port`, `port/pico`.
  - `run_host_tests.sh`, `firmware/tools/inslib_replay.sh` (`-I firmware/core`), and `geoid_grid.c` (`CORE_ROM` on the grid table).

**Interfaces:**
- Produces: the same names. `firmware/app/` keeps `main.c`, `nav_core1.*`, `cpu_load.h`, `board_pins.h`, `fw_version.h`, `die_temp`, `reset_reason`, `radio`, `eth*`, `field_io`, `usb_log`, `lwipopts.h`, `bt/` and `web/`.

- [ ] **Step 1:** Do the `git mv`s. Commit: `core: move the platform-free modules and the receiver/IMU drivers (no content change)`.
- [ ] **Step 2:** Fix the include paths, CMake, scripts and `flow_io_types.h`. Add `CORE_ROM` to the geoid grid.
- [ ] **Step 3:** Run `run_host_tests.sh`. Expected: every test passes, and the lint prints nothing for `firmware/core/`. If the lint hits something, it is a real dependency: move it behind the port layer in this task, don't silence it.
- [ ] **Step 4:** Build both boards. The compiled C file count equals the baseline, minus the deleted driver libraries' duplicates, plus `port_pps*.c`. `check_ram_path.py` reports nothing (`pole_aid.c.o` still matches its exclude pattern from its new path).
- [ ] **Step 5:** Commit: `core: build from firmware/core, flow_io types shared, geoid grid CORE_ROM`.

### Task 7: The filter logic into `core/nav_filter.c`

**Files:**
- Create: `firmware/core/nav_filter.c` / `.h`, `firmware/tools/test_nav_filter.c`
- Modify: `firmware/app/nav_core1.c` (keeps the queues, the lock, the core 1 loop, the log sink, `cpu_load` and the flash lockout), `firmware/link/default_text_excludes.incl` (add `*nav_filter.c.o*`), `run_host_tests.sh`.

**Interfaces:**
- Produces (`nav_filter.h`):
  ```c
  typedef struct {
      bool (*pop_gnss)(nav_gnss_t *g);
      bool (*pop_baro)(nav_baro_t *b);
      bool (*pop_speed)(nav_speed_t *s);
      void (*pole_episode)(const pole_episode_t *ep);
  } nav_filter_io_t;
  void nav_filter_start(nav_antenna_t mode, const nav_params_t *p, uint64_t now, const nav_filter_io_t *io);
  void nav_filter_set(nav_antenna_t mode, const nav_params_t *p, uint64_t now);
  void nav_filter_imu(const nav_imu_t *imu);
  bool nav_filter_idle(uint64_t now);
  void nav_filter_output(uint64_t now, nav_output_t *o);
  ```
  - `nav_filter_set()` applies the restart and live-apply rules of `nav_core1.c:575-604` unchanged.
  - `nav_filter_imu()` is the body of the `queue_try_remove(&s_imu_q, …)` branch (lines 610–637).
  - `nav_filter_idle()` is the stall branch (lines 638–651); it returns true when it ran an epoch.
  - `nav_filter_output()` is `publish()` without the locked copy and without `load`.
  - `filter_init`, `attach_*`, `pole_step`, `settle_check`, `ins_pos_stddev` and the rotation helpers move as statics. `init.time` comes from `now`.
- Consumes: `nav_types.h`, INSLIB `nav_suite.h`, `pole_aid.h`.

- [ ] **Step 1: Write the failing test** `test_nav_filter.c`. It builds with INSLIB's sources as in `inslib_replay.sh`, plus `nav_filter.c` and `pole_aid.c`.
  - Start in `NAV_ANT_SINGLE` with tractor-like params (`course_yaw = true`, `use_mag = false`, `use_baro = false`, the TM210 PSDs from `app_config.h`).
  - Feed 120 s of static samples at 800 Hz (`acc = {0, 0, -9.80665}` in FRD with gravity as specific force, `gyr = 0`). Feed a GNSS epoch every 50 ms at lat 59.0°, lon 18.0°, h 50 m, with 0.02 m / 0.05 m sigmas and zero velocity.
  - `nav_filter_output()` after the last sample:
    - `pos_valid` is true;
    - `fabs(llh[0]*R - 59°·R) < 0.10 m` and likewise for lon;
    - `fabs(llh[2] - 50) < 0.2`;
    - `n_gnss > 2000`.
  - Then 0.3 s with no IMU while calling `nav_filter_idle()` every 10 ms: `n_stall_epochs >= 1`, and `mode` becomes NONE (0) within that time (INSLIB's 0.2 s timeout).
- [ ] **Step 2:** Run it. Expected: it fails to compile.
- [ ] **Step 3:** Cut the logic from `nav_core1.c` into `nav_filter.c` as specified. `core1_main()` keeps its loop and calls the five functions:
  - `nav_filter_set` when `s_mode` or `s_params_seq` changed, with `s_p` copied under `s_out_lock` as now;
  - `nav_filter_imu` for each popped sample;
  - `nav_filter_idle` when the queue is empty;
  - `nav_filter_output` into `s_work`, then the locked copy at each 100 ms tick.
  The io callbacks are `queue_try_remove` wrappers on the three queues, and `queue_try_add` on `s_pole_q`.
- [ ] **Step 4:** Run the test. Expected: PASS. Add it to `run_host_tests.sh`.
- [ ] **Step 5:** Add `*nav_filter.c.o*` to the `EXCLUDE_FILE` list and to the file's comment. Build both boards. `check_ram_path.py` must report nothing, and `arm-none-eabi-size` shows `.text` within ±1 KB of the baseline.
- [ ] **Step 6:** Commit: `nav: filter logic in core/nav_filter.c; core 1 keeps its loop and queues; host test of the filter`.

### Task 8: Shared logic out of `main.c`

**Files:**
- Create:
  - `firmware/core/ins_glue.c` / `.h`
  - `firmware/core/imu_source.c` / `.h`
  - `firmware/core/position.c` / `.h`
  - `firmware/core/nav_params.c` / `.h`
  - `firmware/tools/test_ins_glue.c`, `test_imu_source.c`, `test_position.c`
- Modify: `firmware/app/main.c` (its helpers become calls), `firmware/CMakeLists.txt`, `run_host_tests.sh`.

**Interfaces:**
- Produces (`ins_glue.h`); each takes its former globals as arguments:
  - `void glue_sd_floor(uint32_t pos_type, float *hor_m, float *ver_m);`: `fix_sd_floor`, `main.c:474`.
  - `const char *glue_fix_name(uint32_t pos_type);`: `fix_name`, `main.c:616`.
  - `float glue_median(const float *v, unsigned n);`: `main.c:551`.
  - `void glue_gnss(const um980_nav_t *n);`: `forward_gnss`, `main.c:501`.
  - `void glue_heading(const um980_heading_t *h, const settings_t *s);`: `forward_heading`, `main.c:572`. Its baseline window becomes statics in `ins_glue.c`.
  - `void glue_imu_to_nav(const tm210_sample_t *is, const tm210_stats_t *st, nav_imu_t *out);`: the copy plus `imu_calib_correct()`, `main.c:2911-2923`. `imu_calib_push()` and the taps stay in `main.c`'s loop in the same order.
- Produces (`imu_source.h`):
  ```c
  typedef enum { IMU_SRC_ROOF = 0, IMU_SRC_FRONT } imu_src_t;
  typedef struct { imu_src_t src; uint64_t roof_live_since, roof_lost_since; uint32_t switches; } imu_source_t;
  bool imu_source_step(imu_source_t *s, uint64_t now, bool roof_live, bool front_live, bool backup_on);
  ```
  - Returns true when `src` changed. The rules are `main.c:2522-2558` exactly, with `FRONT_IMU_BOOT_WAIT_US` moved to `app_config.h` as `APP_FRONT_IMU_BOOT_WAIT_US`.
  - `main.c` keeps computing `roof_live` / `front_live`, and on a change rebuilds the params and prints.
- Produces (`position.h`):
  - `best_pos_t`, moved from `main.c`.
  - `typedef struct { const settings_t *settings; int boot_platform; const um980_nav_t *last_nav; lidar_range_t *lidar; bool lidar_ok; front_imu_t *fimu; } position_in_t;`
  - `void position_best(const position_in_t *in, const nav_output_t *o, uint64_t now, best_pos_t *b);`: `best_position`, `main.c:819`.
  - `in->settings` is the live settings (`s_settings`); `in->boot_platform` is `settings_platform(&s_boot_settings)`.
- Produces (`nav_params.h`):
  - `void nav_params_build(nav_params_t *p, const settings_t *s, int boot_platform, imu_src_t src);`: `nav_params_from_settings`, `main.c:353`. The calibration is read through `imu_calib`'s API as now.

- [ ] **Step 1: Write the failing tests:**
  - `test_ins_glue.c`:
    - `glue_sd_floor` returns `APP_GNSS_FLOOR_*` for each fix type `main.c:474-499` names: fixed RTK, float, DGNSS, single;
    - `glue_median({3,1,2}, 3) == 2`; `glue_median({4,1,3,2}, 4) == 2.5f`;
    - `glue_fix_name()` gives the strings `main.c:616` gives for the same codes.
  - `test_imu_source.c`, with `B = APP_FRONT_IMU_BACKUP_AFTER_MS*1000`, `K = APP_FRONT_IMU_BACKUP_BACK_MS*1000`, `W = APP_FRONT_IMU_BOOT_WAIT_US`:
    - roof lost and front live, backup on: no switch before `max(W, lost+B)`, then a switch to FRONT;
    - roof back: stays FRONT until `K` of roof live, then ROOF;
    - backup off while on FRONT with roof live: ROOF at the next step;
    - `switches` counts each change.
  - `test_position.c`, linking `settings.c` with the host `flash_rec` fake and `ground_point.c`:
    - output fresh, `pos_valid`, `imu_age_ms = 5`: `source = "ins"`;
    - output older than `POS_OUT_FRESH_US` and a usable fix newer than `POS_GNSS_FRESH_US`: `"gnss"`;
    - neither: `"none"`;
    - `ant_height_m = 0`: `ground == false` and lat/lon equal the INS point;
    - `ant_height_m = 2` with live platform pole but boot platform tractor: the result follows the boot platform (no rodless). This pins Review Focus 4.
    - The `POS_*` constants move to `position.h`.
- [ ] **Step 2:** Run them. Expected: they fail to compile.
- [ ] **Step 3:** Move the functions. `main.c` calls them with today's globals as arguments.
- [ ] **Step 4:** Run `run_host_tests.sh`. Expected: PASS, and the lint is clean.
- [ ] **Step 5:** Build both boards. `check_ram_path.py` reports nothing.
- [ ] **Step 6:** Commit: `core: GNSS/IMU glue, IMU source switch, best position and filter params out of main.c, host-tested`.

### Task 9: Web request logic into the core

**Files:**
- Move (`git mv`, own commit): `firmware/app/web/jsonw.c/.h`, `config_web.c/.h` and `web.h` go to `firmware/core/web/`. `web.c`, `front_wifi.*` and `www/` stay in `firmware/app/web/`.
- Modify: `config_web.c:8,48` (`pico/platform/sections.h` and `__uninitialized_ram` become `port.h` and `CORE_NOINIT`), `firmware/CMakeLists.txt` (the `www` paths are unchanged), `run_host_tests.sh` (`test_jsonw` include path).

**Interfaces:**
- Produces: `web.h` becomes the platform contract. Its declarations are unchanged; the Pico implements them in `firmware/app/web/web.c`.

- [ ] **Step 1:** `git mv`. Commit with no content changes.
- [ ] **Step 2:** The `CORE_NOINIT` swap and paths. `gcc -fsyntax-only -I firmware/core -I firmware/core/web -I firmware/core/port -I firmware/tools/host firmware/core/web/config_web.c` on the host: no errors.
- [ ] **Step 3:** Build both boards, run `run_host_tests.sh`. Commit: `core: web request logic and JSON writer shared; web.c stays the Pico's back end`.

### Task 10: Docs

**Files:**
- Modify:
  - `firmware/CLAUDE.md`: the module list by folder, a new "Core and port layer" section with the contract from `port.h`, `uart_dma.h`, `flash_rec.h` and `web.h`, and the moved paths.
  - `CLAUDE.md`: "Firmware layout and build", and the `check_ram_path` note naming `nav_filter.c`.
  - `BUILDING.md`: the host tests and the replay paths.
  - `plans/teensy41-aio-port.md`: Phase 0 status, and `CORE_COLD` instead of `CORE_HOT`.
  - `TODO.md`: the Teensy item's next step.

- [ ] **Step 1:** Write the changes. `grep -rn "firmware/app/\(aog_pgn\|clock_sync\|flow_nav\|front_imu\|front_link\|geoid\|gnss_rx\|ground_point\|imu_calib\|lidar_range\|nmea_out\|paogi\|pole_aid\|pole_mount\|rtcm_frame\|rtcm_src\|settings\|speed_ppm\|flash_rec\)" --include=*.md --include=*.sh --include=*.yml --include=*.py --include=*.txt .` (excluding `external/`) must print nothing.
- [ ] **Step 2:** `python tools/public_export/export.py`. Expected: `blocked-pattern check: clean`.
- [ ] **Step 3:** Commit: `docs: core / port / app split (Teensy port Phase 0)`.

### Task 11: Bench check on a Pico

**Files:** none (results go into `plans/teensy41-aio-port.md`, Phase 0).

- [ ] **Step 1:** Read `BUILD_HOSTS.private.md`. Use the Pico 2 W on flow with the UM982 on UART1 (as on 2026-12-06), and check which IMU is fitted.
- [ ] **Step 2:** Flash the baseline `app.uf2`, built from `main` before Task 2, and run 10 minutes with RTK. Save the USB status text and three `/status.json` samples.
- [ ] **Step 3:** Flash the Phase 0 build without erasing flash, so that the old records are read. Check:
  - the settings sequence number and the calibration record are the same as before;
  - `pps_edges` rises at 1 Hz;
  - the INS reaches the same mode;
  - `cpu` load within ±1 %, `update_us` mean and max within ±5 %;
  - the same `/status.json` keys.
- [ ] **Step 4:** Write the figures into the plan's Phase 0 section. Commit: `plans: Phase 0 bench check`. Then land the branch on `main`.
