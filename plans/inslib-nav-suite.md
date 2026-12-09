# INSLIB integration: use nav_suite

## Context
The filter is INSLIB (`external/INSLIB`). It can be used as the bare 15/18-state `ins` filter or through the `nav_suite` wrapper. This plan commits to **`nav_suite`** and describes how the firmware feeds it and reads it. IMU details are in [imu-tm210.md](imu-tm210.md). CPU and timing are in [rp2350-feasibility.md](rp2350-feasibility.md).

## Why nav_suite and not bare ins
`nav_suite_update()` (`external/INSLIB/src/nav_suite.h`) drives five filters from one measurement epoch:
- **ins**: full navigation filter (position, velocity, attitude, IMU biases).
- **ars**: roll/pitch filter, yaw free (directional gyro).
- **ahrs**: roll/pitch/yaw with the magnetometer (only runs once a mag sample has been seen).
- **baro_alt**: baro/accelerometer vertical channel (BMP581).
- **local_gnss**: offset between the local height and the WGS84 ellipsoid, so absolute height survives a GNSS outage.

What that buys over bare `ins`:
- **Graceful degradation**: `nav_suite_get_mode()` returns FULL, COASTING (dead reckoning), ATTITUDE_ONLY (INS lost, AHRS still gives attitude) or NONE. Re-acquisition after an outage is automatic. COASTING lasts at most `max_deadreckoning_sec` after the last position fix (INSLIB default 10 s; the firmware default is 60 s for testing, `APP_MAX_DEADRECKONING_SEC` in `firmware/core/app_config.h`, and the web config page sets it live); then the position is dropped until the next fix. Speed aiding doesn't extend that window.
- **Best-source getters**: `nav_suite_get_rpy()`, `nav_suite_get_height()`, `nav_suite_get_height_ellipsoid()`.
- **Heading carry-over**: after an INS re-init, yaw is restored from the last INS heading plus the ARS yaw change (REQ-SUITE-022).
- **One place for shared settings**: outlier rejection and stillness (auto-ZUPT) thresholds are copied from `ins_options_t` into every sub-filter by `nav_suite_init()`.
- Same constraints as bare `ins`: no heap, all state in `nav_suite_t`, worst-case stack about 13 KB.

## Lifecycle (core 1)
1. Zero a static `nav_suite_t`, fill `ins_init_t` and `ins_options_t`, call `nav_suite_init()`. There is no wait for the receiver: `automotive_mode` comes from the antenna-mode setting, which is read from flash at boot. The only re-init is when the setting is dual but core 0 identifies a UM980 ([gnss-um98x-config.md](gnss-um98x-config.md), "INSLIB init and the antenna mode").
2. Optionally tune `suite.ars_cfg` / `suite.ahrs_cfg` / `suite.baro_cfg` before the first update.
3. Loop: pop one IMU sample (plus any GNSS/baro that arrived) from the core 0 queue, build an `ins_measurements_t`, call `nav_suite_update()`. One call per TM210 sample, so 800 calls per second. The strapdown runs every call; the covariance prediction runs at `kalman_update_dt_sec` (20 Hz).
4. After the first usable GNSS fix, and again after moving far (e.g. 50 km), call `nav_suite_set_magnetic_model_position(lat, lon, year)`.
5. **IMU loss.** INSLIB stops all its filters (mode NONE) once the last IMU sample is 0.2 s old (REQ-NAV-089, REQ-SUITE-027), but it checks only on an epoch. So when no IMU sample has come for 50 ms, core 1 runs an epoch without IMU every 50 ms, with any queued GNSS, baro or speed sample attached; INSLIB then detects the loss and stops. When the IMU returns it re-initialises on its own (biases and origin carried). INSLIB has no GNSS-only mode, so while it is down the outputs take the receiver's own position (`best_position()` in `firmware/app/main.c`). Bench 2026-11-15: NONE within a second of the TM210's RX pin being disconnected, FULL again about 1.2 s after its data returned.
6. Every 100 ms, copy the outputs into a struct that core 0 reads (BLE, web page, and `$PAOGI` on USB and Ethernet).

## Options for a tractor (AgOpenWeb) setup
| `ins_options_t` field | Value | Why |
|---|---|---|
| `auto_init` | true | Bootstrap from the first good fix; roll/pitch from leveling |
| `automotive_mode` | true in single-antenna mode on a tractor only; false in dual-antenna mode, and on a survey pole, a multirotor or a fixed wing (`nav_params_t.course_yaw`, from the platform in effect since boot) | Yaw from GNSS course over ground. With one antenna (a UM980, or a UM982 with the slave off) this is the main heading source when moving. In dual-antenna mode a UM982 feeds its heading into `m.yaw` instead ([gnss-um98x-config.md](gnss-um98x-config.md)). A fixed wing is left out since 2026-11-17: in a crosswind its course differs from its heading by the crab angle, whatever the speed. On a pole the course is not the heading: whoever carries it walks any way the pole faces. There INS yaw has to come from the GNSS velocity while the pole moves and accelerates, as in the Leica GS18 T (`docs/survey-pole/TS04E_luo_schaufler_et_al_9407.pdf`), or from the magnetometer if fitted. Until it converges the ground point is taken straight down (see the output table). Since 2026-11-16 the pole gets a tip constraint, a yaw fix per planted sway and a gated magnetometer ([pole-tilt-aiding.md](pole-tilt-aiding.md)) |
| `automotive_min_speed_mps` | 0 (default 2 m/s) to start; try ~1 m/s for slow field work | Below it the course is noise |
| `kalman_update_dt_sec` | 0 (= 20 Hz) | Covariance prediction rate |
| `auto_zupt_disable` | false | Bias re-estimation whenever the tractor stands still |
| `gnss_pos_stddev_floor_*`, `gnss_vel_stddev_floor_*` | RTK-fixed values (`APP_GNSS_FLOOR_*`: 0.02 / 0.03 m, 0.03 / 0.05 m/s); `main.c` raises the position σ for float, DGPS and single fixes | Left at 0, INSLIB assumes a single-frequency receiver (0.5 / 1.0 m) and throws RTK precision away. Estimates, tune from RTK logs |
| `baro_height_disable` | web setting "INS height from" (`height_src`): auto (default) = true on a survey pole, false elsewhere; or barometer / GNSS on any platform. `nav_params_t.baro_height_off`; a change restarts the filter, the platform for auto is the one in effect since boot | With a barometer streaming at bootstrap the INS otherwise takes its height from it for the whole run and drops the GNSS height row; the absolute height then follows GNSS only through the offset filter, with a margin of about a metre. On the pole the RTK height is centimetres, so the INS fuses the full 3D position; `baro_alt` still runs as the height during an outage |
| `suite.local_gnss_cfg` (offset filter) | with either height source (since 2026-11-18; before, only while `baro_height_disable` was set): `min_update_interval_sec` 1 s, `stddev_inflation_factor` 1.5, random walk at INSLIB's 0.3 m/√s, with the barometric INS height a barometer σ per pair (`local_stddev_m`) of 0.1 m instead of INSLIB's 2 m (kept at 2 m with the GNSS height, where it averages more pairs: 2 cm rms handover error against 4 cm), set after `nav_suite_init()`; web settings under "Filter tuning" (`settings_t.offset_*`, defaults `APP_HEIGHT_OFFSET_*`, 0 = INSLIB's default; a change restarts the filter) | During an outage the absolute height is `baro_alt` plus this offset, so its error is the step at the handover. With the barometric INS height, `nav_suite_get_height_ellipsoid()` takes the drift the offset has seen back off, less one σ of it, so the offset's σ stays in the published height as a bias: 3.4 m with INSLIB's defaults in the stationary overnight log of 2026-11-17 (33 m of weather drift, replayed with simulated RTK in `firmware/tools/inslib_replay.c`), 0.17 m rms with these. Not yet tested in motion |
| `automotive_lateral_constraint` | false until the mount is calibrated | Needs a correct mounting matrix |
| `imu_acc_misalignment` / `imu_gyr_misalignment`, `imu_*_fixed_bias` | from IMU calibration + mount angles | See [imu-tm210.md](imu-tm210.md) |
| `mag_field_check_disable` | false (the field-strength gate stays on) | Downweights samples whose field strength is more than 30 % off the WMM value, e.g. near steel or a running engine. See "Magnetometer" |
| `estimate_mag_bias` | true (18 error states) | Hard-iron bias of the mounted TM210, learned while turning (`APP_ESTIMATE_MAG_BIAS`) |

`ins_init_t`: leave position at zero (auto-init replaces it), set the bias random walks and initial σ from the IMU plan; leave other fields at 0 for INSLIB defaults.

## Building one epoch
Zero `ins_measurements_t` every epoch. Set `is_valid` only on an epoch that carries a **new** sample (a latched flag re-fuses the same reading and makes the filter overconfident).

| Field | Source | Notes |
|---|---|---|
| `timestamp` | TM210 sample time on the Pico µs clock | 64-bit, monotonic |
| `strapdown_dt_sec` | difference of TM210 timestamps | ~1.25 ms |
| `acc`, `gyr` | TM210 raw object, converted to FRD SI | `Qll_diag` = PSD, see IMU plan |
| `mag` | TM210 raw mag in µT, only when the value changed (75 Hz) | `Qll_diag` left 0 (INSLIB default σ). The INS fuses it at most once per second (`magnetometer_min_delay_ms` default 1000) |
| `gnss_pos` | UM98x BESTNAVB at 20 Hz ([gnss-um98x-config.md](gnss-um98x-config.md)), or the ZED-F9P's NAV-PVT with NAV-HPPOSLLH at 10 Hz mapped to the same struct ([gnss-ublox-f9p.md](gnss-ublox-f9p.md)): lat/lon in rad, ellipsoid height = hgt (MSL) + undulation, σ → diagonal `Qll_ned` | Only when solution status is usable |
| `gnss_vel` | BESTNAVB horizontal speed + track + vertical speed → NED, σ → diagonal `Qll_ned` | |
| `gnss_leverarm_b` | antenna position relative to the IMU, FRD [m] | Measure on the vehicle |
| `gnss_delay_ms` / `gnss_delay_us` | IMU epoch time − GNSS time of validity | GNSS time from PPS; INSLIB's history buffer handles the delay |
| `yaw`, `yaw_delay_ms` / `yaw_delay_us` | Dual-antenna mode only: UM982 UNIHEADINGB heading minus `baseline_yaw_b`, at 20 Hz ([gnss-um98x-config.md](gnss-um98x-config.md)) | Left invalid in single-antenna mode. Same delay as the GNSS epoch |
| `baro` | BMP581 pressure [Pa], 100 Hz | New samples only |

GNSS and baro samples are attached to the next IMU epoch after they arrive on core 1; the delay fields carry how old they are.

## Magnetometer
User decision 2026-11-13: the TM210 magnetometer is used from boot, before any on-vehicle calibration (`APP_FEED_MAG`, since 2026-11-15 the default of the web page's magnetometer switch, and `APP_ESTIMATE_MAG_BIAS` in `firmware/core/app_config.h`).
- **Where it goes:** `m.mag` feeds both the AHRS sub-filter (which only runs once a mag sample has been seen) and the INS. The INS fuses it at most once per second, so it is a weak yaw reference beside GNSS course or the dual-antenna heading. It also gives the INS a heading at auto-init before the tractor moves (single antenna), and the AHRS a heading in ATTITUDE_ONLY.
- **Declination:** INSLIB's own World Magnetic Model (`external/INSLIB/src/magnetic_model.h`, WMM 2025 grid), set from the first GNSS fix by `nav_suite_set_magnetic_model_position()` (lifecycle step 4). The receiver's value isn't needed: the UM980 does report one (GPRMC magnetic variation, 5.4° E on the bench 2026-11-13), but only in NMEA.
- **Field-strength gate:** on (`mag_field_check_disable` false). A sample whose |B| is more than 30 % off the WMM total field is downweighted. The TM210's scale is approximate (one factory "Earth field" ≈ 50 µT, [imu-tm210.md](imu-tm210.md)), close enough for the gate in Scandinavia; check it against the WMM value on the bench.
- **Hard-iron bias:** estimated by the INS (`estimate_mag_bias`, 18 error states, INSLIB defaults 10 µT initial σ and 1 µT/min random walk). It separates from the yaw error only while the vehicle turns.
- **Still to do:** the on-vehicle calibration with `inslib_mag_calib.py` for `mag_misalignment` / `mag_fixed_bias` ([imu-tm210.md](imu-tm210.md), step 4), and field logs of how often the gate rejects samples on a running tractor. The CPU cost of 18 instead of 15 states is not yet measured (the cycle-count bench in [rp2350-feasibility.md](rp2350-feasibility.md)).

## Outputs (10 Hz; the NMEA stream up to 50 Hz)
`$PAOGI` is the AgOpenWeb / AgOpenGPS sentence ([ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md)). Its Ethernet channel (UDP 9999) is written but not yet run on a W5500; on the tractor platform the firmware also sends it on the USB port at 10 Hz (`firmware/core/paogi.c`), so a PC running AgIO can take it from the Pico's COM port. BLE NMEA to SW Maps (survey pole, built 2026-12-04) is the other 10 Hz output. The NMEA stream (GGA, RMC, GST on USB and Ethernet, 2026-12-08) runs at a web-set rate up to 50 Hz: INSLIB propagates at the IMU rate, so the positions between GNSS epochs (8–20 Hz) are the INS's own, at their own time; GNSS epochs go in at their PPS-tagged measurement time as delayed measurements (`attach_gnss()` in `firmware/core/nav_filter.c`), so a faster output adds no lag. Core 1 publishes every 100 ms, or every 50 / 20 ms while the stream runs at 20 / 50 Hz.

| Output | INSLIB call | Used by |
|---|---|---|
| Lat/lon/height | `ins` local position → `nav_suite_local_to_wgs84()`, height from `nav_suite_get_height_ellipsoid()`. GGA and `$PAOGI` carry height above mean sea level, so subtract the undulation from BESTNAVB (and put it in GGA's geoid separation field). On a tractor or a survey pole with the web setting `ant_height_m` above 0, the position is moved from the IMU point by the lever arm plus the antenna height along the body down axis, to the ground point below the antenna ([web-config-server.md](web-config-server.md), version 5 settings). It follows the tilt only while the INS attitude is good: the 1-sigma of the body down axis's direction, from `ins_get_rpy_stddev()` as roll and pitch plus yaw times sin(tilt), at most `APP_GROUND_TILT_MAX_SD_DEG` (2 deg, the Leica GS18 T's threshold, `docs/survey-pole/TS04E_luo_schaufler_et_al_9407.pdf`); otherwise, and with an AHRS / ARS attitude or the receiver's fix, straight down | `$PAOGI`, BLE NMEA |
| Heading, roll, pitch | `nav_suite_get_rpy()` | `$PAOGI` (AgOpenWeb uses heading and roll) |
| Speed | INS NED velocity → horizontal speed | `$PAOGI`, RMC |
| Fix quality | `nav_suite_get_mode()` combined with UM980 RTK status | GGA quality field: FULL keeps the RTK status, COASTING reports dead reckoning. In ATTITUDE_ONLY/NONE, GGA carries the UM980's own position and quality while the receiver has a fix, because SW Maps forwards GGA to the caster ([rtcm-over-bluetooth.md](rtcm-over-bluetooth.md)); it reports no fix only when the receiver has none too |

Antenna vs IMU vs vehicle reference point: output the position of the point AgOpenWeb expects (lever arm applied), not the IMU position.

## Diagnostics (web page)
Mode, `nav_suite_get_zaru_active()`, `nav_suite_get_vertical_zupt_active()`, `suite.n_imu_loss`, INS vs ARS/AHRS yaw difference, estimated gyro/acc biases, the estimated mag hard-iron bias (`ins_get_bias_mag()`) and measured |B| against the WMM field, IMU temperature from the TM210 status object.

## Innovation diagnostics (planned 2026-12-09, no code)
For tuning the noise figures and the chi² gates, the most direct evidence is each update's innovation (measurement minus prediction) next to its predicted spread. Normalised by that spread, an innovation sequence should be white with unit variance; a consistently larger spread means the measurement or process noise is set too small, a smaller one means too large. The SD log's NAV_DEBUG record ([sd-card-logging.md](sd-card-logging.md), built 2026-12-09) carries what INSLIB already keeps: the 1-sigmas, the magnitude of the last GNSS position / velocity residual, the last speed and body-velocity residuals, and counters (`n_downweighted`, `n_gnss_large_residual`, ...). That is one value per aid at 10 Hz, after the update, with no spread to compare it with. The innovations themselves need a hook inside INSLIB.

**Where INSLIB forms them.** Every aid goes through one function, `ins_fuse()` in `external/INSLIB/src/ins.c`: GNSS position and velocity (`ins_fuse_gnss()`, up to 6 rows), barometer height, speed, body velocity, magnetometer, dual-antenna yaw, local position, zero velocity and zero rotation. Each caller passes `z` already as the residual (measurement minus the filter's prediction, for delayed GNSS against the stored history), with `R`, `Ht` and its chi² threshold (`chi2_thr_gnss`, `_mag`, `_yaw`, `_local`; 0 for ZUPT / ZARU). When `R` has off-diagonal terms, `ins_fuse()` whitens `z`, `Ht` and `R` first (`decorrelate()`). `kalman_udu()` (KFCore) then applies the rows one by one as scalar Bierman updates, with its own chi² test per row: a row whose `z²` exceeds the threshold times `s = H P H' + R` is downweighted, not dropped. `ins_fuse_is_outlier()` repeats that test before the update only to count `n_downweighted`, with `P` from before the first row, so it matches `kalman_udu()` exactly for row 0 only.

**The hook.** Inside `ins_fuse()`, just before `kalman_udu()`, record per row: the aid (a source id the callers set, e.g. a field `f->step_ctx.fuse_src` written before each call, since `ins_fuse()` doesn't know its caller), the epoch time, the row index, `z`, `R` and `s` (the same `H P H'` sum `ins_fuse_is_outlier()` computes), whether the rows were whitened, and whether the row was downweighted. No heap: a fixed ring of the last N rows in `ins_t` (N about 32) with a running sequence count, read through an accessor such as `ins_get_innovations()`, so a reader that falls behind knows how many it missed. Off unless enabled by an option (`ins_options_t.innov_log`), so the default build costs nothing. Exact per-row `s` (after the earlier rows' updates) needs the hook inside `kalman_udu()` instead; the pre-update `s` is enough for whiteness and variance checks on GNSS, where the rows are the usual case of one position fix.

**Cost.** Computing `s` is an `n × n` multiply per row (n up to `INS_UNKNOWNS_MAX`, the magnetometer-bias layout), the same work `ins_fuse_is_outlier()` already does for the aids with downweighting on. About 120–200 rows a second with the barometer at 100 Hz and GNSS at 20 Hz (estimate, not yet measured). Measure core 1's `update_us_max` / `update_us_mean` and loop load with it on before using it in the firmware.

**Two ways to use it, host first.**
1. **In `inslib_replay.c` (`firmware/tools/`), on the PC:** the replay already runs the logged IMU, magnetometer and barometer through `nav_suite` with the firmware's settings, and with `--gnss logged` the receiver's own fixes as the firmware feeds them. Built with the hook on, it writes one CSV row per innovation. No firmware change, no core 1 cost, and every log already on disk can be replayed; the SD log's CONFIG record has the settings the firmware ran with. The replay is only as faithful as its inputs: speed and flow aiding aren't replayed yet, and the result must be checked against the logged NAV and NAV_DEBUG records (the same 1-sigmas and counters) before trusting it.
2. **In the firmware, only if the replay can't answer a question** (live tuning in the field, a fault the replay doesn't reproduce): `nav_filter.c` reads the ring after each `nav_suite_update()` on core 1 and pushes the new rows into a third queue to core 0 (`pico_util/queue`, as the outputs; full queue: rows dropped and counted), and core 0 writes them as an SD-only `INNOV` record. `check_ram_path.py` must stay clean, since the hook runs on core 1.

**Offline without any of this.** The GNSS records (antenna position and its sigmas at `t_valid`) and the NAV records (the IMU point at 10 Hz) already in every log give a GNSS-minus-filter difference: interpolate NAV to the GNSS `t_valid`, move it to the antenna with the lever arm and the logged attitude, convert to NED and divide by the combined sigma. It is a posterior residual, smaller than the innovation (the filter has already used the fix), so it shows bias and jumps well but underestimates the spread; NAV_DEBUG's `pos_sd_ned` gives the filter's share. Add it to `field_log.py decode` (a `gnss_resid.csv`) rather than as a new script (`BUILDING.md`, "Log tools").

**The fork.** The hook is an INSLIB change. Offer it upstream to `jnz/INSLIB` first, since it is library diagnostics, not our feature; if it is not taken, it goes on its own fork branch, rebased with `body-vel`, and "Forked INSLIB" below changes its "one feature" rule to name both.

**Steps.**
1. `gnss_resid.csv` in `field_log.py decode`; check it on a bench log against the receiver's sigmas.
2. The hook in INSLIB with a unit test in its `tests/` (a known `P`, `R` and `z` give the expected `s` and downweight flag), offered upstream.
3. `inslib_replay.c` writes `innov.csv` when the hook is built in; a plot of normalised innovations per aid (`inslib_replay_plot.py`); compare the replay's NAV_DEBUG values with the logged ones.
4. Only if needed: the core 1 ring reader, the queue and the SD `INNOV` record, with the core 1 timing measured.

**Open questions.** Whether the pre-update `s` is close enough for the barometer and magnetometer rows that come after other rows in the same epoch; how faithful the replay is with speed and flow aiding missing.

## Forked INSLIB
`external/INSLIB` points at our fork of `jnz/INSLIB`, not at upstream. The fork adds one feature on its branch `body-vel`: the body-frame velocity input REQ-NAV-096 (`ins_meas_body_vel_t`, `body_vel_leverarm_b`, `body_vel_delay_ms/us` in `ins_measurements_t`, `ins_fuse_body_vel()`, its diagnostics counters, its requirement in `requirements/req_ins.md` and `scenario_body_vel_aiding` in `tests/test_ins_core.c`). Optical flow ([optical-flow-aiding.md](optical-flow-aiding.md)) and later wheel odometry ([wheel-odometry-aiding.md](wheel-odometry-aiding.md)) need it, and upstream has no such input. It stays in the fork: no pull request or issue upstream.
- **Keep the diff to that one feature.** Fixes that aren't about it stay out of the fork.
- **New upstream release:** in `external/INSLIB`, `git fetch upstream --tags`, `git rebase <tag> body-vel`, run INSLIB's `make test` (on a Linux host; it takes about 15 minutes on dietpi), push the branch to the fork (`--force-with-lease`), then commit the new submodule pointer here with a firmware build and `check_ram_path.py`.
- The remotes in the submodule are `origin` = the fork and `upstream` = `jnz/INSLIB`. A fresh clone gets only `origin`; add `upstream` by hand before rebasing.
- The new measurement fields are appended to the end of `ins_measurements_t`, and `ins_options_t` is unchanged. INSLIB's Python bindings mirror only `ins_options_t` and reach the rest through C accessors, so they and INSLIB's tools need no change (they don't offer the new input either).

## Verification
1. Record a drive: TM210 raw, UM980 logs and BMP581 pressure, all timestamped on the Pico clock (SD card or USB). Convert to INSLIB's CSV layout (`external/INSLIB/doc/example_imu.csv`, `example_gnss.csv`).
2. Run the host `tools/replay.c` build on it and check the trajectory and heading (`tools/ins_kml.py`, `tools/ins_plots.py`).
3. Feed the same log through the on-target build and compare with the host result.
4. Simulate a GNSS outage (cut GNSS for 10–30 s in the log) and check that the mode drops to COASTING and recovers to FULL.
5. Timing: the cycle-count bench in [rp2350-feasibility.md](rp2350-feasibility.md).
6. Standstill: park for 10 minutes with RTK fixed, and check that the output heading and roll stay steady (auto-ZUPT and ZARU active). This is the failure AgOpenGPS users see without such handling: the AiO v26 Teensy firmware's notes (https://github.com/AgOpenGPS-Official/Firmware_Teensy_AiO_26, `knowledge/STATIONARY_IMU_STABILIZATION.md`, commit `2551bff`, read 2026-11-10) report heading wandering ±5–10° and roll ±1–2° while parked, which shows as jitter and can trigger steering corrections. The figures are theirs, not measured here. Their proposed fix, not in their code yet, freezes heading and roll below 0.3 m/s and releases them above 0.5 m/s.
