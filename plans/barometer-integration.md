# Barometer integration: a sensible height when GNSS is lost

## Context

The unit carries a Bosch BMP581 barometer (datasheet `docs/datasheets/bst-bmp581-ds004.pdf`, vendor API `external/BMP5_SensorAPI`). It is optional: a unit without one, or with one that fails at run time, works on the GNSS height alone. The AiO board of the Teensy port has none ([teensy41-aio-port.md](teensy41-aio-port.md)).

This plan describes the whole integration as built: the sensor and its driver, the path of a sample into INSLIB `nav_suite`, what height the outputs carry with GNSS and without it, the settings, the failure handling, and every change made so far. The investigation behind the height tuning (the overnight log, the replays, the numbers) is in [barometer-height.md](barometer-height.md); the filter around it in [inslib-nav-suite.md](inslib-nav-suite.md).

## The goal

RTK gives a centimetre height, but only while the receiver has a fix. Under trees, beside a building, under a bridge or in a shed it can drop to float, DGPS or nothing for seconds to minutes, and sometimes it reports a wrong fix. Without a barometer the INS height then rests on the accelerometer alone, which runs away within seconds.

The barometer is there to keep the absolute height sensible through such a gap:

1. **During a GNSS outage**, the published ellipsoid height continues smoothly from where RTK left it, with no step and only a slow drift (weather, the barometer's model error), instead of an accelerometer-only height or no height at all.
2. **While GNSS is up**, the barometer learns its own offset to the GNSS height (the offset filter), so that the hand-over at the start of an outage is as small as that offset's error.
3. **On a vehicle that changes height** (the tractor on a slope, a multirotor), the barometer gives a steady relative height between fixes, so the INS's vertical channel doesn't follow every jump of the GNSS height.

What "sensible" means in numbers is not settled by measurement yet: the replay figures below are from stationary bench logs with simulated or logged RTK, and no real outage has been logged in motion (see "Open").

## Hardware and driver

| | |
|---|---|
| Sensor | BMP581 on I2C1, SDA GP2, SCL GP3, 400 kHz; data-ready interrupt on GP7 (`firmware/app/board_pins.h`). The rodless pole's TF-Luna lidar shares the bus ([rodless-pole.md](rodless-pole.md)) |
| Rate and filtering | 100 Hz (`BMP5_ODR_100_2_HZ`), pressure oversampling 8×, temperature 1×, the sensor's IIR filter off: INSLIB does the filtering, and the sensor's IIR would add lag the filter doesn't model (`bmp581_default_config()`, `firmware/drivers/bmp581/bmp581.c`) |
| Timestamp | Taken in the INT edge handler (`time_us_64()`), read later by `bmp581_poll()` from the main loop, so the sample time is the conversion's, not the poll's |
| I2C | Every transfer with a timeout, so a stuck bus can't hang core 0; driver error codes below −100 |

## From sample to filter

1. **Core 0** (`firmware/app/main.c`, main loop): `bmp581_poll()` returns a new sample (time, pressure, temperature). It goes to core 1 with `nav_push_baro()` (a 32-entry queue, `firmware/app/nav_core1.c`), to the USB field log as a BARO record (`usb_log_baro()`), and to the status (`/status.json` `baro`: found, rate, I2C errors, re-inits, pressure, temperature; the USB status line `BARO`).
2. **Core 1** (`firmware/core/nav_filter.c`, `attach_queued()`): each IMU epoch (800/s) takes one queued sample; an IMU-less stall epoch drains the queue and keeps the newest. A sample more than `APP_BARO_MAX_AGE_US` (100 ms) older than the epoch is dropped and counted (`n_baro_late`): INSLIB has no delay compensation for the barometer. The pressure goes into `ins_measurements_t.baro`.
3. **INSLIB** turns it into heights in three places:
   - `baro_alt`: a vertical-channel Kalman filter (height, vertical velocity, accelerometer bias) on the ISA altitude of the pressure, with the accelerometer as control input. Its height is relative to the vertical datum fixed at start (REQ-BARO-004, REQ-SUITE-007). It drops implausible samples (one in the overnight log: 130 558 Pa for one read).
   - The offset filter `local_gnss_alt`: while GNSS is fused, it estimates the offset between `baro_alt`'s height and the GNSS ellipsoid height, as a slow random walk (REQ-BARO-010 to -015). `baro_alt` + offset is an absolute height that survives an outage.
   - The INS itself, if its height source is the barometer (next section).

## The two INS height sources

Chosen once when the filter starts (INSLIB REQ-NAV-053), from the web setting "INS height from" (`settings_t.height_src`, resolved by `settings_ins_gnss_height()`, passed as `opt.baro_height_disable`):

| | GNSS height | Barometric height |
|---|---|---|
| Default (`auto`) | survey pole | tractor, multirotor, fixed wing |
| INS vertical aiding with GNSS up | the RTK height (all three GNSS position rows) | the barometer; GNSS position only N/E (REQ-NAV-055), GNSS velocity all three axes |
| Published height with GNSS up | INS height: centimetres, follows RTK | INS height corrected for the datum drift the offset filter has seen (below): decimetres |
| Published height in an outage | `baro_alt` + offset | `baro_alt` + offset |
| Strength | the pole's height is the product, so RTK centimetres matter most | a steady relative height on a moving vehicle; RTK height jumps don't reach the INS |

With the barometer off or missing, the INS always runs on the GNSS height.

### The datum drift correction (barometric height)

With the barometric height source the INS's vertical datum is fixed once at start and never re-tied to GNSS, so the barometer's whole absolute error (the weather: 33 m over one night in the 2026-11-17 log; the ISA model) accumulates in the INS height. `nav_suite_get_height_ellipsoid()` takes the offset filter's movement since the datum was fixed (the "drift") back off: none of it within 1σ of the drift estimate, all of it beyond 3σ, a linear ramp in between (REQ-SUITE-008, since 2026-12-08). The anchor of that drift is the offset filter's value when it first stops converging.

## What happens when GNSS is lost

`nav_filter_output()` publishes `nav_suite_get_height_ellipsoid()` as the height of the INS position; `position_best()` (`firmware/core/position.c`) gives that position to `$PAOGI`, NMEA, BLE and the web page while the INS is ready.

| Time since the last GNSS fix | INSLIB mode | Published position | Published height |
|---|---|---|---|
| up to 2 s (`NAV_SUITE_FRESH_AIDING_MS`) | FULL | INS | INS height (with the drift correction in barometric mode) |
| 2 s to 60 s (`APP_MAX_DEADRECKONING_SEC`, a test value) | COASTING | INS, dead reckoning horizontally | `baro_alt` + offset |
| beyond 60 s | INS not ready: ATTITUDE_ONLY | none (no GNSS either) | none |
| GNSS back | FULL after the entry gate | INS | as before the outage; in barometric mode the INS never left the barometer, so there is no height step from the INS side |

So the barometer carries the height through the whole dead-reckoning window. With the GNSS height source it is what keeps the height from running away on the accelerometer.

## Settings (web page, Sensors and Filter tuning)

| Setting | Field | Default | Effect |
|---|---|---|---|
| barometer on/off | `sensor_baro` | on | off: not polled, nothing reaches the filter, the INS uses the GNSS height. A change restarts the filter |
| INS height from | `height_src` | auto | auto / barometer / GNSS, as above. A change restarts the filter |
| offset fusion interval | `offset_interval_s` | 1 s (`APP_HEIGHT_OFFSET_INTERVAL_S`; INSLIB 10 s) | shortest time between two baro/GNSS pairs |
| offset sigma inflation | `offset_inflation` | 1.5 (INSLIB 3) | factor on both 1-sigmas of a pair |
| offset random walk | `offset_rw_mps` | INSLIB's 0.3 m/√s | how fast the offset may follow the weather |
| offset barometer sigma | `offset_baro_sd_m` | 0.1 m (INSLIB 2 m), barometric height only | the barometer's 1-sigma per pair; sets the offset's σ and so the drift correction's thresholds |

The defaults and their reasons are in `firmware/core/app_config.h` (`APP_HEIGHT_OFFSET_*`).

## Failure handling

- **Missing at boot:** `baro_start()` retries every 5 s (`BARO_RETRY_US`); the unit runs on the GNSS height meanwhile. A barometer found later is fed to INSLIB from then on.
- **Stopped at run time:** after 20 failed reads in a row (`BMP581_FAIL_LIMIT`) or 500 ms without a sample (`BMP581_SILENT_US`), `bmp581_reinit()` re-initializes the sensor with an I2C bus recovery (SDA clocked free), at once and then every 5 s. Added after the BMP581 stopped on 2026-11-14 with INT still firing and every read failing; recovery was tested only with I2C1 held in reset over SWD.
- **Stale sample:** dropped on core 1 (100 ms), counted in `n_baro_late`.
- **Bad sample:** dropped by `baro_alt` as implausible; pressure outliers downweighted by chi² (REQ-BARO-005).

## Changes so far

| Date | Change |
|---|---|
| 2026-11-04 | BMP581 driver (`firmware/drivers/bmp581`) on the Bosch BMP5 API: 100 Hz, OSR 8×, no IIR, INT timestamps, I2C timeouts; fed to INSLIB `nav_suite` |
| 2026-11-13 | Both I2C addresses probed (0x46, then 0x47) |
| 2026-11-14 | Re-init and I2C bus recovery after repeated failures or 500 ms of silence |
| 2026-11-17 | INS options per platform: RTK height on the pole, barometric height elsewhere; web setting "INS height from" (auto / barometer / GNSS); web settings for the offset filter with tooltips |
| 2026-11-17 | Overnight stationary log (7.4 h, 33 m of weather drift), log tools for barometer and height tuning (`field_log.py`, `inslib_replay.c`) |
| 2026-11-18 | Offset filter: 1 s / 1.5× with either height source; barometer sigma 0.1 m with the barometric height (web setting, settings version 9). Replay: published barometric height from +3.4 m to 0.17 m rms ([barometer-height.md](barometer-height.md)) |
| 2026-12-06 | Static UM982 log: barometric height 30–37 cm below RTK in a replay; flow's Pico set to the GNSS height |
| 2026-12-08 | Replay columns that split the height error (`drift`, `margin`, `anchor_sd`, `datum_err`) and `--gnss logged` to feed the receiver's own fixes. Finding: the bias was INSLIB's soft threshold (a 1σ margin kept back from every drift, about 0.2 m) plus the anchor's error (about 0.1 m) |
| 2026-12-08 | INSLIB fork (`rjl11/INSLIB`, `body-vel`, 67b6e8c): an established drift is applied whole (REQ-SUITE-008, test in `test_baro.c`). Replay with ideal RTK: 2026-12-06 −0.33 → −0.17 m, 2026-11-17 +0.16 → −0.06 m |

## Verification tools

- `firmware/tools/inslib_replay.c` / `inslib_replay.sh`: a field log through INSLIB with the firmware's settings, simulated RTK or (`--gnss logged`) the logged fixes; the height breakdown columns per 10 Hz row. `inslib_replay_plot.py` plots it. Details in [BUILDING.md](../BUILDING.md), "Log tools".
- The status page and `/status.json` (`baro`, the queue drops and `baro_late`) for a unit in use.

## Open

1. **A real outage, in motion.** All figures are from stationary logs; the hand-over error (`baro_alt` + offset against RTK at the moment GNSS drops) has been computed in replays (2–4 cm rms), never seen. Log a drive or flight with real outages (or mask GNSS in a replay of one) with both height sources.
2. **The anchor.** With the drift applied whole, the anchor's own error (about 0.1 m, frozen at σ 0.15 m when the filter settles) is now the larger part of the barometric bias. An anchor averaged over the first minutes, or re-taken once RTK has been fixed for a while, would shrink it.
3. **Beyond the dead-reckoning limit** no position is published, though `baro_alt` + offset is still a good absolute height. A height-only output (for the UAV, or the web page) is not designed yet.
4. **A wrong RTK fix at start-up** goes into the offset (and the datum) like a correct one; only the receiver can reject it ([gnss-um98x-config.md](gnss-um98x-config.md); TODO "UM980: receiver settings that reject bad RTK fixes").
5. **Temperature** and the **BMP581 stop of 2026-11-14**: open in [barometer-height.md](barometer-height.md) and TODO.md.
