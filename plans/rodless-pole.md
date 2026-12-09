# Survey pole without a rod: the lidar sets the pole length

## Context

On the survey pole platform the output point (GGA / RMC / GST to SW Maps, `$PAOGI`) is the ground point a fixed `ant_height_m` below the antenna, along the tilted pole axis (`position_best()` in `firmware/core/position.c`, `firmware/core/ground_point.c`, [pole-tilt-aiding.md](pole-tilt-aiding.md)). Rodless mode takes the rod away. A TF-Luna mounted under the antenna looks down the pole axis and measures the distance to the ground, and that range becomes the pole length, live. The user walks with the unit in the hand at any height, points it at the ground, and SW Maps logs the spot under the beam.

Decided with the user (2026-12-05):

- **Use:** quick GIS mapping, where 5–10 cm is good enough. The TF-Luna is rated ±6 cm up to 6 m, 1 % beyond (the same part as the front camera unit's, [front-camera-unit.md](front-camera-unit.md), "Rangefinder: TF-Luna"). It is not a survey-grade replacement for the rod.
- **Sensor:** the TF-Luna already in hand.
- **Geometry:** the beam runs along the pole axis, pointing down. The range takes the place of the fixed antenna height, and the tilt compensation is the one the rod uses.
- **Capture:** continuous 10 Hz output as today; SW Maps logs when the user taps. Nothing new on the phone side.
- **Mode switch:** a web setting, "pole length from: fixed rod / lidar". It is never automatic, so a lidar fault can't silently change what gets measured.
- **No valid range:** no position output. The output never falls back to the antenna or to the rod's length.

Status: written and host-tested 2026-12-05, built for both boards, not yet run with a TF-Luna on the Pico.

## Hardware

The TF-Luna runs in its I2C mode (its pin 5 to GND before power-on, firmware 1.0.7 or later), powered from 5 V with 3.3 V logic. It sits on **I2C1** beside the BMP581 (GP2/3, 400 kHz, which the TF-Luna takes) at its default address 0x10. It has no data-ready wire and is polled, so it needs no GPIO (`firmware/app/board_pins.h`). The bracket that holds it under the antenna on the pole axis is a later `hardware/` part.

`lidar_offset_m` (web setting, default 0.05 m) is the distance along the pole axis from the antenna phase centre down to the TF-Luna's zero point (its front face). Measure it on the mount: it adds straight into the height.

## Firmware

- **Driver** `firmware/drivers/tfluna/` (core 0, after the BMP581's pattern). I2C with timeouts. Init checks the signature "LUNA" and the firmware, then sets continuous ranging at 100 Hz (not saved in the sensor). The manual's 100 ms wait before the settings are read back is done by the first poll 120 ms later, so core 0 never sleeps for it. `tfluna_poll()` reads the ten data registers once per frame and keeps a result only when the sensor's tick moved. Its timestamp is the read time minus half a frame. The validity rules are the front unit reader's: Amp below 100 weak, above 32768 overloaded, under 0.2 m or over 8 m out of range.
- **Range** `firmware/core/lidar_range.c` (no SDK calls, host test `firmware/tools/test_lidar_range.c`). The median of the good readings of the last 100 ms (`APP_LIDAR_WINDOW_US`). It is valid only while the newest good reading is at most 200 ms old (`APP_LIDAR_MAX_AGE_US`) and at least half the window's readings were good. Its 1-sigma is the larger of the readings' scatter and the rated figure. The height is `lidar_offset_m` + range.
- **Settings** (version 14): `pole_len_src` (fixed / lidar) and `lidar_offset_m`, both applied live. `settings_rodless()` is true for lidar on the survey pole platform in effect since boot; `ant_height_m` is then unused. On the config page both show only on the survey pole, and the antenna height is hidden while the pole runs rodless.
- **Output** (`position_best()` in `core/position.c`), while rodless:
  - With no valid range, there is no position ("no range" in the `POS` line and as `position.hold` in `/status.json`). GGA then carries the time with quality 0 and empty fields, RMC status V, and GST no sigmas, so SW Maps can't log a point (host test `test_nmea_out.c`).
  - The "straight down without a good attitude" fallback is off: no attitude passing `APP_GROUND_TILT_MAX_SD_DEG`, no position ("no attitude"). A hand-held unit is rarely level, and straight down would be `range * sin(tilt)` off (26 cm at 1.5 m and 10°). The gate also covers the yaw (`ground_axis_sd()`), which comes from the INS alone here: the GNSS track while walking, or the magnetometer.
  - The GST tilt term scales with the measured height, and the range's sigma is added to the down sigma.
- **Pole aiding off.** No planted tip, so `pole_aid` is off and the tip lever arm is the antenna's (`nav_params_build()`). Switching modes re-initialises the filter. `pole_mount` stays active so its learned axis is still applied; it learns nothing new without planted episodes.
- **Status:** the `LIDAR` USB status line and `lidar` in `/status.json` (rate, range, sd, good / all readings in the window, the last reading's state and Amp, the weak / overload / out-of-range counts, I2C errors, re-inits). The USB log has a `LIDAR` record (log version 3), decoded by `firmware/tools/field_log.py` into `lidar.csv`.

## Limits to keep in mind

- **The ground under the beam:** dark, wet or glossy ground and grazing angles weaken the return (Amp under 100), and the output stops. Over dark ground the TF-Luna may reach only about 2.5 m ([optical-flow-aiding.md](optical-flow-aiding.md)).
- **Grass and crops:** the beam (about 2° wide) hits the top of the vegetation, not the soil, so the point lands on the canopy.
- **Pointing:** the TF-Luna's 850 nm beam is invisible, so the user can't see the spot.

## Verification

1. **Host tests:** `test_lidar_range`, `test_nmea_out` (the no-range GGA / RMC / GST), `test_paogi`, `test_ground_point` (commands in `BUILDING.md`). Passed 2026-12-05.
2. **Build:** both boards (`pico2_w`, `pico2`), `check_ram_path.py` clean (nothing new on core 1). Done 2026-12-05.
3. **Bench, TF-Luna on I2C1 next to the BMP581:**
   - both keep their rates on the status lines, with no I2C errors;
   - held level over the floor at 0.5 / 1.0 / 1.5 m (tape), `position.ant_height_m` in `/status.json` is within a few cm of tape plus offset;
   - tilted 15° over a marked spot, the ground point stays put;
   - covered, aimed at a ceiling beyond 8 m, or unplugged, the GGA position stops within 200 ms and comes back with the range;
   - switching fixed / lidar on the web page while it runs works;
   - with the barometer off in the settings, the TF-Luna alone sets up the bus.
4. **Field:** with RTK, rod points on marked spots against a hand-held rodless pass over the same spots, logged with `log on` and compared with `field_log_1s.py`. Goal: 5–10 cm horizontal. Also check that SW Maps shows the gaps without a fix.
