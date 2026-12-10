# IMU: ISM330DHCX breakout as a cheaper roof IMU

## Context
The roof IMU is the SYD Dynamics TM210 ([imu-tm210.md](imu-tm210.md), [imu-tm210-config.md](imu-tm210-config.md)), and the front camera unit has a TM171 ([front-camera-unit.md](front-camera-unit.md)). Both are calibrated 9-axis modules that cost far more than a single ST **ISM330DHCX** on Adafruit's 6-DoF breakout (Adafruit guide: https://learn.adafruit.com/lsm6dsox-and-ism330dhc-6-dof-imu; Arduino library `adafruit/Adafruit_LSM6DS`, reference only, no code taken). This plan adds the breakout as an alternative to the TM210 on the Pico. No code yet.

Background: the sister IMU repo (`rjl11/IMU`) chose the ISM330DHCX for a cube of three chips averaged together, against the ASM330LHH, ICM-45686 and LSM6DSV16X, then went on hold on cost on 2026-11-28 (a ready-made TM171 was cheaper than a small batch of its boards). Its selection notes (gyro noise about 4× below the TM210's measured x/y, 25 µs timestamps, no external clock input) carry over; the averaging does not.

Datasheet: `docs/datasheets/ISM330DHCX.pdf`. Figures below are typical values from its Table 2 unless marked.

Decisions (user, 2026-12-10):
- **Bus:** I2C0 on GP0 / GP1, the TM210's UART0 pins and connector, INT1 on GP26. A unit has the TM210 **or** the ISM330DHCX; the firmware finds which at boot.
- **No magnetometer** with the ISM330DHCX: INSLIB runs without one (section "Without a magnetometer").
- **Scope:** the Pico's roof IMU only. The front unit's TM171, the Teensy port ([teensy41-aio-port.md](teensy41-aio-port.md)) and several boards averaged are out of scope.

Related: [imu-auto-calibration.md](imu-auto-calibration.md) (the background calibration it relies on), [rp2350-feasibility.md](rp2350-feasibility.md) (pin table), [sd-card-logging.md](sd-card-logging.md) (GP26 / GP27 were kept free there), [inslib-nav-suite.md](inslib-nav-suite.md), [imu-adis16465-vs-tm210.md](imu-adis16465-vs-tm210.md) (the other alternative evaluated).

## Against the TM210

| | TM210 (measured, [imu-tm210.md](imu-tm210.md)) | ISM330DHCX (datasheet, typ / max) |
|---|---|---|
| Gyro noise density | 1.4–4.0e-4 rad/s/√Hz (x/y about twice z) | 5 / 8 mdps/√Hz = 8.7e-5 / 1.4e-4 rad/s/√Hz |
| Accel noise density | 143 µg/√Hz | 60 / 100 µg/√Hz |
| Gyro zero-rate level | factory calibrated | ±1 dps (±3 max), not calibrated |
| Gyro bias vs temperature | ±0.004 °/s/°C (datasheet) | ±0.005 °/s/°C (±0.015 max) |
| Accel zero-g offset | factory calibrated | ±10 mg (±65 max) |
| Accel offset vs temperature | – | ±0.1 mg/°C (±0.5 max) |
| Sensitivity tolerance | factory calibrated | ±2 %, ±0.007 %/°C (gyro) |
| Range | ±10 g, ±1000 °/s | ±2 to ±16 g, ±125 to ±4000 °/s |
| Rate | 800 Hz | 833 Hz (ODR steps 12.5 to 6667 Hz) |
| Magnetometer | yes | no |
| Interface | UART 921600, calibrated stream | I2C (400 kHz, 1 MHz Fast-mode Plus) or SPI 10 MHz; 3 KB FIFO with timestamps |
| Temperature range | calibrated at 22.5 °C only | –40 to +105 °C |

The chip's white noise is lower, but its biases and scale factors arrive uncalibrated and its turn-on bias spread is large, so the background calibration ([imu-auto-calibration.md](imu-auto-calibration.md)) and INSLIB's bias states carry more of the load. Whether it beats the TM210 in a GNSS outage is the question for phase 4, not something to assume.

## Hardware
Adafruit ISM330DHCX breakout (product 4502; check the number when ordering): VIN 3–5 V into an onboard 3.3 V regulator, level-shifted SDA / SCL / SPI pins, 10 kΩ pull-ups on SDA and SCL, STEMMA QT connectors, INT1 and INT2 brought out. I2C address 0x6A, or 0x6B with DO pulled high or its solder jumper closed.

Wiring to the Pico, on the TM210's connector plus one wire:

| Breakout | Pico | Note |
|---|---|---|
| VIN | 5 V of the IMU connector | the TM210 takes 5 V too |
| GND | GND | |
| SDA | GP0 | I2C0 SDA (UART0 TX for the TM210) |
| SCL | GP1 | I2C0 SCL (UART0 RX for the TM210) |
| INT1 | GP26 | FIFO watermark; GP27 stays free |

When this is built, `firmware/app/board_pins.h` gets `PIN_ISM330_I2C i2c0`, `PIN_ISM330_SDA 0`, `PIN_ISM330_SCL 1`, `PIN_ISM330_INT 26` and `ISM330_I2C_HZ`; the header comment, `docs/wiring.svg` (`firmware/tools/wiring_svg.py`) and the pin table in [rp2350-feasibility.md](rp2350-feasibility.md) change with it. GP26 is no longer free as an ADC input then ([sd-card-logging.md](sd-card-logging.md)).

Mount the breakout rigidly, as the TM210. The axis directions on the board's silk are to be confirmed on the bench: the IMU repo found the datasheet's axis sketch and its pin-1 drawing hard to reconcile.

## Which IMU is fitted (boot)
GP0 / GP1 are either UART0 or I2C0. The TM210 drives GP1 (its TX) push-pull, so the Pico must not run I2C on it while a TM210 is there:

1. UART first: listen about 200 ms on GP1. Any traffic means a TM210 (it streams once configured, at whatever baud): the TM210 driver runs as today.
2. GP1 silent: switch GP0 / GP1 to I2C0 and read `WHO_AM_I` (0Fh, fixed 6Bh) at 0x6A, then 0x6B. A match: the ISM330DHCX driver runs.
3. Neither: back to the TM210's detect and listen states (they also cover a TM210 that streams nothing yet), and try step 2 again on each round.

The choice holds until reboot, as the receiver's does in `gnss_rx.c`. The status report, `/status.json` and the SD log's `CONFIG` record name the IMU.

## Chip configuration (core 0, at every boot)
Written after a software reset and read back; a mismatch is an error state, as the TM210's.

- `CTRL3_C` (12h): `SW_RESET`, wait for it to clear; then `BDU` = 1, `IF_INC` = 1.
- `CTRL9_XL` (18h): `DEVICE_CONF` = 1. The datasheet's connection notes ask for it on either interface. `I2C_disable` (`CTRL4_C`, 13h) stays 0.
- `CTRL1_XL` (10h): 833 Hz, ±8 g (0.244 mg/LSB). `CTRL2_G` (11h): 833 Hz, ±1000 dps (35 mdps/LSB). Both in high-performance mode, where the noise figures above hold.
- Digital filters: gyro LPF1 and accel LPF2 bandwidths chosen from the datasheet's tables in phase 1, near ODR/4 as a start; the TM210's raw object is unfiltered at 800 Hz, so compare the vibration spectrum (vibration check in [imu-tm210.md](imu-tm210.md)) before settling.
- `CTRL10_C` (19h): `TIMESTAMP_EN`. The timestamp counts in 25 µs steps on the chip's own oscillator; `INTERNAL_FREQ_FINE` (63h) gives the true step (`TS_Res = 1 / (40000 + 0.0015 × FREQ_FINE × 40000)`) and the true ODR.
- FIFO (`FIFO_CTRL1–4`, 07h–0Ah): continuous mode, gyro and accel batched at 833 Hz, the timestamp with every batch, the temperature at a low rate (it feeds the gyro bias vs temperature fit), compression off. Watermark about 4 sample sets (about 5 ms); `INT1_CTRL` (0Dh) routes the watermark to INT1.

## Reading the FIFO
- INT1's rising edge is timestamped in a GPIO handler in SRAM (`time_us_64()`), as the BMP581's INT is.
- The main loop sees the edge and starts a **non-blocking DMA read** on I2C0: `FIFO_STATUS1/2` (3Ah) for the word count, then the FIFO words from `FIFO_DATA_OUT_TAG` (78h), 7 bytes each (a tag byte and six data bytes), and finishes it in a later pass. No blocking I2C call on core 0: a 5 ms batch is about 70 bytes, about 1.8 ms on the wire at 400 kHz. I2C timeouts as in `drivers/bmp581`, so a stuck bus can't hang core 0; a bus fault resets the peripheral and re-probes.
- Load: about 833 × 2 words × 7 B ≈ 12 kB/s plus timestamps and framing, roughly a third of 400 kHz. Start at 400 kHz; try 1 MHz on the bench (Fast-mode Plus is in the datasheet, but the breakout's level shifter and 10 kΩ pull-ups may not allow it).
- Decode the words in order: a timestamp word starts a batch, then one gyro and one accel word per sample set; temperature words when present. Count FIFO overruns (`FIFO_OVR`), unexpected tags, and samples missing a partner.
- Push one sample per gyro + accel pair onto the core 0 → core 1 queue, as the TM210 does.

## Timestamps
- Unwrap the chip's 32-bit timestamp (25 µs steps wrap after about 30 h) to 64 bits; `dt_s` from chip time scaled by `TS_Res`, as the TM210 driver uses its own clock.
- Map chip time to the Pico clock with the TM210's method (offset = minimum of edge time minus the chip time of the batch's last sample over a sliding window, plus drift). Factor that estimator out of `core/drivers/tm210/tm210.c` into a small shared core helper so both drivers use the same code and host test.
- Gaps: dt above 2 × 1.2 ms, and backwards steps, counted as for the TM210.

## Units and frame
- Gyro: counts × 35 mdps/LSB → rad/s. Accel: counts × 0.244 mg/LSB × 9.80665 → m/s². INSLIB wants specific force (level and still: `(0, 0, −9.81)` in FRD); the ISM330DHCX reads +1 g on the axis pointing up, which is specific force already, unlike the TM210's gravity vector. Confirm on the bench.
- Chip axes to FRD by a fixed sign/axis map in the driver, expected `(x, −y, −z)` if the chip is x forward, y left, z up. Confirmed by tilting (phase 2), as was done for the TM210.
- The mounting on the vehicle stays in the web settings (`mount_rpy_deg`), unchanged.
- `mag_new` is never set.

## Code layout
Following [../firmware/CLAUDE.md](../firmware/CLAUDE.md) (core platform-free, Pico glue in `firmware/drivers/`):

- `firmware/core/drivers/ism330/ism330_fifo.c/.h`: the register map and target configuration table, the FIFO word decoder (tags, samples, timestamps, temperature), unit and frame conversion, timestamp unwrap. No SDK calls; host test `firmware/tools/test_ism330_fifo.c` on synthetic FIFO bytes, then on bytes captured on the bench.
- `firmware/drivers/ism330dhcx/`: a Pico SDK library after `drivers/bmp581`: I2C0 with DMA, the INT1 handler in SRAM, the boot state machine (probe, reset, configure, read back, RUN; LOST and re-probe after 50 ms without a watermark). The handler is on the RAM path, so `check_ram_path.py` must stay clean.
- **A generic IMU sample.** `tm210_sample_t` and `tm210_stats_t` are used by `ins_glue.c`, `imu_calib.c`, `main.c` and their tests; `imu_calib_poll()` and its identity check take the `tm210_t` itself. Add `core/imu_types.h` with `imu_sample_t` (the same fields) and `imu_info_t` (IMU type, running, temperature, rate, an identity for the calibration record), keep `tm210_sample_t` as an alias, and change `glue_imu_to_nav()`, `imu_calib_push()`, `imu_calib_correct()` and `imu_calib_poll()` to the generic types. Do this first, as its own commit, with the TM210 unchanged on the bench.
- `main.c`: one roof-IMU facade that polls whichever driver the boot chose. `imu_source.c` is unchanged: "roof" means whichever roof IMU, so the front unit's TM171 can still stand in.
- `firmware/MODULES.md` and the drivers list in `firmware/CLAUDE.md` get their entries with the code.

## 800 Hz assumptions
`nav_filter.c` already takes `dt_s` from each sample, so the filter runs at 833 Hz as it is (about 4 % more strapdown work). Grep for fixed 800 Hz figures and fix them with the driver: the 50 ms = 40 samples note in `nav_filter.c`, chunk sizes and rates in `imu_calib*`, `noise_push()` in `main.c`, the core 1 queue depth, gap thresholds, the rate checks in the status report, and `field_log.py` / `log_rec` if they assume a rate.

## INSLIB parameters
Per-IMU defaults in `firmware/core/app_config.h`, `APP_ISM330_*`, picked by `nav_params.c` by IMU type (as it already treats the TM171). Start values from the datasheet, **estimates, not yet measured**:

| Parameter | Start value | From |
|---|---|---|
| `gyr.Qll_diag` | 7.6e-9 (rad/s)²/Hz | (5 mdps/√Hz)²; use 2e-8 (the 8 mdps max) until measured |
| `acc.Qll_diag` | 3.5e-7 (m/s²)²/Hz | (60 µg/√Hz × 9.81)²; 9.6e-7 at the 100 µg max |
| `gyr_bias_pred_stddev_rps_sqrts` | 7e-7 | the TM210's field value; temperature drift is similar |
| `acc_bias_pred_stddev_mps2_sqrts` | 3e-5 | the TM210's |
| Initial gyro bias sigma | ≥ 1 dps until the first calibration | zero-rate level ±1 dps typ |
| Initial accel bias sigma | ≥ 10 mg until the first calibration | zero-g level ±10 mg typ |

Noise values saved from the web page were measured on the TM210; they don't apply to the ISM330DHCX until its own Allan run. The simplest rule: with the ISM330DHCX fitted, `nav_params.c` uses the `APP_ISM330_*` values and the page shows them read-only, until phase 3 decides whether the page needs one set per IMU.

## Calibration
The TM210 is calibrated at the factory; this chip is not (bias ±1 dps, zero-g ±10 mg, scale ±2 %). The background calibration already learns gyro bias against temperature and the accelerometer from static poses ([imu-auto-calibration.md](imu-auto-calibration.md)). For the ISM330DHCX:

- Temperature from the FIFO's temperature words (or `OUT_TEMP` at 1 Hz) takes the place of the TM210 Status temperature.
- The calibration record (`FLASH_REC_IMUCAL`) carries the IMU type, and its identity check rejects a record made on the other IMU type. The chip has no serial number, so a swapped breakout of the same type is only caught by the existing plausibility gates.
- The gyro scale and misalignment need turns; on the bench, the multi-pose calibration (`external/INSLIB/tools/inslib_imu_calib.py`) from a Pico log at 833 Hz (phase 3).

## Logging
- The SD log's `RAW_IMU` record carries the FIFO bytes as read (instead of the TM210's UART bytes), and `CONFIG` names the IMU type; `firmware/tools/field_log.py` decodes both. Bump `LOG_VERSION`.
- The ISM330DHCX has no USB port of its own, so `tm210_allan_log.py` doesn't apply: Allan and calibration logs come from the Pico (`log on` on USB, or the SD log) and are converted to INSLIB's `imu.csv`. Add that conversion to the existing log tools (`BUILDING.md`, "Log tools") rather than a new script.

## Without a magnetometer
With the ISM330DHCX the web setting `sensor_mag` is ignored and INSLIB gets no magnetometer:
- **Tractor:** heading from the GNSS course once moving, or from the UM982's dual antenna. At standstill after boot the heading is unknown until the first motion (single antenna).
- **Survey pole:** the pole aiding's yaw fix per planted sway still runs ([pole-tilt-aiding.md](pole-tilt-aiding.md)); the magnetometer trust gate and `imu_calib_mag*` sit idle; the first heading waits for the pole to move.
- **UAV:** GNSS course.
The web page hides the magnetometer calibration while the ISM330DHCX is the IMU. A LIS3MDL on the same I2C0 bus is possible later (open item, not planned).

## Status (2026-12-10)
Phase 1's code is written and not yet run on hardware: it builds for the Pico 2 W and the plain Pico 2 with nothing of core 1's or the ISRs' path in flash, and the host tests pass (`test_ism330_fifo.c` included).

- `core/imu_types.h`: `imu_sample_t` (`tm210_sample_t` is now an alias) and `imu_info_t`; `ins_glue.c` and `imu_calib.c` take them instead of the TM210's types. `tm210_info()` fills `imu_info_t` for the TM210.
- `core/drivers/ism330/ism330_fifo.c`: the register table, the FIFO decoder (slots paired by `TAG_CNT`, a slot cut by the end of a read finished by the next, a missing timestamp taken as one nominal period, the 32-bit timestamp unwrapped, a backward step restarting the time base), units and frame, and the chip → Pico clock offset.
- `firmware/drivers/ism330dhcx`: probe, configuration with read-back, the DMA FIFO reads, overrun check once a second, bus recovery and re-configuration on faults or 100 ms without data.
- `app/roof_imu.c`: the boot selection and the one interface `main.c` uses for either IMU; the status line, `/status.json` (`imu.type`, and the ISM330's `odr_hz`, `overruns`, `read_us_max`, `unpaired`, `time_steps`, `reinits`) and the log's `CONFIG` name the IMU.
- `nav_params.c`: with the ISM330DHCX on the roof, no magnetometer and the `APP_ISM330_*` noise figures; `imu_calib` weights its fits with the same figures, and its record's identity is `IMU_ID_ISM330`.
- `board_pins.h` (`PIN_ISM330_*`), `docs/wiring.svg` (a note) and the pin table in [rp2350-feasibility.md](rp2350-feasibility.md).

Where the code differs from the sections above:
- **No INT1 interrupt.** The watermark flag is a level, so the main loop reads INT1 with `gpio_get()` and starts a read while it is high. The clock offset comes from the time each read starts, as the TM210's comes from the packet arrival: the smallest (read start − chip time of the newest sample read) over one to two seconds. No shared-IRQ slot and nothing new on the RAM path.
- **One register read per FIFO word.** Each of the 12 words is read at 78h after a repeated start, all in one DMA transfer, instead of a burst relying on the FIFO address roll-over (not stated in the datasheet). That is about 10 bytes on the wire per word instead of 7, about 56 % of a 400 kHz bus. A burst can be tried on the bench.
- **The clock estimator is not shared with the TM210 driver**: the decoder has its own copy, so the TM210 code is untouched until both are bench-checked.
- **The choice is made once at boot.** No TM210 stream within 200 ms and an ISM330DHCX answering: the ISM330DHCX; otherwise the TM210, with no later I2C probing. A TM210 still booting (3.2 s) is silent for those 200 ms, so its TX may meet a short I2C probe on GP1; the probe runs with 2 mA pads to keep that small.
- **Filters:** accelerometer LPF2 and gyro LPF1 off (the first-stage filters only), closest to the TM210's unfiltered raw object; to be revisited with the vibration check.
- **Logging and Allan runs:** each FIFO read goes into the SD log's `RAW_IMU` record as read (its start time and 12 words); `CONFIG` carries `imu=ISM330DHCX` and `imu_freq_fine=`, so `LOG_VERSION` is unchanged. `field_log.py decode` writes them to `raw_imu.bin`, and `firmware/tools/ism330_to_imu_csv.py` decodes that (slots by `TAG_CNT`, chip time, gaps filled up to 200 ms) into INSLIB's `imu.csv` for `allan_variance.py`. Checked on synthetic data only.
- **Web page:** with the ISM330DHCX `/calib.json` has no magnetometer group, so `calib.html` shows none, and the header names the IMU.

## Phases
1. **Driver.** Generic sample type (TM210 unchanged on the bench), `ism330_fifo.c` with its host test, the Pico driver, the boot selection, the facade in `main.c`, `board_pins.h` and the wiring diagram. Bench: `WHO_AM_I`, 833 ± 10 Hz (from `FREQ_FINE`), no FIFO overruns or gaps in 10 min, I2C at 400 kHz and then 1 MHz, core 0 load and longest pass, `check_ram_path.py` clean. The TM210 still detected and running unchanged on the same connector.
2. **Frame and signs.** Level: acc ≈ (0, 0, −9.81). Nose up: acc_x > 0. Right side down: acc_y < 0. Turning right: gyr_z > 0. Then mark the axes found on the breakout in this plan.
3. **Noise and calibration.** Static Allan run 8–12 h after a 30 min warm-up (`external/INSLIB/tools/allan_variance.py`), logging temperature; a temperature swing for gyro bias vs temperature; the multi-pose calibration. Replace the estimates in `app_config.h` and note the results here.
4. **Vehicle.** The same route logged with the TM210 and then the ISM330DHCX in the same place, both replayed through `firmware/tools/inslib_replay.sh` with GNSS cut for 10 s and 30 s; compare roll, heading and position drift against RTK. Vibration spectrum on the cab roof against the TM210's.

## Verification
- Host tests: `wsl -d Ubuntu -- sh firmware/tools/run_host_tests.sh`, including the new FIFO decoder test and the shared clock-mapping helper on both drivers.
- Build for both boards; `python firmware/tools/check_ram_path.py firmware/build/app.dis` reports nothing.
- The phase checks above, with both IMUs booted on the bench in turn.

## Open
- Does the breakout's level shifter pass 1 MHz I2C cleanly (scope the edges)?
- Axis directions on the silk (phase 2).
- Vibration on the cab roof: the chip's filters against the TM210's unfiltered raw object.
- Temperature drift outdoors, and how quickly the background calibration settles from the ±1 dps turn-on bias.
- A magnetometer (LIS3MDL) for single-antenna heading at standstill, if field use shows the need.
