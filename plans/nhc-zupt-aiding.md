# Non-holonomic and standstill aiding without GNSS

## Context

The question was what can improve the navigation when GNSS is poor or missing, without adding sensors. Two aids cover most of it, and both are about what constrains drift during a dropout:

- **Non-holonomic constraint (NHC):** a wheeled vehicle does not travel sideways or up/down relative to its body, so the body-frame lateral and vertical velocity should be near zero. Without GNSS, the lateral channel is otherwise unobserved, and a roll error leaks gravity into it.
- **Zero-velocity update (ZUPT / ZARU):** when the platform is standing still, velocity is zero and the gyro bias can be re-estimated.

Checked against the code on 2026-11-16, both already exist in INSLIB, so this plan is about turning them on, measuring them and closing the gaps, not about writing new filter code:

| Aid | INSLIB | Firmware now |
|---|---|---|
| NHC, lateral row | `ins_fuse_lateral_constraint()` in `external/INSLIB/src/ins.c`, option `automotive_lateral_constraint` (REQ-NAV-077) in `ins.h` | Not set in `firmware/core/nav_filter.c` (the filter options), so it is **off**. It needs `automotive_mode`, which the firmware sets on a tractor (`course_yaw`, single antenna) |
| NHC, vertical row | Deliberately not implemented (REQ-NAV-077) | n/a |
| Auto ZUPT / ZARU (stillness detector) | `auto_zupt_disable` = false by default, `ins_auto_zupt_active()`, `nav_suite_get_zaru_active()` | On. Static thresholds from `APP_STILL_GYR_STDDEV_DPS` in `firmware/core/app_config.h` (`nav_core1.c:120`) |
| Explicit zero-velocity from a stopped wheel | Input exists as `zero_velocity_update` in `ins_measurements_t` | Not wired. Listed in [wheel-odometry-aiding.md](wheel-odometry-aiding.md) |

INSLIB's own notes say the NHC "needs a mounting calibration first", and that a body-velocity measurement is the same as the NHC with all three axes measured ([optical-flow-aiding.md](optical-flow-aiding.md), step 2). The rotation calibration in [imu-auto-calibration.md](imu-auto-calibration.md) is meant to provide that mounting calibration, so the NHC depends on it being valid for the tractor.

Platforms: the NHC applies to the tractor (and any wheeled car-like platform). It does not apply to a survey pole, a multirotor or a fixed wing; for those, ZUPT (when stopped) is the only one of the two that applies.

## Goal

During a 60 s GNSS dropout on a tractor, reduce the position and heading drift compared with the current build. Gains are not measured on a tractor yet; this plan defines how to measure them. A first replay of a public car drive is under "First replay" below.

## Steps

1. **Check the prerequisite.** On the tractor build, confirm on `calib.html` that the rotation (mounting) calibration is valid and applied at boot. Without it, do not enable the NHC.
2. **Make the NHC switchable.** Add a build default (`APP_NHC_ENABLE`, default off in the first commit) and a web setting appended to `settings.c`, applied live the same way as the other sensor switches. The setting is off until step 4 passes.
3. **Replay with simulated dropouts.** Decode recorded tractor logs with `firmware/tools/field_log.py` (they hold GNSS and the INSLIB output) and run them through `firmware/tools/inslib_replay.c` / `.sh`. Mask GNSS for 60 s windows and run the filter with the NHC off, then on. Compare position error against the masked-away GNSS truth, and the heading error, over at least three drives, both directions. Include straight runs, headland turns and a circle.
   - Until tractor logs exist, the public vehicle drive in [awesome-gins-datasets](https://github.com/i2Nav-WHU/awesome-gins-datasets) can stand in. A first run on the drive INSLIB ships is done ("First replay" below); the four MEMS recordings need a converter (limits in [TODO.md](../TODO.md)). The values in step 4 still come from our own drives.
4. **Tune the three INSLIB knobs** from the replay, not by guess: `automotive_lateral_stddev_mps` (set above the residual's scatter, per the INSLIB note), `automotive_lateral_max_yaw_rate` (side slip breaks the assumption in fast turns) and `automotive_lateral_after_sec` (it should stay off while GNSS is live). Record the chosen values in the table below.
5. **Check ZUPT on standstill.** In the same logs, confirm the auto-ZUPT/ZARU flag arms during the standstills the driving program already includes, and does not arm while moving (the INSLIB notes warn about mid-flight arming, so check it on the log's speed). If it does not arm reliably, tune `APP_STILL_*` in `app_config.h`; do not add a new detector.
6. **Wire the wheel stop as a zero-velocity input.** When the wheel has no pulses for a set time and the IMU is still, send a zero-velocity measurement. This is the input already listed in [wheel-odometry-aiding.md](wheel-odometry-aiding.md). It is a separate change and waits for that plan's pulse input.
7. **Decide.** If the replay shows a drift gain in every dropout case, turn the NHC on by default for the tractor build. If the gain is marginal, keep it as an option and say so in the plan.
8. **Optional: expect the side slip instead of zero** (added 2026-12-26, no code). The constraint takes the lateral velocity at the IMU as zero. In truth it is `d · ω_z + ψ · u − K · u · f_y`: the IMU's distance ahead of the rear axle, the mounting yaw, and tyre slip in turns and on side slopes. The terms, their signs and how they are learned are in [wheel-odometry-aiding.md](wheel-odometry-aiding.md) ("Optional: side slip under lateral load"; the idea of a learned slip coefficient is from [Eagleye](https://github.com/MapIV/eagleye)).
   - **Test:** repeat the replay of step 3 with the expected value in place of zero, first with `d` and `ψ` only, then with `K`, including runs along a side slope. Keep each term only if it lowers the cross-track error.
   - **Code:** a small change in our INSLIB fork: `ins_fuse_lateral_constraint()` takes the expected lateral velocity as an input and uses `v_b[1]` minus it as the residual.
   - **Antenna modes:** `K` can only be learned with the dual-antenna heading, but the constraint needs `automotive_mode`, which is on in single-antenna mode only. So either a `K` learned earlier with two antennas is used in single-antenna mode, or in dual-antenna mode the lateral velocity goes in through the body-velocity input, which also makes the constraint stand down.

## First replay: INSLIB's car drive (2026-12-26)

`external/INSLIB/datasets/kfgins/` (Leador A15, RTK positions, synthetic GNSS velocity, eleven 61 s outages, 350–760 m travelled in each) through INSLIB's `tools/replay.c`. Error: 3D position when GNSS returns.

| IMU data | NHC off, mean / max | NHC on, mean / max |
|---|---|---|
| As recorded (fibre-optic IMU) | 0.72 / 1.09 m | 1.48 / 7.15 m |
| With TM210-level noise added, 3 noise seeds (33 outages) | 37.8 / 91.5 m | 12.5 / 43.4 m |

With the noise added, the NHC lowered the error in 32 of the 33 outages. With the IMU as recorded it made the mean worse, mostly in the first two outages (7.15 and 3.74 m); probably real side velocity that such a good IMU would otherwise not turn into drift (not checked).

**Added noise:** gyro ARW 1.25 / 1.25 / 0.48 °/√h and accelerometer 143 µg/√Hz (bench Allan), gyro bias walk 3e-6 rad/s/√s (the temperature estimate in [TODO.md](../TODO.md)), accelerometer bias walk 3e-5 m/s²/√s, start biases of 0.02 °/s and 2 mg (1 σ, assumed). Filter PSDs as in `app_config.h`, except the gyro bias walk, set to the added 3e-6. Auto-ZUPT off, chi² gate off, unlimited dead reckoning, covariance prediction at 200 Hz.

Sweeps on the same 33 outages, one setting changed at a time:

| Mounting yaw error | mean / max | | Lateral sigma | mean / max |
|---|---|---|---|---|
| 0 (1.283° set) | 12.5 / 43.4 m | | 0.05 m/s | 11.0 / 33.9 m |
| −0.5° / +0.5° | 14.1 / 46.9 m, 14.8 / 40.5 m | | 0.1 m/s (INSLIB default) | 12.5 / 43.4 m |
| −1° / +1° | 18.0 / 51.0 m, 18.6 / 43.7 m | | 0.2 / 0.5 / 1.0 m/s | 14.6 / 50.8 m, 17.3 / 54.5 m, 19.9 / 55.4 m |

What it suggests:
- The NHC is worth enabling with a TM210-class IMU, even with a mounting yaw error of 1°. Aim for 0.5° or better.
- Start step 4 from INSLIB's default sigma of 0.1 m/s. 0.05 was a little better here, but a tractor slips more than a car on asphalt.

Limits: a car at road speed, simulated noise, no engine vibration or scale factor and axis errors, no side slopes. It says nothing about side slip in a field, so steps 3 and 4 still need our own drives.

## Tuning record

| Setting | Value | Source |
|---|---|---|
| `automotive_lateral_stddev_mps` | not yet set | step 4 |
| `automotive_lateral_max_yaw_rate` | not yet set | step 4 |
| `automotive_lateral_after_sec` | not yet set | step 4 |

## Other sensors considered (not planned yet)

These came up in the same review. Each needs its own plan before work starts.

| Sensor | Platform | Why |
|---|---|---|
| Downward ToF or 1D lidar | UAV | Absolute height for the flow scale; the barometer drifts with weather |
| Tractor CAN bus (ISO 11783) | Tractor | Wheel and radar speed, steering angle from the tractor's ECUs. Steering angle is deliberately not fused ([wheel-odometry-aiding.md](wheel-odometry-aiding.md)); revisit only with a reason |
| Airspeed (pitot or differential pressure) | Fixed wing | Speed through the air, the main velocity aid without GNSS |
| UWB ranging with fixed anchors | Any | Local position where GNSS is blocked; needs site setup |
| Second, cheaper IMU | Any | Redundancy and a check on the TM210 |
| Stereo or visual-inertial odometry | UAV, tractor | Metric scale and landmark tracking on a second OV9281 (one is bought so far); more Pi CPU and calibration |

## Open questions

- Is the rotation calibration on the tractor good enough for the NHC? The car replay lost little at 0.5° of yaw error and about half as much again at 1°; the tractor's own mounting error still needs a figure.
- Does the tractor's log set include standstills of at least a minute (the driving program in [wheel-odometry-aiding.md](wheel-odometry-aiding.md) asks for them)?
- Does side slip matter at tractor speeds? Unknown until there are dual-antenna logs from a side slope (step 8).

## Related plans

- [inslib-nav-suite.md](inslib-nav-suite.md): the filter that hosts both aids
- [wheel-odometry-aiding.md](wheel-odometry-aiding.md): the body-velocity input and the wheel-stop zero-velocity input
- [optical-flow-aiding.md](optical-flow-aiding.md): the body-velocity input, step 2
- [imu-auto-calibration.md](imu-auto-calibration.md): the mounting calibration the NHC relies on
- [pole-tilt-aiding.md](pole-tilt-aiding.md): the planted-pole aid, a separate form of standstill aiding
