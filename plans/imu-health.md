# IMU health monitor

## Context

The firmware counts IMU transport faults (`roof_imu_errors()`, `roof_imu_gaps()`, `imu_age_ms` / `imu_lost` in the position report) but does not judge the **data**: a saturated axis, a gyro that is off by degrees per second at standstill, a gravity norm that is wrong, engine vibration, or an IMU that is alive but stuck all pass as "running". INSLIB then trusts them. The TM210 already showed a failure of this kind (it stopped answering Setting requests while it kept streaming, `TODO.md`, 2026-11-14), and the ISM330DHCX ([imu-ism330dhcx.md](imu-ism330dhcx.md)) arrives uncalibrated with a large turn-on bias spread, so a check that says "this IMU is fit to navigate with" matters more there.

Source of the idea: [`localization_zoo`](https://github.com/rsasaki0109/localization_zoo) (MIT), `papers/imu_motion_health` (about 1,900 lines of C++ with doubles and `std::`, so not reusable as is; read for its logic and thresholds only). Its defaults were tuned on wearable and fall datasets (CGU-BES, UCI HAR, BROAD), **not on a tractor, a pole or a UAV**; every threshold below is a starting value to be replaced by figures from our own logs. Its other parts were checked and left out: the LiDAR methods, the dead-reckoning ESKF (weaker than INSLIB), the CNN aids (need our own training data) and VQF (INSLIB has its attitude).

Related: [imu-tm210.md](imu-tm210.md), [imu-tm210-config.md](imu-tm210-config.md), [imu-ism330dhcx.md](imu-ism330dhcx.md), [imu-auto-calibration.md](imu-auto-calibration.md) (owns the stillness detector and the stored calibration), [nhc-zupt-aiding.md](nhc-zupt-aiding.md) (step 5 checks the ZUPT / ZARU gates this plan also looks at), [front-camera-unit.md](front-camera-unit.md) (the TM171 backup IMU and its switch, `core/imu_source.c`), [web-config-server.md](web-config-server.md).

## Goal

A small platform-free C module in `firmware/core/` that takes the raw roof IMU samples and reports one state, **ok / degraded / bad**, with a list of named reasons, on the web status page and in `/status.json`. In the first version it only **reports**; it changes no filter input. What it should do about a bad IMU (feed the TM171 backup switch, tell INSLIB to drop to mode NONE) is decided from logs in the last step.

## What it checks

Each check is cheap (a few float operations per sample on core 0, no heap), and each is a separate reason so the page says why.

| Check | Idea from the SDK | Our version |
|---|---|---|
| **Startup quality** | Static window: gyro std, accel-norm std and gravity norm within limits before the startup bias is "trusted" | At boot and at every still run: gyro mean (bias) and accel norm against the IMU's own figures. The gravity norm should be about 9.8 m/s²; a miss means a bad accelerometer scale or a bad calibration set. Reuse the stillness detector of `imu_calib.c`, do not write a second one |
| **Saturation** | Gyro and accel at the full-scale threshold | Per axis, counted at the configured range. TM210 ±10 g / ±1000 °/s; the ISM330DHCX range as the driver sets it (check `drivers/ism330dhcx`). A tractor on a hard bump may reach 10 g, so this is a counter, not an alarm by itself |
| **Stuck or flat-lined** | (not in the SDK) | Several seconds of exactly identical samples, or zero variance while the other IMU or GNSS says the unit moves. The failure the TM210 showed |
| **Gaps / lost samples** | Gap and non-finite diagnostics | Already counted (`roof_imu_gaps`, `errors`); only fold them into the state and add a rate per minute |
| **Gyro bias jump at standstill** | Stationary gyro residual above 0.25 rad/s for 0.05 s | 0.25 rad/s is 14 °/s, a gross failure. Ours compares the still gyro mean with the stored bias at a much tighter gate, from the Allan figures ([imu-tm210.md](imu-tm210.md), "INSLIB noise parameters") and the temperature-bias figure in `TODO.md`. The gate value is set from logs |
| **Vibration level** | Rolling accel RMS over 20 samples | Accel-norm deviation RMS over 1 s while the wheel speed or GNSS speed is steady. Informational: engine vibration on the tractor and motors on the UAV (the UAV already can't use "still", [imu-auto-calibration.md](imu-auto-calibration.md)), so it feeds a "noisy" note, not a failure |
| **Temperature** | (not in the SDK) | The TM210 Status temperature and the ISM330DHCX's own sensor against the calibration's temperature, a note when the bias model is out of its range ([imu-tm210.md](imu-tm210.md), "Calibration steps") |

The SDK's impact, fall and tilt events are left out: they target wearables. A rollover on a tractor is a separate question and not part of this plan.

## ZARU lesson to check, not to copy

The SDK found that learning the gyro bias while "still" absorbs slow real rotation: its learned bias kept the stationary gate open, and a per-sample update gave 26.8° inclination error on BROAD against 9.6° with two safeguards (a gain scaled by sample interval, and 1.5 s of stationarity before learning); selected on odd trials, held-out even trials improved from 24.5° to 9.9°. It is a wearable result, not a tractor one. What to do: look in INSLIB (`ins_auto_zupt_active()`, `nav_suite_get_zaru_active()`) and in the `APP_STILL_*` thresholds for the same two safeguards, and replay a log with a slow turn on a headland. That is step 5 of [nhc-zupt-aiding.md](nhc-zupt-aiding.md); this plan only adds the question there.

## Design

- **Files:** `firmware/core/imu_health.c/.h` (platform-free, shared with the Teensy port, no Pico header), host test `firmware/tools/test_imu_health.c` in `run_host_tests.sh`. Plain C, `float`, fixed arrays, no heap.
- **Input:** `imu_sample_t` and `imu_info_t` from `core/imu_types.h` (already in INSLIB's frame and units, already both IMUs), plus a "still" flag from `imu_calib` and the speed from the position output. The module never touches the filter or core 1.
- **Where it runs:** core 0, next to the calibration, fed from the same sample stream. If it does not fit the core 0 idle budget (the load meter in `TODO.md`, 45 µs idle pass), run it on every 8th sample.
- **Output:** one struct (`state`, a reason bit mask, the last few measured values), read by `main.c` for `/status.json` (an `imu_health` object next to `imu`) and the status page. Thresholds in `app_config.h` with the figures' sources in comments, per IMU type as the noise figures already are.
- **Per IMU:** one set of limits for the TM210, one for the ISM330DHCX; the TM171 backup IMU gets the same check later through the same input type.

## Steps

1. **Collect the figures.** From existing field logs (`firmware/tools/field_log.py`, [BUILDING.md](../BUILDING.md), "Log tools") and the bench logs of both IMUs: still gyro mean and std, accel norm and its std, vibration RMS while driving, and the saturation counts. No code. Set the first thresholds from them and record them in a table in this plan.
2. **Write the module and its host test.** Synthetic cases: a clean static stream (ok), a stream with a gravity-norm error, a saturated axis, a flat-lined stream, a gap burst, a gyro offset at standstill, vibration added to a moving stream. Run `wsl -d Ubuntu -- sh firmware/tools/run_host_tests.sh`.
3. **Replay the logs through it** as a host tool (the same way `inslib_replay` runs): it must say ok on every healthy log and name the reason on a log with a known fault. Include the ISM330DHCX bench logs once its phase 1 has run on hardware.
4. **Wire the report.** Call it from `main.c` on core 0, add the `/status.json` object and a line on the status page. Check with `check_ram_path.py` that nothing new is reachable from core 1 (the module is core 0 only, so the report should be empty).
5. **Run it** for a night on the bench and for a drive; note false alarms and count how often each reason fires.
6. **Decide the action.** From the false-alarm count, choose what a "bad" state does: leave it a report, count it towards the TM171 backup switch, or drop INSLIB to mode NONE. Any action that changes the filter or the IMU source gets its own commit and its own replay check.

## Verification

- Host tests pass, including every synthetic fault above.
- No false "degraded" or "bad" in a night of stationary data and in a drive on each IMU.
- The TM210 lock-up (alive but not answering Setting) is reproduced or replayed and does not hide behind "running".
- Core 0 idle pass does not grow beyond the figure in `TODO.md`.

## Open questions

- What range the ISM330DHCX driver sets, and so the saturation limits.
- Whether the TM210's Status packet gives a fault flag the module can use instead of a derived check.
- How the tractor's own vibration spectrum looks at 800 Hz: the SDK's 1 m/s² RMS gate is a wearable figure and may fire all the time on an engine.
- Whether the health state should be visible in `$PAOGI` or the BLE status for SW Maps. Not planned; web page only for now.
