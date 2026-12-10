# Dead reckoning through GNSS outages

## Context

How far does the position drift when GNSS is lost (tree lines, buildings, a bridge), and what buys the most: a better IMU, or a measured speed? This note compares four IMUs and five aiding cases for outages of 1–60 s. Written 2026-12-10 from an error model, not from replays: **every figure is an estimate.** The replay tests in [nhc-zupt-aiding.md](nhc-zupt-aiding.md) and [wheel-odometry-aiding.md](wheel-odometry-aiding.md) are what will measure it.

The IMUs:

- **TM210:** the current roof IMU, with the figures measured on the bench ([imu-tm210.md](imu-tm210.md)).
- **1 × ISM330DHCX:** the cheaper alternative roof IMU ([imu-ism330dhcx.md](imu-ism330dhcx.md); `docs/datasheets/ISM330DHCX.pdf`).
- **3 × ISM330DHCX averaged:** the three-chip cube of the IMU sub-project (on hold since 2026-11-28 for cost; its selection note is `docs/imu-selection.md` in the IMU repo).
- **Murata SCH16T-K01:** a single high-end industrial MEMS IMU, factory calibrated over temperature (`docs/datasheets/SCH16T-K01.pdf`, Doc. No. 11624 Rev. 6, the short version).

The model is `firmware/tools/dead_reckoning_model.py`: change an input there and rerun it to regenerate the tables.

## Result in short

- **Without a speed measurement the IMU decides everything.** At 60 s free-inertial: TM210 32 m, one ISM330DHCX 9 m, three averaged 5.5 m, SCH16T 1.9 m. Up to about 10 s all four are close, because the velocity error the filter already has at loss (0.02 m/s) dominates.
- **The NHC alone helps little** (about 30 % at 60 s), because INSLIB constrains only the sideways direction; the forward direction still drifts free-inertially from pitch error.
- **With a measured speed the IMU hardly matters.** With optical flow, wheel pulses or both, all four IMUs give the same figures to two digits: 1.8–3.8 m at 60 s. The IMU's heading drift adds at most 12 cm (TM210) in 60 s. The error then comes from the speed scale, the camera yaw, sideslip and the heading at loss.
- **Flow plus wheel pulses** is only about 5 % more accurate than flow alone. The gain is availability: the wheel covers when dust, crop or darkness blind the camera, and flow sees wheel slip.
- **So, for the tractor:** a measured speed buys more than any IMU upgrade. With flow, the TM210 does as well as the SCH16T free-inertial (both 1.9 m at 60 s), for a fraction of the price. A better IMU pays off where there is no speed to measure: the survey pole and the UAV, and the tractor when both flow and wheel are out.

## Assumptions

Horizontal position error, 1 sigma, from the moment GNSS is lost, on a straight run at **3 m/s** (about 11 km/h), starting from a converged RTK GNSS/INS solution.

| Input | Value | Basis |
|---|---|---|
| Velocity error at loss | 0.02 m/s per axis | converged RTK-aided filter, estimate |
| Heading error at loss | 0.1° | single antenna, heading from GNSS course, estimate |
| Residual biases at loss | equal to each sensor's bias instability | the filter can't resolve them better; tilt and accelerometer bias cancel at loss |
| Sideslip the NHC holds at zero | 0.02 m/s | estimate; more on side slopes or with a pulling implement |
| Flow scale error | 1 % | learned against RTK with the TF-Luna height ([front-camera-unit.md](front-camera-unit.md)), estimate |
| Flow camera yaw error | 0.2° | mounting calibration residual, estimate |
| Flow speed noise | 0.02 m/s per 10 Hz sample | estimate |
| Wheel scale error | 2 % | learned value held through the outage while slip changes; 10–20 % slip in tillage would make it several times worse ([wheel-odometry-aiding.md](wheel-odometry-aiding.md)) |

IMU figures (typical; the TM210 from the bench Allan runs, the others from their datasheets):

| | TM210 | 1 × ISM330DHCX | 3 × ISM330DHCX | SCH16T-K01 |
|---|---|---|---|---|
| Gyro angular random walk, °/√h | 1.25 x/y, 0.48 z | 0.21 | 0.12 | 0.015 x/y, 0.025 z |
| Gyro bias instability, °/h | 1.7 (upper bound 1.4–2) | 3 | 1.7 | 0.3 |
| Accelerometer noise, µg/√Hz | 143 | 60 | 35 | 82 |
| Accelerometer bias instability, mg | 0.04 | 0.05 (assumed; not in the datasheet) | 0.03 | 0.015 |
| Temperature calibration | factory | none | none | factory |

The three averaged chips assume uncorrelated errors (each figure ÷ √3).

Error terms, each axis, added as a root sum of squares:

- **Free-inertial:** accelerometer bias ½·b·t², velocity random walk, tilt from gyro bias g·ε·t³/6 and from angular random walk g·N·√(t⁵/20), and the velocity error at loss.
- **Heading (cross-track):** v·(ε_z·t²/2 + N_z·√(t³/3)) from the z gyro, plus v·ψ₀·t from the heading at loss in the aided cases. A free-inertial solution holds its velocity in the navigation frame, so the heading at loss only matters there when the vehicle turns.
- **NHC:** cross-track from heading and sideslip; along-track still free-inertial.
- **Flow:** along-track from the scale and the noise, cross-track from heading and the camera yaw.
- **Wheel + NHC:** along-track from the scale, cross-track from heading and sideslip.
- **Flow + wheel:** both speeds weighted by their scale errors (0.9 % together), cross-track as for flow.

Not modelled: vibration, gyro and accelerometer scale factor and misalignment (a little more for every IMU, same ranking), turns, temperature change during the outage (for the uncalibrated ISM330DHCX, 0.1 °C/min adds about as much again as its bias instability), and vertical error.

## Tables

### Free-inertial (the current build: NHC off, no flow or wheel speed)

| IMU | 1 s | 2 s | 5 s | 10 s | 20 s | 30 s | 60 s |
|---|---|---|---|---|---|---|---|
| TM210 | 2.8 cm | 5.7 cm | 16 cm | 46 cm | 2.1 m | 5.7 m | **32 m** |
| 1 × ISM330DHCX | 2.8 cm | 5.7 cm | 14 cm | 29 cm | 73 cm | 1.6 m | **9.2 m** |
| 3 × ISM330DHCX averaged | 2.8 cm | 5.7 cm | 14 cm | 29 cm | 62 cm | 1.1 m | **5.5 m** |
| SCH16T-K01 | 2.8 cm | 5.7 cm | 14 cm | 28 cm | 57 cm | 87 cm | **1.9 m** |

The TM210's 32 m is mostly its gyro noise: 1.25 °/√h tilts it about 0.16° in 60 s, and gravity through that tilt gives about 22 m.

### NHC (INSLIB's lateral row, [nhc-zupt-aiding.md](nhc-zupt-aiding.md))

| IMU | 1 s | 2 s | 5 s | 10 s | 20 s | 30 s | 60 s |
|---|---|---|---|---|---|---|---|
| TM210 | 2.9 cm | 5.8 cm | 15 cm | 38 cm | 1.5 m | 4.0 m | **23 m** |
| 1 × ISM330DHCX | 2.9 cm | 5.8 cm | 14 cm | 29 cm | 66 cm | 1.3 m | **6.6 m** |
| 3 × ISM330DHCX averaged | 2.9 cm | 5.8 cm | 14 cm | 29 cm | 60 cm | 1.0 m | **4.1 m** |
| SCH16T-K01 | 2.9 cm | 5.8 cm | 14 cm | 29 cm | 58 cm | 87 cm | **1.9 m** |

### With a measured speed (the same for all four IMUs)

| Aiding | 1 s | 2 s | 5 s | 10 s | 20 s | 30 s | 60 s |
|---|---|---|---|---|---|---|---|
| Optical flow, front camera unit ([optical-flow-aiding.md](optical-flow-aiding.md)) | 3.3 cm | 6.6 cm | 16 cm | 32 cm | 65 cm | 97 cm | **1.9 m** |
| Wheel pulses + NHC ([wheel-odometry-aiding.md](wheel-odometry-aiding.md)) | 6.3 cm | 13 cm | 32 cm | 63 cm | 1.3 m | 1.9 m | **3.8 m** |
| Optical flow + wheel pulses | 3.1 cm | 6.0 cm | 15 cm | 29 cm | 59 cm | 88 cm | **1.8 m** |

At 60 s with flow: about 1.6–1.8 m along the track from the scale, 0.6 m sideways from the camera yaw and 0.3 m from the heading at loss. With the wheel and NHC, the sideslip alone gives 1.2 m sideways.

## What would lower it

- **A better speed scale.** It sets the along-track error with flow or wheel. A radar ground-speed signal on the ISO 11786 socket at about 0.5 % would bring 60 s to roughly 1 m.
- **The camera yaw and the heading at loss.** They set the cross-track error with a measured speed; a dual-antenna heading would remove most of the second.
- **Slip checks.** With flow and wheel both running, flow sees the wheel slip and the filter can reject or down-weight the wheel instead of trusting a stale scale.
- **A better IMU** only where nothing measures speed (survey pole, UAV, or the tractor with both flow and wheel out).

## Next steps

1. Run the masked-GNSS replays of [nhc-zupt-aiding.md](nhc-zupt-aiding.md) step 3 with the TM210 logs, free-inertial and with the NHC, and compare with the first two tables.
2. Once flow and wheel speed are logged on the tractor, repeat with each, and replace the assumed scale, yaw and sideslip figures here with measured ones.
3. Repeat with a logged ISM330DHCX ([imu-ism330dhcx.md](imu-ism330dhcx.md)), including a run where the temperature changes.
