# Calibration

What each calibration on the web page's **Calibration** tab (`/calib.html`) does, what it needs from you, and what the buttons do. The design and the maths are in [plans/imu-auto-calibration.md](../plans/imu-auto-calibration.md) (IMU) and [plans/pole-tilt-aiding.md](../plans/pole-tilt-aiding.md) (pole axis); the thresholds are the `APP_CALIB_*` and `APP_POLE_MOUNT_*` values in `firmware/core/app_config.h`. Most of those thresholds are start values, not yet tuned on measured data.

## How it works

Nothing needs a calibration run. The unit learns while it is used: at stops, while it is turned, and while it drives or is carried with a GNSS fix. The collected data is kept in flash and survives reboots and firmware updates.

- **Learning** happens all the time, from the roof IMU's raw samples (TM210 or ISM330DHCX, before any correction).
- **Applying** happens at the next boot (the magnetometer's re-learning after a move, below, is the exception: it applies at a standstill without a reboot). With the group in **auto** (the default), each boot fits the data and uses the result if it passes the group's range checks; a result that fails them is not used, and the page says why. A group with too little data keeps the set it used before.
- **Saving** to flash happens only at a standstill, so the flash write never costs samples while moving.
- The calibration belongs to one IMU: it is stored with the TM210's node ID (or a fixed ID for the ISM330DHCX). A different TM210, or an ISM330DHCX in its place, starts from no calibration.

The TM210's own factory calibration stays as it is; the unit never sends calibration commands to the TM210. Everything here is a correction applied on top, inside the firmware.

### Still or moving

The bar at the top of the page shows whether the unit is still. **Accept** and **Factory** change the correction at once, which restarts the filter, so they work only while the unit is still. The pole axis is the exception: it changes without a filter restart.

### Each group's card

- Tags: **in use** (a learned set is the correction now) or **none**, and the mode, **auto** or **hold**.
- The progress lines: how much data there is, and what is missing, in words.
- **last change** and **next boot**: what happened last, and what the next boot will do.
- **Numbers**: the correction in use, the learned values with their uncertainty, and the raw data counts.

### Buttons

| Button | What it does |
|---|---|
| Accept now | Use the learned set at once and store it. Only when the learned set passes the checks and the unit is still (the page says why when it can't). |
| Hold | Keep the stored set at every boot until you accept a new one. Learning goes on. Use this once the calibration is good and you don't want it to move. |
| Auto | Back to the default: each boot applies the fit of the data. |
| Clear data | Erase the collected data. The set in use stays, and learning starts again from nothing. Use it after the IMU was remounted. (The magnetometer notices a move to another vehicle by itself, below.) |
| Factory | Erase the data and the stored set: no correction from now. The unit must be still. |
| Whole IMU calibration to factory | Factory for the four IMU groups at once. The pole axis is not touched. |

Over the open access point (`OpenGINS`, 192.168.4.1) the unit takes only Hold and Auto.

## Gyro bias vs temperature

**What it corrects:** the gyro's zero-rate offset (bias) and how it changes with temperature. An uncorrected bias makes the heading and attitude drift, most of all during a GNSS outage and at standstill.

**How it learns:** every standstill of 10 s or more (up to 60 s per chunk, a longer stop gives several chunks) gives the mean gyro reading at one temperature. The Earth's rotation is subtracted using the filter's attitude and the latitude of the last GNSS fix. The fit gives the bias at 25 °C and a slope per °C.

**What you do:** nothing special; leave the unit still now and then. The temperature slope needs data over a span of at least 3 °C. A cold start and the warm-up after it give that span quickly.

**TM210: the temperature slope is off for now.** Its temperature reading after power-on is not yet understood (it starts about 14 °C below the room and climbs for half an hour), so the TM210 gets the mean bias of all still periods and no temperature correction. The calibration page says so. The ISM330DHCX keeps its slope.

**Used as:** the bias goes to the filter as its fixed gyro bias, and each sample is corrected for the temperature slope. The filter still estimates the remaining bias itself.

## Accelerometer

**What it corrects:** the accelerometer's bias, scale and the non-orthogonality of its axes (9 values). These errors show up as roll and pitch errors and as a velocity drift without GNSS.

**How it learns:** at rest the accelerometer measures only gravity, so the corrected magnitude must equal the local g in every pose. Each still pose of 3 s or more (averaged up to 30 s) is stored in one of 30 bins by its direction. Only the magnitude is used, so the poses can point anywhere.

**What you do:** turn the unit onto different sides (each face down, and tilted in between) and hold each still for 3 s or more. The page shows how far the poses spread towards all directions. A unit that only ever stands level learns only the vertical axis; the rest stays at the TM210's factory values.

**Range check:** scale within 5 %, axis misalignment within 2°, bias within 0.5 m/s². A set outside is not applied.

## Magnetometer

**What it corrects:** hard iron (a fixed offset from magnetised steel nearby), soft iron (distortion of the field by iron), scale, and the magnetometer's rotation against the IMU axes. A wrong calibration gives a wrong heading wherever the magnetometer is used: at standstill and before the course over ground is known.

**How it learns:**

1. **Ellipsoid fit:** turned through many attitudes, a calibrated magnetometer measures a sphere with the strength of the Earth's field (from the World Magnetic Model at the unit's GNSS position). Samples taken while turning slowly (below 30°/s) go into 54 bins by direction, with the down direction from the accelerometer, which lets turns on level ground alone also give a correct result. The fit starts once 12 bins hold a sample, and needs a GNSS fix.
2. **Reference fit:** when the heading is known without the magnetometer (a dual-antenna heading, or the GNSS course on a tractor driving forward at 3 m/s or more, or a fixed-wing in straight flight), the true field in the body frame is known, and each second adds a reference sample. This also finds the rotation between the magnetometer and the IMU, which the ellipsoid fit can't see.

**What you do:** turn the unit slowly through as many directions as you can (a full turn on level ground at least, tilted turns help more). With a tractor, drive in circles and then straight with an RTK fix. Calibrate where the unit will be used: the iron around it (the vehicle, the pole's fittings) is part of what is corrected.

**Range check:** the diagonal of the soft-iron matrix 0.5 to 2, off-diagonal at most 0.3 of it, hard iron at most 200 µT, fit residual at most 5 % of the field. When the plain fit fails because a few samples were taken next to a magnet or steel, a robust fit (a consensus search, RANSAC) looks for the set most samples agree on.

**Moved to another vehicle:** the unit keeps checking the set in use against the Earth's field (strength, dip and, when it is known, the heading). When the set no longer fits in several directions, for 15 minutes, or against the heading, it starts a new learning period by itself, in **auto**: the magnetometer is held back from the filter (the Status page says "withheld: re-learning the calibration after a move"), the data from earlier boots is left out of the fit, and the new set is applied at the next standstill once it passes the checks, with no reboot. If the old set fits again (the unit came back), the period ends. In **hold** the check only reports. **Accept** during the period ends it with the learned set. Details: [plans/imu-auto-calibration.md](../plans/imu-auto-calibration.md), "Phase 6".

The magnetometer goes into the filter only with **magnetometer** on under Sensors fitted on the Config tab. With an ISM330DHCX as the roof IMU there is no magnetometer: this group is left out of the page and of `/calib.json`.

## Gyro scale and misalignment

**What it corrects:** the gyro's scale factors and the misalignment of its axes (a 3 × 3 matrix). A scale error makes the heading wrong after each turn by a fraction of the angle turned.

**How it learns:**

1. **Rotations between still poses:** turned by 30° or more within 20 s between two still poses (3 s each), the gravity directions before and after show the true rotation, and the integrated gyro is compared with it. This cannot see a rotation about the vertical.
2. **Turns with a GNSS heading:** a turn of 90° or more within 90 s, with a GNSS heading before and after it (driving straight, yaw rate below 2°/s), compares the integrated heading change with the GNSS one. This gives the vertical axis.

**What you do:** tilt and turn the unit between still poses, or drive full turns with an RTK fix.

**Range check:** scale within 3 %, misalignment within 2°. An element changes only once it is known well (scale to 0.1 %, misalignment to 0.05°); until then it keeps the value in use.

## Pole axis (survey pole)

Shown on the survey pole platform with an antenna height set.

**What it corrects:** the tilt of the IMU against the pole's axis. The tip position is the antenna position moved along the pole axis by the antenna height; if the IMU is mounted a little tilted on the pole, the tip lands in the wrong place whenever the pole leans. At 2 m, 1° of mounting tilt moves the tip by 3.5 cm.

**How it learns:** while the pole stands on a point (detected by the tip staying put), every twist of the pole about its own axis shows which IMU direction is the pole axis: the axis is the direction that doesn't move. Each planted episode is fitted against the RTK positions, and episodes that fit badly are dropped. The pole length is estimated too, but only shown against the **antenna height** setting on the Config tab, never applied. If they differ by more than 0.3 m, check the antenna height setting.

**What you do:** with an RTK fix, stand the pole on a point and turn it slowly once about its own axis. Normal surveying adds episodes as well.

**Used as:** the learned axis replaces the IMU's down axis in the tip lever arm and the output ground point, once its tilt is known to 0.2° and is below 5° (more points to a mounting to fix rather than calibrate). Accept and Factory work without stillness, because no filter restart is needed. This group has its own flash record and is not reset by "Whole IMU calibration to factory".
