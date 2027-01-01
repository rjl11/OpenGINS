/*
 * Settings of the demo that are not pins: mounting, noise figures, options.
 * Pins and baud rates are in board_pins.h.
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* The board, from cmake -DPICO_BOARD=pico2_w|pico2
 * (plans/pico-variants-and-options.md). 1: Pico 2 W, with the CYW43439
 * (Wi-Fi web page; GP23/24/25/29 belong to it). 0: plain Pico 2, no radio;
 * the W5500 is required and always on. */
#ifndef APP_BOARD_HAS_WIFI
#define APP_BOARD_HAS_WIFI          1
#endif
#ifndef APP_BOARD_NAME
#define APP_BOARD_NAME              "pico2_w"
#endif
/* cmake -DAPP_ROLE=main (plans/coprocessor-split.md): a plain Pico 2 whose
 * network side (Wi-Fi, the pages, later Bluetooth and the W5500) is a
 * coprocessor on the link. The unit then has Wi-Fi although the board
 * hasn't: APP_UNIT_HAS_WIFI is what the settings go by. */
#ifndef APP_NET_COPROC
#define APP_NET_COPROC              0
#endif
#define APP_UNIT_HAS_WIFI           (APP_BOARD_HAS_WIFI || APP_NET_COPROC)

/* TM210 accelerometer sign (plans/imu-tm210.md, "Decide on the bench").
 * 1: the TM210 reports the gravity vector, FRD = (-ax, ay, az) * g.
 * 0: the TM210 reports specific force,     FRD = (ax, -ay, -az) * g.
 * Check: level and at rest, the status line must show acc z near -9.81.
 * If it shows +9.81, flip this value. */
#define APP_TM210_ACC_IS_GRAVITY    1

/* GNSS antenna position relative to the IMU, body frame FRD [m].
 * Measure on the vehicle. Zero is right for a bench test with the antenna
 * close to the IMU. */
#define APP_GNSS_LEVERARM_X_M       0.0f
#define APP_GNSS_LEVERARM_Y_M       0.0f
#define APP_GNSS_LEVERARM_Z_M       0.0f

/* IMU noise from the TM210 Allan variance run of 2026-11-13/14 (12 h static
 * on the bench, 9.4 h analysed; plans/imu-tm210.md, "INSLIB noise
 * parameters"). Bench values at 21.7-24.6 degC: the gyro bias random walk is
 * only an upper bound (not resolved in 12 h), and outdoor temperature swings
 * may need the two bias random walks raised. */
#define APP_ACC_PSD                 2.1e-6f   /* (m/s^2)^2/Hz */
#define APP_GYR_PSD                 1.0e-7f   /* (rad/s)^2/Hz */
#define APP_GYR_BIAS_RW             7.0e-7f   /* rad/s/sqrt(s) */
#define APP_ACC_BIAS_RW             3.0e-5f   /* m/s^2/sqrt(s) */

/* The same for the ISM330DHCX roof IMU (plans/imu-ism330dhcx.md, "INSLIB
 * parameters"): estimates, not yet measured. The PSDs are the datasheet's
 * maximum noise densities (gyro 8 mdps/sqrt(Hz), accel 100 ug/sqrt(Hz));
 * the bias random walks are the TM210's, whose temperature drift is similar.
 * With the ISM330DHCX fitted these replace the web page's noise settings,
 * which were measured on the TM210 (nav_params.c). */
#define APP_ISM330_ACC_PSD          9.6e-7f   /* (m/s^2)^2/Hz */
#define APP_ISM330_GYR_PSD          2.0e-8f   /* (rad/s)^2/Hz */
#define APP_ISM330_GYR_BIAS_RW      APP_GYR_BIAS_RW
#define APP_ISM330_ACC_BIAS_RW      APP_ACC_BIAS_RW

/* Stillness variance gate of INSLIB's auto-ZUPT/ZARU detector: the largest
 * gyro sample stddev (per-axis RMS over a 0.2 s window) that still counts as
 * standing still. INSLIB's default of 0.1 deg/s is below the TM210's own
 * noise at 800 Hz: measured 0.27-0.34 deg/s at rest on 2026-11-14 (18.8 degC,
 * the "noise" status line), so the unit never counted as still. 0.5 deg/s
 * leaves 1.5x margin over the worst window. The accel gate stays at
 * INSLIB's 0.15 m/s^2 (measured 0.029-0.034). */
#define APP_STILL_GYR_STDDEV_DPS    0.5f
#define APP_STILL_ACC_STDDEV_MPS2   0.15f  /* INS_DEFAULT_STATIC_ACC_STDDEV_MPS2 */

/* Gyro bias vs temperature, learned at standstills on core 0
 * (plans/imu-auto-calibration.md, Phase 1). Model per axis:
 * b(T) = b0 + k * (T - APP_CALIB_T_REF_C). b0 goes to INSLIB as the fixed
 * gyro bias; core 0 subtracts k * (T - T_ref) before queueing a sample. A
 * learned set is applied at the next boot. Start values, not yet tuned. */
#define APP_CALIB_ENABLE            1
#define APP_CALIB_T_REF_C           25.0f
#define APP_CALIB_CHUNK_MIN_S       10.0f  /* shortest usable standstill chunk */
#define APP_CALIB_CHUNK_MAX_S       60.0f  /* a longer stop gives several chunks */
#define APP_CALIB_CHUNK_MAX_DT_C    0.5f   /* temperature span within a chunk */
/* Priors (zero mean). b0: start value, check against the TM210 datasheet's
 * bias figure. k: the datasheet's +-0.004 deg/s/degC. */
#define APP_CALIB_B0_PRIOR_DPS      1.0f
#define APP_CALIB_K_PRIOR_DPS_C     0.004f
/* k is fitted only once the chunks span this much temperature; below it,
 * k = 0. On the bench (2026-11-15) the y bias drifted 0.01 deg/s over 3 min
 * at a constant 19.1-19.2 degC, which a fit over that span read as a slope. */
#define APP_CALIB_K_MIN_SPAN_C      3.0f
/* The temperature slope k for the SYD IMUs (TM210 on the roof; the front
 * unit's TM171 is never corrected here). 0 = off: k stays 0 in the fit,
 * a stored k is not applied, and b0 is the mean bias of all stops. Off
 * since 2026-12-12: at a room-temperature start the TM210's Status
 * temperature reads about 14 degC low and rises 10-13 degC over 20-30 min,
 * and it is not yet known whether that is real self-heating
 * (plans/imu-tm210-config.md, "The Status temperature reads low"). The
 * ISM330DHCX keeps its slope. */
#define APP_CALIB_TM210_TEMP_SLOPE  0
/* Added to each chunk's white-noise variance: bias instability and what the
 * line doesn't model. Chunk-to-chunk scatter on the bench was up to about
 * 0.005 deg/s (3 chunks, 2026-11-15); a first figure, not a measurement. */
#define APP_CALIB_FLOOR_DPS         0.005f
/* At each boot the stored information is scaled by this, so turn-on
 * repeatability and ageing don't freeze the fit. */
#define APP_CALIB_FORGET_PER_BOOT   0.95f
/* A learned set outside these limits is not applied. */
#define APP_CALIB_MAX_B0_DPS        2.0f
#define APP_CALIB_MAX_K_DPS_C       0.02f
/* Earth rate removal: latitude used before any GNSS fix has been seen. An
 * error of 5 deg costs about 6e-6 rad/s. */
#define APP_CALIB_DEFAULT_LAT_DEG   60.0f
/* A quiet window counts as still only if it also looks like rest: mean
 * rate and accelerometer magnitude. Without this, a steady turn (constant
 * rate, constant centripetal acceleration) passes the variance test. */
#define APP_CALIB_STILL_MAX_RATE_DPS 0.5f
#define APP_CALIB_STILL_MAX_DG_MPS2  0.5f  /* | |a| - 9.81 |, raw */

/* Accelerometer from static poses (plans/imu-auto-calibration.md, Phase 2):
 * a = M * (raw - b), M upper triangular, fitted so |a| = local g in every
 * pose. Each still run of at least POSE_MIN_S is one pose, averaged over at
 * most POSE_MAX_S, kept in one of 30 bins by direction. Start values. */
#define APP_CALIB_POSE_MIN_S        3.0f
#define APP_CALIB_POSE_MAX_S        30.0f
/* Added to each pose's white-noise sigma: bias settling and temperature
 * (the TM210's x accelerometer settled by 25 mm/s^2 over hours,
 * plans/imu-tm210.md). Estimate. */
#define APP_CALIB_ACC_FLOOR_MPS2    0.01f
/* Priors (identity, zero bias). The TM210's direction is accurate and its
 * magnitude isn't, so scale gets the widest prior. */
#define APP_CALIB_ACC_SD_SCALE      0.02f
#define APP_CALIB_ACC_SD_MIS_DEG    0.5f
#define APP_CALIB_ACC_SD_BIAS_MPS2  0.1f
/* A learned set outside these limits is not applied. */
#define APP_CALIB_ACC_MAX_SCALE_DEV 0.05f
#define APP_CALIB_ACC_MAX_MIS_DEG   2.0f
#define APP_CALIB_ACC_MAX_BIAS_MPS2 0.5f

/* Magnetometer (plans/imu-auto-calibration.md, Phase 3). Start values. */
/* Samples: a group of GROUP consecutive magnetometer samples (75 Hz) while
 * the unit turns slower than MAX_RATE is one sample; it carries the down
 * direction when the accelerometer magnitude stays within DOWN_MAX_DG of g. */
#define APP_CALIB_MAG_GROUP              8
#define APP_CALIB_MAG_MAX_RATE_DPS       30.0f
#define APP_CALIB_MAG_DOWN_MAX_DG_MPS2   0.3f
#define APP_CALIB_MAG_MIN_SAMPLES        12      /* bins before an ellipsoid fit */
#define APP_CALIB_MAG_OUTLIER_REL        0.15f   /* | |m| - F | / F to drop a sample */
#define APP_CALIB_MAG_SOLVE_PERIOD_US    2000000u
/* Fit: sigmas of one sample's magnitude and vertical component, and the
 * priors (M diagonal around 1, the raw unit; off-diagonal; hard iron). */
#define APP_CALIB_MAG_SD_UT              0.5f
#define APP_CALIB_MAG_DIP_SD_UT          1.0f
#define APP_CALIB_MAG_SD_DIAG_REL        0.3f
#define APP_CALIB_MAG_SD_OFFDIAG         0.1f
#define APP_CALIB_MAG_SD_HARD_UT         100.0f
/* Reference fit: sigma of one reference sample (attitude error x F), the
 * prior around the ellipsoid result (0.05 allows about 3 deg of rotation),
 * and when a sample is taken: INS in FULL for REF_FULL_S, one per
 * REF_PERIOD, turning slower than REF_MAX_RATE; with the course as heading
 * at REF_MIN_SPEED or more, and on a fixed wing only in straight flight. */
#define APP_CALIB_MAG_REF_SD_UT          1.5f
#define APP_CALIB_MAG_REF_SD_M           0.05f
#define APP_CALIB_MAG_REF_SD_B_UT        5.0f
#define APP_CALIB_MAG_REF_FULL_S         60
#define APP_CALIB_MAG_REF_PERIOD_US      1000000u
#define APP_CALIB_MAG_REF_MAX_RATE_DPS   5.0f
#define APP_CALIB_MAG_REF_MIN_SPEED_MPS  3.0f
#define APP_CALIB_MAG_REF_FW_MAX_YAW_DPS 2.0f
/* A learned set outside these is not applied. */
#define APP_CALIB_MAG_MIN_DIAG           0.5f
#define APP_CALIB_MAG_MAX_DIAG           2.0f
#define APP_CALIB_MAG_MAX_OFFDIAG        0.3f    /* relative to the mean diagonal */
#define APP_CALIB_MAG_MAX_HARD_UT        200.0f
#define APP_CALIB_MAG_MAX_RMS_REL        0.05f
/* Magnetometer data counts towards the save rule as one unit per this many
 * groups / reference samples. */
#define APP_CALIB_MAG_GROUPS_PER_UNSAVED 20
#define APP_CALIB_MAG_REFS_PER_UNSAVED   60

/* Does the set in use still fit? (plans/imu-auto-calibration.md, Phase 6:
 * the unit moved to another vehicle.) A group is bad when its corrected
 * field strength is NORM_TOL off the WMM's or its dip DIP_TOL; a GNSS
 * heading epoch when the magnetometer's heading is HDG_TOL off. The set
 * no longer fits (or fits again) when that side outweighs the other RATIO
 * times and: MIN_DIRS bins have DIR_MIN_S each, MULTI_MIN_S in all; or
 * SINGLE_MIN_S in all in any bins (a unit standing still); or HDG_MIN_S of
 * heading epochs. Sums decay with TAU_S. Estimates, to check in the field. */
#define APP_CALIB_MAG_CHK_NORM_TOL       0.15f
#define APP_CALIB_MAG_CHK_DIP_TOL_DEG    6.0f
#define APP_CALIB_MAG_CHK_HDG_TOL_DEG    10.0f
#define APP_CALIB_MAG_CHK_DIR_MIN_S      10.0f
#define APP_CALIB_MAG_CHK_MIN_DIRS       3
#define APP_CALIB_MAG_CHK_MULTI_MIN_S    60.0f
#define APP_CALIB_MAG_CHK_SINGLE_MIN_S   900.0f
#define APP_CALIB_MAG_CHK_HDG_MIN_S      30.0f
#define APP_CALIB_MAG_CHK_RATIO          4.0f
#define APP_CALIB_MAG_CHK_TAU_S          1800.0f
/* A new set learned after such a move is applied by itself (at a
 * standstill) once it passes the range check and either covers enough
 * directions (pole, UAV on the ground) or has enough reference samples
 * (a tractor's level turns with a GNSS heading). */
#define APP_CALIB_MAG_RELEARN_MIN_COV    0.05f
#define APP_CALIB_MAG_RELEARN_MIN_REF    120

/* Gyro scale and misalignment (plans/imu-auto-calibration.md, Phase 4).
 * Rotations between still poses (at least POSE_MIN_S each): turned by at
 * least ROT_MIN_ANGLE within ROT_MAX_S; SD is the sigma per component of the
 * gravity-direction residual. Turns with a GNSS heading before and after:
 * at least TURN_MIN_ANGLE within TURN_MAX_S, the ends where the yaw rate is
 * below TURN_STRAIGHT; TURN_SD_FLOOR is added to the two heading sigmas.
 * Priors around the matrix in use; an element changes at the next boot
 * only once its posterior sigma is below ACCEPT_SD. Start values. */
#define APP_CALIB_ROT_MIN_ANGLE_DEG      30.0f
#define APP_CALIB_ROT_MAX_S              20.0f
#define APP_CALIB_ROT_SD_RAD             0.003f
#define APP_CALIB_TURN_MIN_ANGLE_DEG     90.0f
#define APP_CALIB_TURN_MAX_S             90.0f
#define APP_CALIB_TURN_STRAIGHT_DPS      2.0f
#define APP_CALIB_TURN_SD_FLOOR_RAD      0.002f
#define APP_CALIB_GYR_SD_SCALE           0.02f
#define APP_CALIB_GYR_SD_MIS_DEG         0.5f
#define APP_CALIB_GYR_ACCEPT_SD_SCALE    0.001f
#define APP_CALIB_GYR_ACCEPT_SD_MIS_DEG  0.05f
#define APP_CALIB_GYR_MAX_SCALE_DEV      0.03f
#define APP_CALIB_GYR_MAX_MIS_DEG        2.0f

/* Saving: only at standstill, after this many new chunks or poses, at most
 * this often. */
#define APP_CALIB_SAVE_MIN_CHUNKS   3
#define APP_CALIB_SAVE_MIN_S        600

/* 0 = INSLIB default (2 m/s). Below this speed the GNSS course is not used
 * for yaw (plans/inslib-nav-suite.md). */
#define APP_AUTOMOTIVE_MIN_SPEED    0.0f

/* Longest dead reckoning after the last GNSS position, in seconds: the
 * default of the web page's setting (max_deadreckoning_s). INSLIB
 * coasts on the IMU (mode COASTING) for this long, then stops giving a
 * position (ATTITUDE_ONLY) until the next fix. Only a position resets it:
 * speed aiding (flow, wheel) slows the drift but doesn't extend it.
 * 0 = INSLIB's default (10 s). 60 s is a test value: the TM210's drift
 * over that time has not been measured yet. */
#define APP_MAX_DEADRECKONING_SEC   60.0f

/* INSLIB gnss_pos_decimation, default of the web setting gnss_pos_decim:
 * the GNSS position is fused on 1 of every N fused epochs (10 Hz, INSLIB's
 * gnss_min_delay_ms), the velocity alone on the others. A position error
 * that is correlated in time (multipath, ionosphere) otherwise makes the
 * filter follow it and believe it too much. Replay of the 2026-11-17
 * overnight log (static, indoor antenna, single point only): N = 50
 * (position every 5 s) cut R95 from 2.03 to 1.79 m and the worst error
 * from 4.7 to 3.0 m; N = 10 gave 1.88 / 4.2 m. Not yet tested with RTK or
 * in motion, so the default stays 1 (every epoch, INSLIB's own default).
 * 0 = INSLIB's default. Applies to every fix type. */
#define APP_GNSS_POS_DECIMATION     1

/* The TM210 magnetometer is fed to INSLIB (the AHRS and the INS). INSLIB
 * applies its own World Magnetic Model for the declination and the expected
 * field strength once core 1 has a GNSS position, and gates samples whose
 * field strength is off (a steel tractor). 0 leaves the AHRS off and yaw
 * comes from the INS (GNSS course or dual-antenna heading) or the ARS.
 * This is the default of the web page's magnetometer switch (sensor_mag). */
#define APP_FEED_MAG                1

/* Estimate the magnetometer hard-iron bias in the INS (18 error states).
 * It converges while the vehicle turns. The on-vehicle calibration
 * (inslib_mag_calib.py, plans/imu-tm210.md) will add fixed soft- and
 * hard-iron terms later. */
#define APP_ESTIMATE_MAG_BIAS       1

/* GNSS antenna mode (plans/gnss-um98x-config.md, "Antenna mode").
 * Single: UM980, or UM982 with the slave antenna off; yaw from the GNSS
 * course over ground. Dual: UM982 with both antennas; yaw from its heading.
 * Dual with a UM980 fitted falls back to single. Set it at build time with
 * cmake -DGNSS_ANTENNA_MODE=dual. The web page will override it from flash
 * once it exists; until then this default is the setting. */
#define APP_ANTENNA_SINGLE          0
#define APP_ANTENNA_DUAL            1
#ifndef APP_GNSS_ANTENNA_MODE
#define APP_GNSS_ANTENNA_MODE       APP_ANTENNA_SINGLE
#endif

/* Platform (plans/imu-auto-calibration.md, "Gates per platform"). It decides
 * when the GNSS course over ground counts as a heading, for the magnetometer
 * reference fit: tractor (driving forward above the course speed) and
 * fixed-wing (straight flight) yes, survey pole and multirotor never. A
 * dual-antenna heading counts on every platform. Set it at build time with
 * cmake -DPLATFORM=tractor|pole|multirotor|fixed_wing; the web page can
 * override it, applied at reboot. */
#define APP_PLATFORM_TRACTOR        0
#define APP_PLATFORM_POLE           1
#define APP_PLATFORM_MULTIROTOR     2
#define APP_PLATFORM_FIXED_WING     3
#ifndef APP_PLATFORM
#define APP_PLATFORM                APP_PLATFORM_POLE
#endif

/* Tractor and survey pole only: height of the GNSS antenna (phase centre)
 * above the ground, along the body down axis [m]. Default of the web page's
 * setting (ant_height_m). Above 0, the output position (best_position() in
 * main.c) is the point on the ground below the antenna, tilted with the INS
 * roll and pitch, instead of the antenna. 0 = the antenna position. Ignored
 * on the UAV platforms. */
#define APP_ANT_HEIGHT_M            2.0f

/* The ground point follows the tilt only while the filter's own (INS)
 * attitude is good: the 1-sigma of the body down axis's direction
 * (ground_axis_sd(): roll and pitch, plus yaw times sin(tilt)) at most this
 * [deg]. Otherwise, and whenever the attitude is not the INS's, the point
 * is taken straight down, as for a levelled pole. 2 deg is the threshold
 * the Leica GS18 T uses (docs/survey-pole/TS04E_luo_schaufler_et_al_9407.pdf,
 * section 3.2); at 2 m it is about 7 cm of tip error, 1-sigma. */
#define APP_GROUND_TILT_MAX_SD_DEG  2.0f

/* Rodless survey pole (plans/rodless-pole.md): a TF-Luna under the antenna,
 * looking down the pole axis, sets the pole length. Web setting
 * pole_len_src: 0 the fixed rod (ant_height_m), 1 the lidar. The lidar's
 * zero point below the antenna phase centre along the pole axis [m] (web
 * setting lidar_offset_m; measure it on the mount). Its ranging rate, the
 * median window, and the longest the newest good reading may be old before
 * the output stops. */
#define APP_POLE_LEN_SRC            0
#define APP_LIDAR_OFFSET_M          0.05f
#define APP_LIDAR_RATE_HZ           100u
#define APP_LIDAR_WINDOW_US         100000u
#define APP_LIDAR_MAX_AGE_US        200000u
/* Retry a missing or silent TF-Luna this often [us]. */
#define APP_LIDAR_RETRY_US          1000000u

/* $PAOGI (core/paogi.h) sends the INS heading only while the INS's own yaw
 * 1-sigma is at most this [deg]; the field stays empty otherwise, and
 * AgOpenGPS falls back to its fix-to-fix heading. AgOpenGPS takes a $PAOGI
 * heading as a dual-antenna heading with no fusion of its own, and with a
 * single antenna the yaw is not observable until the vehicle has driven
 * (bench 2026-11-16: it drifted 4 deg in a minute standing still in FULL).
 * 1 deg is about 5 cm of offset 3 m ahead; an estimate, not yet measured. */
#define APP_PAOGI_HEADING_MAX_SD_DEG 1.0f

/* Survey-pole aiding (core/pole_aid.h, plans/pole-tilt-aiding.md): on the
 * pole platform with an antenna height, from the natural sway of a pole
 * standing on a point. All estimates, not yet measured; the other
 * thresholds are in pole_aid_default_cfg().
 *  TIP_ERR_MAX       planted while the specific force moved to the tip
 *                    stays this close to g, mean over 0.25 s [m/s^2]
 *  TIP_SPEED_MAX     and the INS's own tip speed below this [m/s]
 *  TIP_SD_M          1-sigma of the tip-stays-put constraint, per axis [m]
 *  FIT_GNSS_SD_MAX_M fixes this good (RTK) count for the yaw fit [m]
 *  RTK_CORR          variance inflation in the yaw and pole-axis fits: 20 Hz
 *                    RTK errors are correlated over about half a second, so
 *                    10 fixes count as one */
#define APP_POLE_TIP_ERR_MAX        0.25f
#define APP_POLE_TIP_SPEED_MAX      0.2f
#define APP_POLE_TIP_SD_M           0.01f
#define APP_POLE_FIT_GNSS_SD_MAX_M  0.03f
#define APP_POLE_RTK_CORR           10.0f

/* Pole axis in the IMU frame (core/pole_mount.h, plans/pole-tilt-aiding.md,
 * item 5), learned from the planted episodes. All estimates, not yet
 * measured.
 *  TILT_PRIOR_DEG  prior sigma of the IMU's tilt on the pole
 *  LEN_PRIOR_M     prior sigma of the pole length about the antenna height
 *  FIX_SD_M        1-sigma of one horizontal RTK fix component
 *  EP_RMS_MAX_M    an episode fitting worse than this is dropped; once 5
 *  EP_RMS_REL      are in, also one worse than this times the overall RMS
 *  SD_MAX_DEG      the learned axis is used when its tilt sigma is below
 *                  this (7 mm at 2 m) ...
 *  TILT_MAX_DEG    ... the tilt below this (else: check the mounting) ...
 *  LEN_TOL_M       ... and the length within this of the antenna height
 *  SAVE_S          new episodes are saved to flash at most this often */
#define APP_POLE_MOUNT_TILT_PRIOR_DEG 3.0f
#define APP_POLE_MOUNT_LEN_PRIOR_M    0.05f
#define APP_POLE_MOUNT_FIX_SD_M       0.015f
#define APP_POLE_MOUNT_EP_RMS_MAX_M   0.02f
#define APP_POLE_MOUNT_EP_RMS_REL     1.5f
#define APP_POLE_MOUNT_SD_MAX_DEG     0.2f
#define APP_POLE_MOUNT_TILT_MAX_DEG   5.0f
#define APP_POLE_MOUNT_LEN_TOL_M      0.3f
#define APP_POLE_MOUNT_SAVE_S         300u

/* Dual antenna only. Direction of the ANT1 -> ANT2 baseline in the body
 * frame, clockwise from the body x-axis (forward) [deg]. Across the cab,
 * left to right, is +90. Measure on the vehicle. */
#define APP_BASELINE_YAW_DEG        90.0f

/* Dual antenna only. A heading epoch is dropped when its baseline length
 * differs from the running median by more than this (start value, tune on
 * the bench). */
#define APP_BASELINE_GATE_M         0.05f

/* Dual antenna only. Floor on the heading sigma, for a 1 m baseline; it
 * scales with 1 / length (datasheet: 0.1 deg RMS at 1 m). */
#define APP_HEADING_SD_FLOOR_DEG_1M 0.1f

/* Floors on the GNSS 1-sigma INSLIB fuses with. Left at 0, INSLIB assumes
 * a single-frequency standalone receiver (0.5 / 1.0 m, 0.3 / 0.5 m/s) and
 * throws an RTK fix's precision away. These are the INSLIB options
 * (gnss_*_stddev_floor_*), sized for RTK fixed as the INSLIB manual
 * suggests. Estimates, not yet measured on the UM980. */
#define APP_GNSS_FLOOR_POS_HOR_M    0.02f
#define APP_GNSS_FLOOR_POS_VER_M    0.03f
#define APP_GNSS_FLOOR_VEL_HOR_MPS  0.03f
#define APP_GNSS_FLOOR_VEL_VER_MPS  0.05f

/* Position floors per fix type, applied in main.c before a fix goes to
 * core 1, so a receiver that drops out of RTK fixed but still reports
 * fixed-grade sigmas is not believed. RTK fixed uses only the INSLIB
 * floors above. Estimates, not yet measured on the UM980. */
#define APP_GNSS_FLOOR_FLOAT_HOR_M  0.25f /* RTK float                    */
#define APP_GNSS_FLOOR_FLOAT_VER_M  0.40f
#define APP_GNSS_FLOOR_DGPS_HOR_M   0.50f /* DGPS, SBAS                   */
#define APP_GNSS_FLOOR_DGPS_VER_M   1.00f
#define APP_GNSS_FLOOR_SINGLE_HOR_M 1.00f /* single, PPP converging, other */
#define APP_GNSS_FLOOR_SINGLE_VER_M 1.50f

/* INSLIB's offset filter (local_gnss_alt), with either height source (web
 * setting height_src): it learns the barometer's offset to the ellipsoid
 * while GNSS is up and gives the absolute height as baro_alt + offset during
 * an outage. With the RTK height in the INS (baro_height_disable, the pole)
 * the handover step at an outage is the offset's error. With the barometric
 * INS height, nav_suite_get_height_ellipsoid() also takes the drift the
 * offset has seen back off the published height: none of it within one
 * sigma, all of it beyond three (INSLIB fork since 2026-12-08; before, one
 * sigma was always kept back and stayed in that height as a bias), so the
 * offset's sigma sets how soon a drift is corrected.
 *
 * The barometer sigma per pair is what sets that sigma: INSLIB's default
 * (INS_DEFAULT_BARO_STDDEV_M, 2 m) is far above the barometer's real noise
 * over a second (centimetres). In the replay of the overnight log of
 * 2026-11-17 (stationary, 33 m of weather drift, simulated RTK fixed;
 * firmware/tools/inslib_replay.c) it left the published barometric height
 * 1.4 m high with 1 s / 1.5x (3.4 m with INSLIB's 10 s / 3x); 0.1 m gave
 * 0.17 m rms and under 0.4 m from the start, 0.05 m 0.11 m rms. Not yet
 * tested in motion, where the ISA-model error grows with the height
 * change, so 0.1 m. Applied only with the barometric INS height: with the
 * GNSS height the offset's sigma reaches no output, and INSLIB's 2 m
 * averages more pairs (outage handover error 2 cm rms against 4 cm with
 * 0.1 m in the same log). The random walk stays at INSLIB's 0.3 m/sqrt(s): lower
 * follows the weather late (0.01 m/sqrt(s): 0.44 m rms handover error in
 * the same log). 0 = INSLIB's default. Defaults of the web settings under
 * "Filter tuning" (settings_t.offset_*). */
#define APP_HEIGHT_OFFSET_INTERVAL_S  1.0f /* min_update_interval_sec */
#define APP_HEIGHT_OFFSET_INFLATION   1.5f /* stddev_inflation_factor */
#define APP_HEIGHT_OFFSET_RW_MPS      0.0f /* rw_stddev_mps          */
#define APP_HEIGHT_OFFSET_BARO_SD_M   0.1f /* local_stddev_m         */

/* A barometer sample older than this when it reaches the filter is dropped
 * (start value, not yet measured). */
#define APP_BARO_MAX_AGE_US         100000

/* When Wi-Fi and the web server run (plans/web-config-server.md, "When
 * Wi-Fi runs"). Set at build time with cmake -DWEB_MODE=always|switch|off.
 * switch: GPIO22 (PIN_WEB_MODE_SWITCH, internal pull-up) is read once at
 * boot; pulled to GND = Wi-Fi and the web server on, open = off for this
 * boot. The station SSID and password come from cmake too (WIFI_STA_SSID,
 * WIFI_STA_PASSWORD; an empty password means an open network). */
#define APP_WEB_OFF                 0
#define APP_WEB_ALWAYS              1
#define APP_WEB_SWITCH              2
#ifndef APP_WEB_MODE
#define APP_WEB_MODE                APP_WEB_OFF
#endif
/* The web code is linked in (always or switch); whether it runs this boot is
 * decided at runtime in switch mode. */
#define APP_WEB_BUILT               (APP_WEB_MODE != APP_WEB_OFF)
/* Bluetooth LE to SW Maps (cmake -DBLUETOOTH=on, the default on a Pico 2 W;
 * bt/bt_nus.h): built in, and started at boot on the survey pole platform. */
#ifndef APP_BT_BUILT
#define APP_BT_BUILT                0
#endif
/* NMEA (GGA, RMC, GST) on the USB port instead of the status text
 * (settings_t.nmea_usb, the web page's default), and over Ethernet to the
 * subnet broadcast on nmea_eth_port (settings_t.nmea_eth), both at
 * nmea_rate_hz: one of 1, 2, 5, 10, 20, 50. $PAOGI and Bluetooth stay at
 * 10 Hz whatever the rate. 10110 is the IANA port for NMEA 0183 over UDP. */
#define APP_NMEA_USB                0
#define APP_NMEA_RATE_HZ            10
#define APP_NMEA_ETH                0
#define APP_NMEA_ETH_PORT           10110u

/* The NTP server on UDP 123 over Wi-Fi and the W5500
 * (settings_t.ntp_server, plans/ntp-server.md): 1 = on. It answers
 * "unsynchronised" until the PPS and an epoch give it the time. */
#define APP_NTP_SERVER              1

/* The network console (settings_t.net_console, plans/network-serial-port.md):
 * the USB port's stream on TCP 9900, on Wi-Fi and the W5500. */
#define APP_NET_CONSOLE             1
#define APP_NET_CONSOLE_PORT        9900u

/* The SD card log (settings_t.sd_log .., plans/sd-card-logging.md): off
 * until the bench steps pass; when on, with the raw TM210 and receiver
 * bytes and the RTCM in, in files of 256 MiB (about 35 min at 130 kB/s). */
#define APP_SD_LOG                  0
#define APP_SD_RAW_IMU              1
#define APP_SD_RAW_GNSS             1
#define APP_SD_RTCM                 1
#define APP_SD_FILE_MIB             256
/* The receiver's raw observations for post-processing
 * (settings_t.gnss_raw_obs_hz): off by default. 10 Hz on a UM98x adds about
 * 15 kB/s on COM1 (estimate, not yet measured; 460800 baud carries 46 kB/s). */
#define APP_GNSS_RAW_OBS_HZ         0

/* The NTRIP client (app/ntrip.h, plans/ntrip-client.md): off until set up on
 * the web page; network auto (the Wi-Fi station on a Pico 2 W, the W5500 on
 * a plain Pico 2); NTRIP's usual port; the receiver's GGA to the caster
 * every 10 s (VRS and nearest-base casters need it). */
#define APP_NTRIP_ON                0
#define APP_NTRIP_NET               0
#define APP_NTRIP_PORT              2101u
#define APP_NTRIP_GGA_S             10u
#ifndef APP_WIFI_STA_SSID
#define APP_WIFI_STA_SSID           "MyWiFi"
#endif
#ifndef APP_WIFI_STA_PASSWORD
#define APP_WIFI_STA_PASSWORD       ""
#endif
/* Network mode (cmake -DWIFI_MODE=auto|sta|ap). auto: join the station
 * network; if that hasn't worked within APP_WIFI_AP_FALLBACK_S of boot, run
 * the open AP instead until the next reboot. sta: station only. ap: open AP
 * from boot. The AP is open (no password) by decision, at 192.168.4.1. */
#define APP_WIFI_AUTO               0
#define APP_WIFI_STA                1
#define APP_WIFI_AP                 2
#ifndef APP_WIFI_MODE
#define APP_WIFI_MODE               APP_WIFI_AUTO
#endif
#define APP_WIFI_AP_SSID            "OpenGINS"
#define APP_WIFI_AP_FALLBACK_S      30

/* DHCP and mDNS name: http://opengins.local/ where mDNS resolves. */
#define APP_WEB_HOSTNAME            "opengins"

/* Sensors fitted: the defaults of the web page's on/off switches (settings.h,
 * sensor_*). Not every vehicle has every sensor. A sensor that is off is not
 * started or polled and nothing of it reaches INSLIB. The magnetometer's
 * default is APP_FEED_MAG above. */
#define APP_SENSOR_BARO             1
#define APP_SENSOR_FLOW             1
#define APP_SENSOR_WHEEL            1

/* W5500 Ethernet (app/eth.h, plans/ethernet-w5500-agopenweb.md): the
 * defaults of the web page's "Ethernet fitted" switch and static IPv4
 * settings. Off by default: the W5500 is an option, and with it off its
 * pins are left alone. 192.168.5.124 is the AgOpenGPS GPS-module address.
 * $PAOGI goes to the subnet broadcast on APP_ETH_PAOGI_PORT (AgOpenWeb's
 * module port); RTCM from AgOpenWeb's NTRIP client is received on
 * APP_ETH_RTCM_PORT, unicast and broadcast. */
#if APP_UNIT_HAS_WIFI
#define APP_ETH_FITTED              0
#else
/* A plain Pico 2: the W5500 is required and always on (settings.c holds the
 * setting at on, whatever a settings record moved from a Pico 2 W says). */
#define APP_ETH_FITTED              1
#endif
/* cmake -DETH_STACK=lwip|sockets: 1 = lwIP on the W5500 in MACRAW
 * (app/eth_netif.h), 0 = the chip's own UDP sockets. */
#ifndef APP_ETH_LWIP
#define APP_ETH_LWIP                0
#endif
/* What this unit can do about its addresses (settings_t.eth_addr, wifi_addr):
 * 1 = Ethernet by DHCP, 1 = a static address on the Wi-Fi station. The Picos
 * have neither (the W5500 is always static, Wi-Fi always DHCP); the ESP32
 * port sets both. */
#ifndef APP_ETH_DHCP
#define APP_ETH_DHCP                0
#endif
#ifndef APP_WIFI_STATIC
#define APP_WIFI_STATIC             0
#endif
/* 1 = the SD log's files can be listed and downloaded on the web page
 * (sd_log.h, "Files"; logs.html). The platform reads the card beside the
 * logger, which the Picos can't; the ESP32 port sets it. */
#ifndef APP_SD_FILES
#define APP_SD_FILES                0
#endif
/* 1 = the unit uploads its SD logs to the log server (core/upl/,
 * plans/remote-log-upload.md), and the logger writes a 1 Hz summary
 * SUMnnnnn.BIN beside each log. Needs APP_SD_FILES and the platform's
 * app/upload.h; the ESP32 port sets it. */
#ifndef APP_UPLOAD
#define APP_UPLOAD                  0
#endif
#define APP_UPL_PORT                8080u
#define APP_UPL_RATE_KBS            1000u
#define APP_UPL_STATUS_S            10u
#define APP_ETH_IP                  { 192, 168, 5, 124 }
#define APP_ETH_MASK                { 255, 255, 255, 0 }
#define APP_ETH_GW                  { 192, 168, 5, 1 }
#define APP_ETH_PAOGI_PORT          9999u
#define APP_ETH_RTCM_PORT           2233u
/* The front camera unit (plans/front-camera-unit.md): flow_link frames, one
 * per datagram, to this port. */
#define APP_ETH_FRONT_PORT          5800u
/* RTCM correction sources (core/rtcm_src.h): in auto, the source in use is
 * kept until it has sent nothing for this long, then the next one to
 * deliver takes over. An estimate: longer than a caster's usual 1 s
 * cadence and a short dropout, short enough to fail over before the
 * receiver's own correction timeout. */
#define APP_RTCM_SRC_HOLD_S         5u
#define APP_ETH_SPI_HZ              30000000u

/* Flow into INSLIB (core/flow_nav.h): the Pi's flow becomes a horizontal body
 * velocity at the IMU point on core 0 and goes to INSLIB's body-velocity
 * input (REQ-NAV-096, forked INSLIB) while the flow sensor is on. The
 * height, image yaw and lever arm below are the defaults of the web page's
 * settings; the rest is compile-time.
 *  HEIGHT_M        lens above level ground [m]
 *  HEIGHT_REL_SD   1-sigma of that height as a fraction (crop, sinkage, bounce)
 *  CAM_YAW_DEG     image top from body forward, clockwise seen from above
 *  LEVERARM_*_M    camera from the IMU, body FRD [m]
 *  EXPOSURE_DELAY  trigger edge to exposure start when no strobe is wired [us]
 *                  (opto-coupler and sensor; not measured, 0 until it is)
 *  STROBE_WINDOW   a strobe edge this soon after a trigger belongs to it [us]
 *  FUSE_PERIOD     frames averaged into one speed sample [s] (10 Hz: the
 *                  error is a slowly changing scale, not white noise)
 *  MIN_SD / MAX    floor of the 1-sigma, and the fastest speed believed [m/s]
 *  MAX_TILT_DEG    steeper roll or pitch: the ground is not under the lens
 *  MIN_FEATURES    fewer tracked features: the frame is not used
 *  FREE_LATENCY    free-running camera without a valid clock sync (or frames
 *                  sent on USB for bench tests): exposure middle to the earliest
 *                  arrival at the Pico [us] (flow_nav.h; estimate, not yet
 *                  measured: readout, flow and the link)
 *  SYNC_TS_TO_MID  clock-synced front camera unit (core/clock_sync.h): from
 *                  the unit's frame time to the exposure middle [us], signed.
 *                  0: pi/flow sends the exposure middle itself. Only for an
 *                  error left over that a drive shows (plans/front-camera-unit.md,
 *                  "Verification": the residual of the flow speed against
 *                  RTK over an added delay) */
#define APP_FLOW_HEIGHT_M           1.0f
#define APP_FLOW_HEIGHT_REL_SD      0.05f
#define APP_FLOW_CAM_YAW_DEG        0.0f
#define APP_FLOW_LEVERARM_X_M       0.0f
#define APP_FLOW_LEVERARM_Y_M       0.0f
#define APP_FLOW_LEVERARM_Z_M       0.0f
#define APP_FLOW_EXPOSURE_DELAY_US  0u
#define APP_FLOW_STROBE_WINDOW_US   5000u
#define APP_FLOW_FUSE_PERIOD_S      0.1f
#define APP_FLOW_MIN_SD_MPS         0.05f
#define APP_FLOW_MAX_MPS            20.0f
#define APP_FLOW_MAX_TILT_DEG       30.0f
#define APP_FLOW_MIN_FEATURES       15u
#define APP_FLOW_FREE_LATENCY_US    8000u
/* The front camera unit's TM171 against the vehicle body (roll, pitch, yaw
 * in degrees, TM171 -> body = Rz Ry Rx): the defaults of the web page's
 * setting, sent to the unit with the camera height and image direction
 * (FLOW_MSG_UNIT_CFG). 0: mounted level, x forward. */
#define APP_FRONT_IMU_ROLL_DEG      0.0f
#define APP_FRONT_IMU_PITCH_DEG     0.0f
#define APP_FRONT_IMU_YAW_DEG       0.0f
/* The TM171 as the backup IMU (core/front_imu.h, main.c): its position from
 * the roof IMU, body FRD [m] (the filter on the TM171 uses the antenna lever
 * arm minus this), and whether core 0 may switch to it. The switch waits
 * BACKUP_AFTER for a lost TM210 and switches back once the TM210 has run for
 * BACKUP_BACK. A batch arriving later than FRESH counts as no TM171. Times
 * are estimates for a first test. */
#define APP_FRONT_IMU_LEVER_X_M     0.0f
#define APP_FRONT_IMU_LEVER_Y_M     0.0f
#define APP_FRONT_IMU_LEVER_Z_M     0.0f
#define APP_FRONT_IMU_BACKUP        1
#define APP_FRONT_IMU_BACKUP_AFTER_MS 1000u
#define APP_FRONT_IMU_BACKUP_BACK_MS  5000u
#define APP_FRONT_IMU_FRESH_MS      100u
/* No switch to the TM171 this soon after boot: the TM210 takes seconds to
 * come up. */
#define APP_FRONT_IMU_BOOT_WAIT_US  10000000u
/* Without the clock sync (USB bench path): sample to arrival, the least
 * [us] (estimate: the unit's USB read and the Pico's poll). */
#define APP_FRONT_IMU_FREE_LATENCY_US 2000u
/* The chassis tilt from the TM171 (front_imu.h): complementary filter time
 * constant [s] and accelerometer gate (fraction of 1 g). Estimates. */
#define APP_FRONT_TILT_TAU_S        1.0f
#define APP_FRONT_TILT_ACC_GATE     0.05f
/* Cab roll centre above the ground [m]: 0 = off (ground_point_cab()). */
#define APP_CAB_ROLL_CENTRE_M       0.0f
#define APP_FLOW_SYNC_TS_TO_MID_US  0

/* Wheel / ground-speed pulses (plans/wheel-odometry-aiding.md). The internal
 * pull-up suits an open-collector output (opto stage, Hall sensor). The raw
 * pulses-per-metre figure in the status report (speed_ppm.h) is input A's
 * rising edges over the GNSS distance between the first and last of them:
 * every epoch of the run at least MIN_MPS, the run at least MIN_SPAN_S and
 * MIN_EDGES pulses, shown for HOLD_S after its last edge. ISO 11786 nominal:
 * 130 pulses per metre. */
#define APP_SPEED_PULL_UP           1
#define APP_SPEED_PPM_MIN_MPS       1.0f
#define APP_SPEED_PPM_MIN_SPAN_S    5.0f
#define APP_SPEED_PPM_MIN_EDGES     10u
#define APP_SPEED_PPM_HOLD_S        10.0f
#define APP_SPEED_ISO11786_PPM      130.0f

/* Core 1 stack. nav_suite_update() needs about 13 KB worst case; the live
 * high-water was 10.0 KB on the pole with everything on (2026-12-05, when
 * this came down from 32 KB to free SRAM). nav.stack_used_b shows it. */
#define APP_CORE1_STACK_BYTES       (20 * 1024)

#endif /* APP_CONFIG_H */
