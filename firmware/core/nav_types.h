/*
 * The filter's data types: the samples core 0 pushes, the published output
 * and the settings (plans/inslib-nav-suite.md). Plain C, shared by the Pico
 * (nav_core1.c) and the Teensy port.
 */
#ifndef NAV_TYPES_H
#define NAV_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cpu_load_result.h"
#include "pole_aid.h"

typedef enum {
    NAV_ANT_SINGLE = 0,    /* yaw from the GNSS course over ground          */
    NAV_ANT_DUAL           /* UM982: yaw from the dual-antenna heading      */
} nav_antenna_t;

/* IMU sample in FRD SI units. */
typedef struct {
    uint64_t t_us;         /* sample time, Pico clock                       */
    float    dt_s;         /* spacing to the previous sample                */
    float    acc[3];       /* specific force, m/s^2                         */
    float    gyr[3];       /* rad/s                                         */
    float    mag[3];       /* uT                                            */
    bool     mag_new;
} nav_imu_t;

/* GNSS epoch: a BESTNAV position/velocity, or a dual-antenna heading. Each
 * kind comes as its own item with its own time of validity. */
typedef struct {
    uint64_t t_valid_us;   /* time of validity, Pico clock                  */
    bool     pos_valid;
    bool     vel_valid;
    bool     yaw_valid;
    float    yaw_rad;      /* body yaw, NED, -pi..pi                        */
    float    yaw_sd_rad;
    double   lat_rad;
    double   lon_rad;
    double   h_ell_m;      /* height above the WGS84 ellipsoid              */
    float    pos_sd_ned[3];
    float    vel_ned[3];
    float    vel_sd_ned[3];
    uint16_t week;
    uint32_t tow_ms;
} nav_gnss_t;

typedef struct {
    uint64_t t_us;
    float    pressure_pa;
} nav_baro_t;

/* Ground speed at the IMU point. From optical flow (flow_nav.h) now, wheel
 * speed later; both share this queue. With has_vel_b the horizontal body
 * velocity goes to INSLIB's body-velocity input (REQ-NAV-096, forked INSLIB;
 * lever arm already applied, z not measured), else the unsigned speed to its
 * scalar speed input (REQ-NAV-068). */
enum { NAV_SPEED_FLOW = 0, NAV_SPEED_WHEEL = 1, NAV_SPEED_SOURCES };
typedef struct {
    uint64_t t_valid_us;   /* time of validity, Pico clock                  */
    float    speed_mps;
    float    sd_mps;       /* 1-sigma                                       */
    uint8_t  source;       /* NAV_SPEED_*                                   */
    uint8_t  has_vel_b;    /* vel_b / Qll_b set                             */
    float    vel_b[2];     /* body x / y at the IMU [m/s]                   */
    float    Qll_b[3];     /* covariance xx, xy, yy [(m/s)^2]               */
} nav_speed_t;

/* Which INSLIB filter the attitude comes from, in nav_suite_get_rpy()'s
 * order: the INS if ready, else the magnetometer AHRS, else the gyro-only
 * ARS (relative yaw). */
typedef enum {
    NAV_ATT_NONE = 0,
    NAV_ATT_INS,
    NAV_ATT_AHRS,
    NAV_ATT_ARS,
} nav_att_source_t;

/* Published by core 1 every 100 ms. */
/* The filter's own view for tuning (the SD log's NAV_DEBUG record,
 * plans/sd-card-logging.md): its state 1-sigmas, the residuals INSLIB kept
 * at the last fusion of each aid, and its fusion counters (ins_diag_t, the
 * ahrs and baro_alt filters). Counters run since the filter started. */
typedef struct {
    bool     valid;            /* the INS is initialised                   */
    float    pos_sd_ned[3];    /* [m]                                      */
    float    vel_sd_ned[3];    /* [m/s]                                    */
    float    rpy_sd_rad[3];
    float    gnss_pos_res_m;   /* |position residual| at the last GNSS fusion */
    float    gnss_vel_res_mps;
    float    speed_res_mps;    /* ||v_n|| - z at the last speed fusion      */
    float    body_vel_res_mps[3]; /* predicted - measured, body axes        */
    uint32_t n_gnss_seen, n_gnss_used, n_gnss_rejected_noise, n_gnss_no_anchor, n_gnss_large_residual;
    uint32_t n_ins_downweighted, n_ahrs_downweighted, n_baro_downweighted;
    uint32_t n_auto_zupt, n_fuse_fail, n_overconfident;
} nav_debug_t;

typedef struct {
    uint64_t t_us;         /* when it was published, 0 = filter not started */
    int      mode;         /* nav_suite_mode_t                              */
    bool     rpy_valid;
    float    rpy_rad[3];   /* best source: INS, else AHRS, else ARS         */
    bool     pos_valid;
    double   llh[3];       /* lat [rad], lon [rad], ellipsoid height [m]    */
    bool     pos_sd_valid;
    float    pos_sd_ned[3]; /* the INS position 1-sigma, north east down [m] */
    bool     vel_valid;
    float    vel_ned[3];
    bool     height_valid;
    float    height_m;     /* above the start point, positive up            */
    bool     bias_valid;
    float    gyr_bias[3];  /* rad/s                                         */
    float    acc_bias[3];  /* m/s^2                                         */
    bool     zaru_active;
    int      att_source;   /* nav_att_source_t: the filter rpy_rad came from */
    bool     rpy_sd_valid; /* att_source is INS: its own attitude 1-sigma   */
    float    rpy_sd_rad[3];

    /* Magnetometer AHRS (INSLIB's ahrs filter). */
    bool     ahrs_valid;   /* initialized and healthy                       */
    int32_t  mag_fusion_age_ms; /* since the last magnetometer correction, -1 = none yet */
    bool     mag_declination;   /* a position set the declination: true north */
    bool     mag_on_magnetic_north; /* yaw still carries pre-declination fusion */
    uint32_t n_mag;        /* magnetometer samples given to the filter      */
    uint32_t n_mag_withheld; /* pole: samples kept back, magnetometer untrusted */
    pole_aid_status_t pole; /* survey-pole aiding (pole_aid.h)              */

    /* IMU loss. Once INSLIB's timeout (0.2 s) passes without an IMU sample it
     * stops every filter: mode NONE, no position, velocity or attitude until
     * the IMU is back and the filter has re-initialised. */
    int32_t  imu_age_ms;   /* since the last IMU sample, -1 = none yet      */
    uint32_t n_imu_loss;   /* IMU losses that stopped the filter (nav_suite) */
    uint32_t n_stall_epochs; /* epochs run without an IMU sample            */

    uint32_t n_updates;    /* nav_suite_update() calls                      */
    uint32_t n_gnss;       /* GNSS epochs given to the filter               */
    uint32_t n_gnss_late;  /* GNSS epochs dropped: older than INSLIB's limit */
    uint32_t n_yaw;        /* dual-antenna headings given to the filter     */
    bool     dual;         /* antenna mode the filter was started with      */
    uint32_t n_baro;
    uint32_t n_baro_late;  /* barometer samples dropped: too old            */
    uint32_t n_speed[NAV_SPEED_SOURCES]; /* speed samples given to the filter, per source */
    uint32_t n_speed_late; /* speed samples dropped: older than INSLIB's limit */
    uint32_t n_speed_used; /* INSLIB fused them (ins_diag_t, speed and body velocity) */
    uint32_t n_speed_skipped; /* INSLIB skipped them: too slow, or no history */
    uint32_t update_us_max;  /* longest nav_suite_update() since the last report */
    uint32_t update_us_mean; /* mean over the same interval                 */
    cpu_load_result_t load;  /* core 1 loop load over the last whole second (cpu_load.h) */
    uint32_t n_reinit;     /* filter (re)initialisations                    */
    uint64_t t_reinit_us;  /* time_us_64() of the last one                  */
    uint64_t t_settled_us; /* when this run's startup counts were cleared, 0 = not yet */
    nav_debug_t dbg;       /* for tuning: the SD log's NAV_DEBUG record      */
} nav_output_t;

/* Filter settings from the web config page (settings.h). */
typedef struct {
    float leverarm_m[3];         /* GNSS antenna from the IMU, body FRD */
    float acc_psd;               /* (m/s^2)^2/Hz */
    float gyr_psd;               /* (rad/s)^2/Hz */
    float gyr_bias_rw;           /* rad/s/sqrt(s) */
    float acc_bias_rw;           /* m/s^2/sqrt(s) */
    float automotive_min_speed;  /* m/s, 0 = INSLIB default */
    float max_deadreckoning_s;   /* s, 0 = INSLIB default; a change alone
                                    doesn't restart the filter */
    int   gnss_pos_decim;        /* INSLIB gnss_pos_decimation, 0 = INSLIB
                                    default; applied live like
                                    max_deadreckoning_s */
    float gyr_fixed_bias[3];     /* rad/s, learned at standstills (imu_calib.h) */
    float gyr_misalignment[9];   /* column-major, all zero = identity (imu_calib.h) */
    float acc_misalignment[9];   /* column-major, all zero = identity (imu_calib.h) */
    float acc_fixed_bias[3];     /* m/s^2 */
    float mag_misalignment[9];   /* column-major, all zero = identity (imu_calib.h) */
    float mag_fixed_bias[3];     /* uT, hard iron */
    bool  use_mag;               /* sensors fitted (settings.h): a change restarts */
    bool  use_baro;              /*   the filter, which picks its vertical channel at init */
    /* GNSS course over ground may count as the heading (INSLIB
     * automotive_mode, single antenna only): true on a tractor only. False
     * on a survey pole or a multirotor, where the direction of travel says
     * nothing about where the body points, and on a fixed wing, whose
     * course differs from its heading by the crab angle in a crosswind.
     * From the platform in effect since boot. */
    bool  course_yaw;
    /* INSLIB baro_height_disable: the INS fuses the full 3D GNSS position
     * instead of taking its height from the barometer, where the RTK height
     * is centimetres and the barometer only decimetres; baro_alt still runs
     * as the height during an outage. From the web setting height_src: auto = true on a survey pole
     * (the platform in effect since boot). */
    bool  baro_height_off;
    /* INSLIB's offset filter (local_gnss_cfg), with either height source:
     * min_update_interval_sec, stddev_inflation_factor, rw_stddev_mps and
     * local_stddev_m (this one only without baro_height_off);
     * 0 = INSLIB's default. Web settings, defaults
     * APP_HEIGHT_OFFSET_*. A change restarts the filter. */
    float offset_interval_s;
    float offset_inflation;
    float offset_rw_mps;
    float offset_baro_sd_m;
    /* Survey pole with an antenna height (pole_aid.h): planted-tip
     * constraint, yaw fixes from sway, magnetometer trust gate. With the
     * tip lever arm (IMU to tip, body FRD: the lever arm plus the antenna
     * height along the pole axis, pole_mount.h), both applied live without
     * a filter restart. */
    bool  pole_aid;
    float tip_leverarm_m[3];
} nav_params_t;

/* Samples dropped because a queue to core 1 was full, per queue. Core 1
 * takes GNSS and baro samples only alongside an IMU sample, so GNSS and
 * baro drops that climb while imu stays flat mean no IMU data is flowing. */
typedef struct {
    uint32_t imu;
    uint32_t gnss;
    uint32_t baro;
    uint32_t speed;
} nav_drops_t;

#endif /* NAV_TYPES_H */
