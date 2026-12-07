/* The position the outputs use (the status report, /status.json, $PAOGI,
 * SW Maps; moved from main.c): the filter's while it runs on a live IMU,
 * else the receiver's own fix. INSLIB has no GNSS-only mode: after an IMU
 * loss it stops (mode NONE) until the IMU is back. On the tractor and the
 * survey pole with an antenna height, the ground point below the antenna
 * (ground_point.h); on the rodless pole the height is the lidar's range
 * (lidar_range.h). Host test firmware/tools/test_position.c. */
#ifndef POSITION_H
#define POSITION_H

#include <stdbool.h>
#include <stdint.h>

#include "front_imu.h"
#include "lidar_range.h"
#include "nav_types.h"
#include "settings.h"
#include "um980_bin.h"

#define POS_IMU_FRESH_MS   200   /* INSLIB's IMU-loss timeout */
#define POS_OUT_FRESH_US   1000000u
#define POS_GNSS_FRESH_US  2000000u

typedef struct {
    const char *source;    /* "ins", "gnss" or "none" */
    const char *fix;       /* the receiver's fix type when source is gnss */
    double      lat_deg, lon_deg, h_ell_m;
    /* Tractor / pole with ant_height_m above 0: lat/lon/h above are the
     * ground point below the antenna. The antenna itself is in ant_*
     * whenever source is not none, with or without a ground point. */
    bool        ground;
    float       ant_height_m;
    bool        cab;       /* the cab-roll ground point (ground_point_cab()) */
    float       chassis_roll_deg, chassis_pitch_deg; /* the TM171's, when cab */
    bool        tilted;    /* the ground point used the attitude (gate passed) */
    float       tilt_deg;  /* body down axis from the vertical, if an attitude */
    float       axis_sd_deg; /* its 1-sigma from the INS, -1 = no INS attitude */
    double      ant_lat_deg, ant_lon_deg, ant_h_ell_m;
    /* Rodless pole (settings_rodless()): ant_height_m is the lidar's range
     * plus its offset, range_sd_m the range's 1-sigma. hold names why there
     * is no position although the antenna has one ("no range", "no
     * attitude"), else NULL. */
    bool        rodless;
    float       range_sd_m;
    const char *hold;
} best_pos_t;

typedef struct {
    const settings_t  *settings;      /* the live settings */
    int                boot_platform; /* APP_PLATFORM_*, in effect since boot */
    const um980_nav_t *last_nav;      /* the receiver's last epoch */
    lidar_range_t     *lidar;         /* the rodless pole's range */
    bool               lidar_ok;      /* the TF-Luna is running */
    front_imu_t       *fimu;          /* the TM171, for the cab-roll ground point */
} position_in_t;

void position_best(const position_in_t *in, const nav_output_t *o, uint64_t now, best_pos_t *b);

#endif
