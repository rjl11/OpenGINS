#include "position.h"

#include <math.h>
#include <string.h>

#include "app_config.h"
#include "ground_point.h"
#include "ins_glue.h"
#include "pole_mount.h"

#define DEG (180.0 / M_PI)

/* now - t, 0 if t is later: the caller's now may be from before the
 * output or the epoch was taken. */
static uint64_t age_us(uint64_t now, uint64_t t) { return t > now ? 0 : now - t; }

void position_best(const position_in_t *in, const nav_output_t *o, uint64_t now, best_pos_t *b)
{
    const settings_t *s = in->settings;
    const um980_nav_t *nav = in->last_nav;
    const unsigned plat = (unsigned)in->boot_platform;

    memset(b, 0, sizeof *b);
    b->source = "none";
    bool imu_live = o->imu_age_ms >= 0 && o->imu_age_ms < POS_IMU_FRESH_MS;
    if (o->t_us != 0 && age_us(now, o->t_us) < POS_OUT_FRESH_US && o->pos_valid && imu_live) {
        b->source = "ins";
        b->lat_deg = o->llh[0] * DEG;
        b->lon_deg = o->llh[1] * DEG;
        b->h_ell_m = o->llh[2];
    } else if (nav->pos_usable && age_us(now, nav->t_valid_us) < POS_GNSS_FRESH_US) {
        b->source = "gnss";
        b->fix = glue_fix_name(nav->pos_type);
        b->lat_deg = nav->lat_deg;
        b->lon_deg = nav->lon_deg;
        b->h_ell_m = nav->hgt_msl_m + (double)nav->undulation_m;
    }

    /* Ground point: the antenna height below the antenna (the filter's
     * IMU point is first moved to the antenna by the lever arm). Along the
     * body axes while the INS attitude is good enough
     * (APP_GROUND_TILT_MAX_SD_DEG), else straight down, as for a levelled
     * pole: the AHRS / ARS attitudes have no uncertainty to check, and a
     * wrong yaw would throw a leaning pole's tip the wrong way. */
    const bool rodless = settings_rodless(s, plat);
    float h_ant = settings_ant_height(s, plat);
    if (b->source[0] == 'n') return;
    bool ins = b->source[0] == 'i';
    double rpy[3] = { o->rpy_rad[0], o->rpy_rad[1], o->rpy_rad[2] };
    double llh[3] = { b->lat_deg / DEG, b->lon_deg / DEG, b->h_ell_m };

    /* The antenna ($PAOGI sends it when there is no ground point): the
     * filter's IMU point moved by the lever arm, or the receiver's fix. The
     * lever arm is turned with the filter's attitude whenever there is one;
     * the tilt gate below is for the pole's tip, not for the lever arm,
     * whose horizontal part would be lost straight down. */
    if (ins) {
        double ant[3];
        ground_point(llh, o->rpy_valid ? rpy : NULL, s->leverarm_m, ant);
        b->ant_lat_deg = ant[0] * DEG;
        b->ant_lon_deg = ant[1] * DEG;
        b->ant_h_ell_m = ant[2];
    } else {
        b->ant_lat_deg = b->lat_deg;
        b->ant_lon_deg = b->lon_deg;
        b->ant_h_ell_m = b->h_ell_m;
    }
    if (rodless) {
        /* The pole length from the lidar. Without a good range there is no
         * position at all: never the antenna, never the rod's length. */
        b->rodless = true;
        lidar_range_out_t lr;
        if (!in->lidar_ok || !lidar_range_get(in->lidar, now, &lr)) {
            b->hold = "no range";
            b->source = "none";
            return;
        }
        h_ant = lidar_rodless_height(lr.range_m, s->lidar_offset_m);
        b->range_sd_m = lr.sd_m;
    }
    if (!(h_ant > 0.0f)) return; /* no ground point: lat/lon/h stay the output */
    /* The pole axis in the body frame (pole_mount.h): the body down axis
     * unless a learned one is in use. */
    float u[3];
    pole_mount_axis(u);
    const double *att = NULL;
    b->axis_sd_deg = -1.0f;
    if (o->rpy_valid) {
        /* The pole's tilt: the axis turned to NED, against the vertical. */
        double cr = cos(rpy[0]), sr = sin(rpy[0]), cp = cos(rpy[1]), sp = sin(rpy[1]);
        double cz = -sp * u[0] + sr * cp * u[1] + cr * cp * u[2];
        b->tilt_deg = (float)(acos(cz > 1.0 ? 1.0 : (cz < -1.0 ? -1.0 : cz)) * DEG);
        if (o->rpy_sd_valid) {
            b->axis_sd_deg = (float)(ground_axis_sd(rpy, o->rpy_sd_rad) * DEG);
            if (b->axis_sd_deg <= APP_GROUND_TILT_MAX_SD_DEG) att = rpy;
        }
    }
    /* Rodless: a hand-held unit is not levelled, so straight down would put
     * the point range * sin(tilt) off (26 cm at 1.5 m and 10 deg). No
     * attitude passing the gate, no position. */
    if (rodless && att == NULL) {
        b->hold = "no attitude";
        b->source = "none";
        return;
    }
    /* From the antenna, along the axis with an attitude; straight down
     * without one: a levelled pole's axis is the true vertical, not the
     * IMU's. */
    float off[3] = { 0.0f, 0.0f, h_ant };
    if (att) {
        for (int i = 0; i < 3; i++) off[i] = h_ant * u[i];
    }
    double ant[3] = { b->ant_lat_deg / DEG, b->ant_lon_deg / DEG, b->ant_h_ell_m }, gp[3];
    /* Tractor with a front unit and a roll centre set: the part below the
     * cab's roll centre follows the chassis (the TM171), not the cab. */
    const float h_rc = s->cab_roll_centre_m;
    float ch_roll, ch_pitch;
    if (att != NULL && plat == APP_PLATFORM_TRACTOR && h_rc > 0.0f && h_rc < h_ant &&
        front_imu_tilt(in->fimu, now, 500000u, &ch_roll, &ch_pitch)) {
        ground_point_cab(ant, att, ch_roll, ch_pitch, h_ant, h_rc, gp);
        b->cab = true;
        b->chassis_roll_deg = (float)(ch_roll * DEG);
        b->chassis_pitch_deg = (float)(ch_pitch * DEG);
    } else {
        ground_point(ant, att, off, gp);
    }
    b->ground = true;
    b->ant_height_m = h_ant;
    b->tilted = att != NULL;
    b->lat_deg = gp[0] * DEG;
    b->lon_deg = gp[1] * DEG;
    b->h_ell_m = gp[2];
}
