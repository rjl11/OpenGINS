/* Host test of the position the outputs use (core/position.c): the INS,
 * the receiver or none, the ground point and the boot platform. Exits 0
 * when all checks pass. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "position.h"
#include "tm210.h"

uint64_t host_time_us;

/* position.c's calls outside the modules linked here. */
void pole_mount_axis(float u[3]) { u[0] = 0.0f; u[1] = 0.0f; u[2] = 1.0f; }
bool front_imu_tilt(const front_imu_t *f, uint64_t now, uint64_t max_age_us, float *roll, float *pitch)
{ (void)f; (void)now; (void)max_age_us; (void)roll; (void)pitch; return false; }
/* ins_glue.c's (glue_fix_name). */
bool nav_push_gnss(const nav_gnss_t *s) { (void)s; return true; }
void imu_calib_gnss_heading(uint64_t t_us, float yaw_rad, float sd_rad, bool is_course)
{ (void)t_us; (void)yaw_rad; (void)sd_rad; (void)is_course; }
void imu_calib_set_position(double lat_rad, double lon_rad, float h_m, float year)
{ (void)lat_rad; (void)lon_rad; (void)h_m; (void)year; }
void imu_calib_correct(float gyr[3], const tm210_stats_t *st) { (void)gyr; (void)st; }

static int s_fail;

#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

#define DEG_PER_RAD (180.0 / M_PI)

int main(void)
{
    settings_t s;
    settings_defaults(&s);
    s.ant_height_m = 0.0f;
    for (int i = 0; i < 3; i++) s.leverarm_m[i] = 0.0f;
    um980_nav_t nav;
    memset(&nav, 0, sizeof nav);
    lidar_range_t lr;
    lidar_range_init(&lr, 100000u, 300000u);
    position_in_t in = { &s, APP_PLATFORM_TRACTOR, &nav, &lr, false, NULL };

    const uint64_t now = 100000000u;
    nav_output_t o;
    memset(&o, 0, sizeof o);
    o.t_us = now - 50000u;
    o.pos_valid = true;
    o.imu_age_ms = 5;
    o.llh[0] = 59.0 / DEG_PER_RAD;
    o.llh[1] = 17.0 / DEG_PER_RAD;
    o.llh[2] = 40.0;
    best_pos_t b;

    position_best(&in, &o, now, &b);
    CHECK(strcmp(b.source, "ins") == 0);
    CHECK(!b.ground);
    CHECK(fabs(b.lat_deg - 59.0) < 1e-9 && fabs(b.lon_deg - 17.0) < 1e-9);

    /* The output too old, a usable fix in time: the receiver's. */
    o.t_us = now - POS_OUT_FRESH_US - 1u;
    nav.pos_usable = true;
    nav.t_valid_us = now - POS_GNSS_FRESH_US + 1000u;
    nav.pos_type = UM980_TYPE_NARROW_INT;
    nav.lat_deg = 58.5;
    nav.lon_deg = 16.5;
    position_best(&in, &o, now, &b);
    CHECK(strcmp(b.source, "gnss") == 0);
    CHECK(strcmp(b.fix, "rtk-fixed") == 0);
    CHECK(b.lat_deg == 58.5 && b.lon_deg == 16.5);

    /* Neither. */
    nav.t_valid_us = now - POS_GNSS_FRESH_US - 1u;
    position_best(&in, &o, now, &b);
    CHECK(strcmp(b.source, "none") == 0);

    /* Live settings say pole with the lidar, but the boot platform is the
     * tractor: a fixed 2 m ground point, not a rodless hold. */
    o.t_us = now - 50000u;
    s.ant_height_m = 2.0f;
    s.platform_p1 = APP_PLATFORM_POLE + 1u;
    s.pole_len_src = SETTINGS_POLE_LEN_LIDAR;
    position_best(&in, &o, now, &b);
    CHECK(strcmp(b.source, "ins") == 0);
    CHECK(!b.rodless && b.hold == NULL);
    CHECK(b.ground && b.ant_height_m == 2.0f);
    CHECK(fabs(b.h_ell_m - 38.0) < 1e-6);

    /* Booted as the pole: rodless without a range holds the position. */
    in.boot_platform = APP_PLATFORM_POLE;
    position_best(&in, &o, now, &b);
    CHECK(strcmp(b.source, "none") == 0 && b.rodless);
    CHECK(b.hold != NULL && strcmp(b.hold, "no range") == 0);

    if (s_fail == 0) printf("ok: position\n");
    return s_fail != 0;
}
