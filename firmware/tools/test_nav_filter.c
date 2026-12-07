/* Host test of the filter logic (core/nav_filter.c) with INSLIB: a static
 * unit with RTK fixes converges onto them, and an IMU loss stops the filter
 * (mode NONE). Exits 0 when all checks pass. Build line in
 * run_host_tests.sh. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "nav_filter.h"

uint64_t host_time_us;

static int s_fail;

#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

#define D2R     0.017453292519943295
#define R_EARTH 6378137.0
#define LAT_DEG 59.0
#define LON_DEG 18.0
#define H_M     50.0

static nav_gnss_t s_gnss;
static bool s_gnss_ready;
static unsigned s_episodes;

static bool pop_gnss(nav_gnss_t *g)
{
    if (!s_gnss_ready) return false;
    *g = s_gnss;
    s_gnss_ready = false;
    return true;
}
static bool pop_none_baro(nav_baro_t *b) { (void)b; return false; }
static bool pop_none_speed(nav_speed_t *s) { (void)s; return false; }
static void pole_episode(const pole_episode_t *ep) { (void)ep; s_episodes++; }

int main(void)
{
    nav_params_t p;
    memset(&p, 0, sizeof p);
    p.acc_psd = APP_ACC_PSD;
    p.gyr_psd = APP_GYR_PSD;
    p.gyr_bias_rw = APP_GYR_BIAS_RW;
    p.acc_bias_rw = APP_ACC_BIAS_RW;
    p.course_yaw = true;
    p.use_mag = false;
    p.use_baro = false;

    const nav_filter_io_t io = { pop_gnss, pop_none_baro, pop_none_speed, pole_episode };
    uint64_t t = 1000000u;
    host_time_us = t;
    nav_filter_start(NAV_ANT_SINGLE, &p, t, &io);

    /* 120 s static at 800 Hz, a fix every 50 ms. */
    const uint64_t dt_us = 1250u;
    for (unsigned i = 0; i < 120u * 800u; i++) {
        t += dt_us;
        host_time_us = t;
        if (i % 40u == 0) {
            memset(&s_gnss, 0, sizeof s_gnss);
            s_gnss.t_valid_us = t;
            s_gnss.pos_valid = true;
            s_gnss.vel_valid = true;
            s_gnss.lat_rad = LAT_DEG * D2R;
            s_gnss.lon_rad = LON_DEG * D2R;
            s_gnss.h_ell_m = H_M;
            s_gnss.pos_sd_ned[0] = s_gnss.pos_sd_ned[1] = 0.02f;
            s_gnss.pos_sd_ned[2] = 0.05f;
            s_gnss.vel_sd_ned[0] = s_gnss.vel_sd_ned[1] = s_gnss.vel_sd_ned[2] = 0.05f;
            s_gnss.week = 2400;
            s_gnss.tow_ms = (uint32_t)(t / 1000u);
            s_gnss_ready = true;
        }
        nav_imu_t imu;
        memset(&imu, 0, sizeof imu);
        imu.t_us = t;
        imu.dt_s = (float)dt_us * 1e-6f;
        imu.acc[2] = -9.80665f; /* specific force, FRD, level */
        nav_filter_imu(&imu);
    }

    nav_output_t o;
    nav_filter_output(t, &o);
    printf("mode %d pos_valid %d n_gnss %u n_updates %u  dlat %.3f m dlon %.3f m dh %.3f m\n", o.mode,
           o.pos_valid, (unsigned)o.n_gnss, (unsigned)o.n_updates, (o.llh[0] - LAT_DEG * D2R) * R_EARTH,
           (o.llh[1] - LON_DEG * D2R) * R_EARTH * cos(LAT_DEG * D2R), o.llh[2] - H_M);
    CHECK(o.pos_valid);
    CHECK(fabs((o.llh[0] - LAT_DEG * D2R) * R_EARTH) < 0.10);
    CHECK(fabs((o.llh[1] - LON_DEG * D2R) * R_EARTH * cos(LAT_DEG * D2R)) < 0.10);
    CHECK(fabs(o.llh[2] - H_M) < 0.2);
    CHECK(o.n_gnss > 2000);
    CHECK(o.n_updates == 120u * 800u);

    /* IMU lost: idle epochs every 10 ms for 0.3 s. */
    bool none = false;
    unsigned ran = 0;
    for (int k = 0; k < 30; k++) {
        t += 10000u;
        host_time_us = t;
        if (nav_filter_idle(t)) ran++;
        nav_filter_output(t, &o);
        none = none || o.mode == 0;
    }
    printf("stall epochs %u (ran %u), mode %d\n", (unsigned)o.n_stall_epochs, ran, o.mode);
    CHECK(o.n_stall_epochs >= 1 && ran == o.n_stall_epochs);
    CHECK(none);
    CHECK(o.imu_age_ms >= 290);

    if (s_fail == 0) printf("ok: nav_filter\n");
    return s_fail != 0;
}
