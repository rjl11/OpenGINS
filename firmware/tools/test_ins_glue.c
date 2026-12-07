/* Host test of the GNSS glue helpers (core/ins_glue.c): the sigma floors
 * per fix type, the median and the fix names. Exits 0 when all checks
 * pass. */
#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "ins_glue.h"

uint64_t host_time_us;

/* ins_glue.c's calls into the filter queue and the calibration. */
bool nav_push_gnss(const nav_gnss_t *s) { (void)s; return true; }
void imu_calib_gnss_heading(uint64_t t_us, float yaw_rad, float sd_rad, bool is_course)
{ (void)t_us; (void)yaw_rad; (void)sd_rad; (void)is_course; }
void imu_calib_set_position(double lat_rad, double lon_rad, float h_m, float year)
{ (void)lat_rad; (void)lon_rad; (void)h_m; (void)year; }
void imu_calib_correct(float gyr[3], const tm210_stats_t *st) { (void)gyr; (void)st; }

static int s_fail;

#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

int main(void)
{
    float h, v;
    glue_sd_floor(UM980_TYPE_NARROW_INT, &h, &v);
    CHECK(h == 0.0f && v == 0.0f);
    glue_sd_floor(UM980_TYPE_L1_INT, &h, &v);
    CHECK(h == 0.0f && v == 0.0f);
    glue_sd_floor(UM980_TYPE_NARROW_FLOAT, &h, &v);
    CHECK(h == APP_GNSS_FLOOR_FLOAT_HOR_M && v == APP_GNSS_FLOOR_FLOAT_VER_M);
    glue_sd_floor(UM980_TYPE_PSRDIFF, &h, &v);
    CHECK(h == APP_GNSS_FLOOR_DGPS_HOR_M && v == APP_GNSS_FLOOR_DGPS_VER_M);
    glue_sd_floor(UM980_TYPE_SBAS, &h, &v);
    CHECK(h == APP_GNSS_FLOOR_DGPS_HOR_M && v == APP_GNSS_FLOOR_DGPS_VER_M);
    glue_sd_floor(UM980_TYPE_SINGLE, &h, &v);
    CHECK(h == APP_GNSS_FLOOR_SINGLE_HOR_M && v == APP_GNSS_FLOOR_SINGLE_VER_M);

    const float a[3] = { 3, 1, 2 }, b[4] = { 4, 1, 3, 2 };
    CHECK(glue_median(a, 3) == 2.0f);
    /* The upper middle of an even count, as main.c's median always took. */
    CHECK(glue_median(b, 4) == 3.0f);

    CHECK(strcmp(glue_fix_name(UM980_TYPE_NONE), "none") == 0);
    CHECK(strcmp(glue_fix_name(UM980_TYPE_SINGLE), "single") == 0);
    CHECK(strcmp(glue_fix_name(UM980_TYPE_PSRDIFF), "dgps") == 0);
    CHECK(strcmp(glue_fix_name(UM980_TYPE_SBAS), "sbas") == 0);
    CHECK(strcmp(glue_fix_name(UM980_TYPE_NARROW_FLOAT), "rtk-float") == 0);
    CHECK(strcmp(glue_fix_name(UM980_TYPE_NARROW_INT), "rtk-fixed") == 0);
    CHECK(strcmp(glue_fix_name(UM980_TYPE_PPP_CONVERGING), "ppp") == 0);
    CHECK(strcmp(glue_fix_name(5), "other") == 0);

    if (s_fail == 0) printf("ok: ins_glue\n");
    return s_fail != 0;
}
