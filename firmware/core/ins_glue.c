#include "ins_glue.h"

#include <math.h>

#include "app_config.h"
#include "imu_calib.h"
#include "nav_api.h"

#define DEG               (180.0 / M_PI)
#define BASELINE_MIN_HIST 5

/* The dual-antenna baseline lengths of the last fixed headings. */
static float s_base_hist[GLUE_BASELINE_HIST];
static unsigned s_base_n, s_base_pos;
static float s_base_median_m;
static uint32_t s_hdg_used, s_hdg_gated;

void glue_sd_floor(uint32_t pos_type, float *hor_m, float *ver_m)
{
    switch (pos_type) {
    case UM980_TYPE_L1_INT:
    case UM980_TYPE_WIDE_INT:
    case UM980_TYPE_NARROW_INT:
        *hor_m = 0.0f;
        *ver_m = 0.0f;
        break;
    case UM980_TYPE_L1_FLOAT:
    case UM980_TYPE_IONOFREE_FLOAT:
    case UM980_TYPE_NARROW_FLOAT:
        *hor_m = APP_GNSS_FLOOR_FLOAT_HOR_M;
        *ver_m = APP_GNSS_FLOOR_FLOAT_VER_M;
        break;
    case UM980_TYPE_PSRDIFF:
    case UM980_TYPE_SBAS:
        *hor_m = APP_GNSS_FLOOR_DGPS_HOR_M;
        *ver_m = APP_GNSS_FLOOR_DGPS_VER_M;
        break;
    default:
        *hor_m = APP_GNSS_FLOOR_SINGLE_HOR_M;
        *ver_m = APP_GNSS_FLOOR_SINGLE_VER_M;
        break;
    }
}

const char *glue_fix_name(uint32_t pos_type)
{
    switch (pos_type) {
    case UM980_TYPE_NONE:           return "none";
    case UM980_TYPE_SINGLE:         return "single";
    case UM980_TYPE_PSRDIFF:        return "dgps";
    case UM980_TYPE_SBAS:           return "sbas";
    case UM980_TYPE_L1_FLOAT:
    case UM980_TYPE_IONOFREE_FLOAT:
    case UM980_TYPE_NARROW_FLOAT:   return "rtk-float";
    case UM980_TYPE_L1_INT:
    case UM980_TYPE_WIDE_INT:
    case UM980_TYPE_NARROW_INT:     return "rtk-fixed";
    default:                        return pos_type >= UM980_TYPE_PPP_CONVERGING ? "ppp" : "other";
    }
}

float glue_median(const float *v, unsigned n)
{
    float s[GLUE_BASELINE_HIST];
    for (unsigned i = 0; i < n; i++) {
        s[i] = v[i];
    }
    for (unsigned i = 1; i < n; i++) { /* insertion sort, n <= 31 at 20 Hz */
        float x = s[i];
        unsigned j = i;
        while (j > 0 && s[j - 1] > x) {
            s[j] = s[j - 1];
            j--;
        }
        s[j] = x;
    }
    return s[n / 2];
}

void glue_gnss(const um980_nav_t *n)
{
    nav_gnss_t g = { 0 };
    double track = n->track_deg / DEG;

    g.t_valid_us = n->t_valid_us;
    g.pos_valid = n->pos_usable;
    g.vel_valid = n->vel_usable;
    g.lat_rad = n->lat_deg / DEG;
    g.lon_rad = n->lon_deg / DEG;
    g.h_ell_m = n->hgt_msl_m + (double)n->undulation_m; /* INSLIB wants ellipsoid height */
    g.pos_sd_ned[0] = n->sd_lat_m;
    g.pos_sd_ned[1] = n->sd_lon_m;
    g.pos_sd_ned[2] = n->sd_hgt_m;
    float floor_hor, floor_ver;
    glue_sd_floor(n->pos_type, &floor_hor, &floor_ver);
    for (int i = 0; i < 2; i++) {
        if (g.pos_sd_ned[i] < floor_hor) {
            g.pos_sd_ned[i] = floor_hor;
        }
    }
    if (g.pos_sd_ned[2] < floor_ver) {
        g.pos_sd_ned[2] = floor_ver;
    }
    g.vel_ned[0] = (float)(n->hor_speed_mps * cos(track));
    g.vel_ned[1] = (float)(n->hor_speed_mps * sin(track));
    g.vel_ned[2] = (float)-n->vert_speed_mps;
    g.vel_sd_ned[0] = n->sd_hor_speed_mps;
    g.vel_sd_ned[1] = n->sd_hor_speed_mps;
    g.vel_sd_ned[2] = n->sd_vert_speed_mps;
    g.week = n->week;
    g.tow_ms = n->tow_ms;

    if (g.pos_valid || g.vel_valid) {
        nav_push_gnss(&g);
    }
    if (g.vel_valid && n->hor_speed_mps >= APP_CALIB_MAG_REF_MIN_SPEED_MPS) {
        /* The course over ground for the gyro turn fit (imu_calib decides by
         * the platform whether it is a heading). */
        float csd = (float)(n->sd_hor_speed_mps / n->hor_speed_mps);
        imu_calib_gnss_heading(n->t_valid_us, (float)remainder(track, 2.0 * M_PI), csd > 0.005f ? csd : 0.005f,
                               true);
    }
    if (g.pos_valid) {
        /* GPS week 0 began on 1980-01-06. */
        float year = 1980.0f + (5.0f + (float)n->week * 7.0f + (float)n->tow_ms / 86400000.0f) / 365.25f;
        imu_calib_set_position(g.lat_rad, g.lon_rad, (float)g.h_ell_m, year);
    }
}

/* A fixed heading whose baseline length agrees with the running median goes
 * to core 1 as the body yaw. The first few fixed epochs only fill the
 * median. */
void glue_heading(const um980_heading_t *h, const settings_t *s)
{
    if (!h->fixed) {
        return;
    }
    bool gate_ok = false;
    if (s_base_n >= BASELINE_MIN_HIST) {
        s_base_median_m = glue_median(s_base_hist, s_base_n);
        gate_ok = fabsf(h->length_m - s_base_median_m) <= s->baseline_gate_m;
    }
    s_base_hist[s_base_pos] = h->length_m;
    s_base_pos = (s_base_pos + 1u) % GLUE_BASELINE_HIST;
    if (s_base_n < GLUE_BASELINE_HIST) {
        s_base_n++;
    }
    if (!gate_ok) {
        if (s_base_n > BASELINE_MIN_HIST) {
            s_hdg_gated++;
        }
        return;
    }

    /* Heading is clockwise from true north, as NED yaw. */
    double yaw = (double)(h->heading_deg - s->baseline_yaw_deg) / DEG;
    yaw = remainder(yaw, 2.0 * M_PI);
    float sd = h->sd_heading_deg;
    float floor_deg = APP_HEADING_SD_FLOOR_DEG_1M / h->length_m;
    if (sd < floor_deg) {
        sd = floor_deg;
    }

    nav_gnss_t g = { 0 };
    g.t_valid_us = h->t_valid_us;
    g.yaw_valid = true;
    g.yaw_rad = (float)yaw;
    g.yaw_sd_rad = (float)(sd / DEG);
    g.week = h->week;
    g.tow_ms = h->tow_ms;
    if (nav_push_gnss(&g)) {
        s_hdg_used++;
    }
    imu_calib_gnss_heading(h->t_valid_us, (float)yaw, (float)(sd / DEG), false);
}

void glue_heading_stats(glue_heading_stats_t *out)
{
    out->median_m = s_base_median_m;
    out->used = s_hdg_used;
    out->gated = s_hdg_gated;
}

void glue_imu_to_nav(const tm210_sample_t *is, const tm210_stats_t *st, nav_imu_t *out)
{
    out->t_us = is->t_us;
    out->dt_s = is->dt_s;
    for (int i = 0; i < 3; i++) {
        out->acc[i] = is->acc[i];
        out->gyr[i] = is->gyr[i];
        out->mag[i] = is->mag[i];
    }
    out->mag_new = is->mag_new;
    imu_calib_correct(out->gyr, st);
}
