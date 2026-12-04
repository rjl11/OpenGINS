/* $PAOGI formatter (paogi.h). */
#include "paogi.h"

#include <math.h>
#include <string.h>

#include "nmea_fmt.h"

static bool s_enabled = true;

void paogi_set_enabled(bool on) { s_enabled = on; }
bool paogi_enabled(void) { return s_enabled; }

#define DEG    57.29577951308232
#define DAY_MS 86400000LL
/* 1980-01-06 in days since 1970-01-01. */
#define GPS_EPOCH_DAYS 3657

/* Civil date from days since 1970-01-01 (H. Hinnant's days_from_civil, inverted). */
static void civil_date(int64_t z, paogi_fix_t *f)
{
    z += 719468;
    int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    int64_t doe = z - era * 146097;
    int64_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    int64_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    int64_t mp = (5 * doy + 2) / 153;
    int64_t d = doy - (153 * mp + 2) / 5 + 1;
    int64_t m = mp < 10 ? mp + 3 : mp - 9;
    int64_t y = yoe + era * 400 + (m <= 2);
    f->date_valid = true;
    f->year = (uint16_t)y;
    f->month = (uint8_t)m;
    f->day = (uint8_t)d;
}

void paogi_fill(const paogi_in_t *in, paogi_fix_t *f)
{
    memset(f, 0, sizeof *f);
    f->sats = -1;
    f->hdop = -1.0f;
    f->age_s = -1.0f;

    /* UTC from the last epoch's GPS time, moved on to the filter output's
     * time when that is the source. Integer milliseconds: a float time of
     * week is too coarse late in the week. */
    if (in->have_nav) {
        int64_t ms = (int64_t)in->tow_ms - (int64_t)in->leap_s * 1000;
        if (in->pos_from_ins) ms += in->ins_dt_ms;
        f->time_valid = true;
        f->utc_ms = (uint32_t)(((ms % DAY_MS) + DAY_MS) % DAY_MS);
        f->sats = in->sats;
        if (in->week > 0) {
            /* Days since 1980-01-06 (GPS time zero), floored. */
            int64_t days = (int64_t)in->week * 7 + (ms >= 0 ? ms / DAY_MS : -((-ms + DAY_MS - 1) / DAY_MS));
            civil_date(days + GPS_EPOCH_DAYS, f);
        }
    }
    if (in->hdop_valid) f->hdop = in->hdop;
    if (in->gnss_fresh && in->diff_age_s > 0.0f) f->age_s = in->diff_age_s;

    /* The ground point (or the antenna without an antenna height): we
     * correct for the antenna height, AgOpenGPS is set to 0. */
    if (in->have_pos) {
        f->pos_valid = true;
        f->lat_deg = in->lat_deg;
        f->lon_deg = in->lon_deg;
        f->alt_msl_m = in->h_ell_m - (in->have_undulation ? (double)in->undulation_m : 0.0);
        f->geoid_sep_valid = in->have_undulation;
        f->geoid_sep_m = in->undulation_m;
        if (in->have_sd) {
            f->sd_valid = true;
            f->sd_lat_m = in->sd_n_m;
            f->sd_lon_m = in->sd_e_m;
            f->sd_alt_m = in->sd_d_m;
        }
        f->quality = (!in->pos_from_ins || in->gnss_fresh) ? in->rx_quality : 6;
    }

    if (in->pos_from_ins && in->ins_vel_valid) {
        f->speed_valid = true;
        f->speed_mps = hypotf(in->vel_n_mps, in->vel_e_mps);
        if (f->speed_mps >= PAOGI_COURSE_MIN_MPS) {
            f->course_valid = true;
            f->course_deg = (float)(atan2(in->vel_e_mps, in->vel_n_mps) * DEG);
        }
    } else if (!in->pos_from_ins && in->rx_speed_valid) {
        f->speed_valid = true;
        f->speed_mps = in->rx_speed_mps;
        if (f->speed_mps >= PAOGI_COURSE_MIN_MPS) {
            f->course_valid = true;
            f->course_deg = in->rx_track_deg;
        }
    }

    /* Roll and pitch from the filter's best attitude source; the heading
     * only from the INS while it navigates (a magnetometer yaw is no
     * steering heading), and only once its yaw is known well enough: with
     * a single antenna the yaw is not observable before the vehicle moves. */
    double roll = 0.0, pitch = 0.0;
    if (in->att_valid) {
        roll = in->roll_rad;
        pitch = in->pitch_rad;
        f->att_valid = true;
        f->roll_deg = (float)(roll * DEG);
        f->pitch_deg = (float)(pitch * DEG);
        if (in->pos_from_ins && in->heading_ok && in->yaw_sd_deg >= 0.0f &&
            in->yaw_sd_deg <= in->heading_max_sd_deg) {
            f->heading_valid = true;
            f->heading_deg = (float)(in->yaw_rad * DEG);
        }
    }

    /* Yaw rate: the mean gyro less the filter's bias, turned into the rate
     * of the ZYX yaw (clockwise, NED): (q sin(roll) + r cos(roll)) / cos(pitch). */
    if (in->gyr_n > 0) {
        double q = in->gyr_sum[1] / in->gyr_n, r = in->gyr_sum[2] / in->gyr_n;
        if (in->bias_valid) {
            q -= in->gyr_bias[1];
            r -= in->gyr_bias[2];
        }
        double cp = cos(pitch);
        if (fabs(cp) > 0.1) f->yaw_rate_dps = (float)((q * sin(roll) + r * cos(roll)) / cp * DEG);
    }
}

size_t paogi_format(const paogi_fix_t *f, char *buf, size_t cap)
{
    nmea_out_t o = { buf, cap, 0, cap > 0 };
    nmea_put(&o, "$PAOGI");

    /* 1 time hhmmss.ss */
    nmea_put_time(&o, f->time_valid, f->utc_ms);

    /* 2-5 lat, N/S, lon, E/W */
    if (f->pos_valid) {
        nmea_put_coord(&o, f->lat_deg, 2, 'N', 'S');
        nmea_put_coord(&o, f->lon_deg, 3, 'E', 'W');
    } else {
        nmea_put(&o, ",,,,");
    }

    /* 6 fix, 7 sats, 8 hdop */
    nmea_put(&o, ",%d", f->quality);
    if (f->sats >= 0) nmea_put(&o, ",%d", f->sats); else nmea_put(&o, ",");
    if (f->hdop >= 0.0f) nmea_put_fixed(&o, f->hdop, 1); else nmea_put(&o, ",");

    /* 9 alt, 10 age */
    if (f->pos_valid) nmea_put_fixed(&o, f->alt_msl_m, 3); else nmea_put(&o, ",");
    if (f->age_s >= 0.0f) nmea_put_fixed(&o, f->age_s, 1); else nmea_put(&o, ",");

    /* 11 speed, knots */
    if (f->speed_valid) nmea_put_fixed(&o, f->speed_mps / 0.514444, 3); else nmea_put(&o, ",");

    /* 12 heading 0..359.99, rounded before the wrap */
    if (f->heading_valid) nmea_put_angle(&o, f->heading_deg); else nmea_put(&o, ",");

    /* 13 roll, 14 pitch */
    if (f->att_valid) {
        nmea_put_fixed(&o, f->roll_deg, 2);
        nmea_put_fixed(&o, f->pitch_deg, 2);
    } else {
        nmea_put(&o, ",,");
    }

    /* 15 yaw rate */
    nmea_put_fixed(&o, f->yaw_rate_dps, 2);

    return nmea_finish(&o);
}
