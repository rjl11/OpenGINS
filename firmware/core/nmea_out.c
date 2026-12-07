/* GGA and RMC sentences (nmea_out.h). */
#include "nmea_out.h"

#include "nmea_fmt.h"

size_t nmea_out_gga(const paogi_fix_t *f, char *buf, size_t cap)
{
    nmea_out_t o = { buf, cap, 0, cap > 0 };
    nmea_put(&o, "$GNGGA");
    nmea_put_time(&o, f->time_valid, f->utc_ms);
    if (f->pos_valid) {
        nmea_put_coord(&o, f->lat_deg, 2, 'N', 'S');
        nmea_put_coord(&o, f->lon_deg, 3, 'E', 'W');
    } else {
        nmea_put(&o, ",,,,");
    }
    nmea_put(&o, ",%d", f->pos_valid ? f->quality : 0);
    if (f->sats >= 0) nmea_put(&o, ",%02d", f->sats); else nmea_put(&o, ",");
    if (f->hdop >= 0.0f) nmea_put_fixed(&o, f->hdop, 1); else nmea_put(&o, ",");
    if (f->pos_valid) {
        nmea_put_fixed(&o, f->alt_msl_m, 3);
        nmea_put(&o, ",M");
    } else {
        nmea_put(&o, ",,");
    }
    if (f->pos_valid && f->geoid_sep_valid) {
        nmea_put_fixed(&o, f->geoid_sep_m, 3);
        nmea_put(&o, ",M");
    } else {
        nmea_put(&o, ",,");
    }
    if (f->age_s >= 0.0f) nmea_put_fixed(&o, f->age_s, 1); else nmea_put(&o, ",");
    nmea_put(&o, ","); /* reference station ID */
    return nmea_finish(&o);
}

static char rmc_mode(const paogi_fix_t *f)
{
    if (!f->pos_valid) return 'N';
    switch (f->quality) {
    case 1:  return 'A';
    case 2:  return 'D';
    case 4:  return 'R';
    case 5:  return 'F';
    case 6:  return 'E';
    default: return 'N';
    }
}

size_t nmea_out_rmc(const paogi_fix_t *f, char *buf, size_t cap)
{
    nmea_out_t o = { buf, cap, 0, cap > 0 };
    char mode = rmc_mode(f);
    nmea_put(&o, "$GNRMC");
    nmea_put_time(&o, f->time_valid, f->utc_ms);
    nmea_put(&o, ",%c", mode != 'N' ? 'A' : 'V');
    if (f->pos_valid) {
        nmea_put_coord(&o, f->lat_deg, 2, 'N', 'S');
        nmea_put_coord(&o, f->lon_deg, 3, 'E', 'W');
    } else {
        nmea_put(&o, ",,,,");
    }
    if (f->speed_valid) nmea_put_fixed(&o, f->speed_mps / 0.514444, 3); else nmea_put(&o, ",");
    if (f->course_valid) nmea_put_angle(&o, f->course_deg); else nmea_put(&o, ",");
    if (f->date_valid && f->time_valid) {
        nmea_put(&o, ",%02u%02u%02u", (unsigned)f->day, (unsigned)f->month, (unsigned)(f->year % 100u));
    } else {
        nmea_put(&o, ",");
    }
    nmea_put(&o, ",,"); /* magnetic variation and its direction */
    nmea_put(&o, ",%c", mode);
    return nmea_finish(&o);
}

size_t nmea_out_gst(const paogi_fix_t *f, char *buf, size_t cap)
{
    nmea_out_t o = { buf, cap, 0, cap > 0 };
    nmea_put(&o, "$GNGST");
    nmea_put_time(&o, f->time_valid, f->utc_ms);
    nmea_put(&o, ","); /* RMS of the pseudorange residuals */
    if (f->pos_valid && f->sd_valid) {
        bool ns = f->sd_lat_m >= f->sd_lon_m;
        nmea_put_fixed(&o, ns ? f->sd_lat_m : f->sd_lon_m, 3);
        nmea_put_fixed(&o, ns ? f->sd_lon_m : f->sd_lat_m, 3);
        nmea_put(&o, ns ? ",0.0" : ",90.0");
        nmea_put_fixed(&o, f->sd_lat_m, 3);
        nmea_put_fixed(&o, f->sd_lon_m, 3);
        nmea_put_fixed(&o, f->sd_alt_m, 3);
    } else {
        nmea_put(&o, ",,,,,,");
    }
    return nmea_finish(&o);
}
