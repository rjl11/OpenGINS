/*
 * NMEA field writers shared by the $PAOGI formatter (paogi.c) and the
 * GGA / RMC sentences for Bluetooth (nmea_out.c). Header-only and pure C,
 * so each host test needs no extra source file.
 *
 * Numbers are rounded, not cut, from scaled integers; latitude and longitude
 * are rounded in minutes before degrees and minutes are split, so
 * 59.99999999' carries into the degrees.
 */
#ifndef NMEA_FMT_H
#define NMEA_FMT_H

#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

typedef struct {
    char  *b;
    size_t cap, n;
    bool   ok;
} nmea_out_t;

static inline void nmea_put(nmea_out_t *o, const char *fmt, ...)
{
    if (!o->ok) return;
    va_list ap;
    va_start(ap, fmt);
    int r = vsnprintf(o->b + o->n, o->cap - o->n, fmt, ap);
    va_end(ap);
    if (r < 0 || (size_t)r >= o->cap - o->n) {
        o->ok = false;
        return;
    }
    o->n += (size_t)r;
}

static const int64_t nmea_pow10[] = { 1, 10, 100, 1000, 10000, 100000, 1000000, 10000000 };

/* ",value" with dec decimals, rounded half away from zero. */
static inline void nmea_put_fixed(nmea_out_t *o, double v, int dec)
{
    int64_t u = llround(v * (double)nmea_pow10[dec]);
    const char *sign = u < 0 ? "-" : "";
    if (u < 0) u = -u;
    if (dec == 0) {
        nmea_put(o, ",%s%lld", sign, (long long)u);
    } else {
        nmea_put(o, ",%s%lld.%0*lld", sign, (long long)(u / nmea_pow10[dec]), dec, (long long)(u % nmea_pow10[dec]));
    }
}

/* ",DDMM.MMMMMMM,H" with deg_w digits of degrees and 7 decimals of minutes. */
static inline void nmea_put_coord(nmea_out_t *o, double deg, int deg_w, char pos, char neg)
{
    const int64_t per_min = nmea_pow10[7];
    int64_t u = llround(fabs(deg) * 60.0 * (double)per_min); /* rounded first */
    int64_t d = u / (60 * per_min);
    int64_t rem = u % (60 * per_min);
    nmea_put(o, ",%0*lld%02lld.%07lld,%c", deg_w, (long long)d, (long long)(rem / per_min),
             (long long)(rem % per_min), deg < 0.0 ? neg : pos);
}

/* ",hhmmss.ss" from UTC milliseconds of the day, or "," when not valid. */
static inline void nmea_put_time(nmea_out_t *o, bool valid, uint32_t utc_ms)
{
    if (!valid) {
        nmea_put(o, ",");
        return;
    }
    uint32_t cs = ((utc_ms + 5u) / 10u) % 8640000u;
    nmea_put(o, ",%02lu%02lu%02lu.%02lu", (unsigned long)(cs / 360000u), (unsigned long)(cs / 6000u % 60u),
             (unsigned long)(cs / 100u % 60u), (unsigned long)(cs % 100u));
}

/* ",ddd.dd" for an angle in 0 .. 359.99, rounded before the wrap. */
static inline void nmea_put_angle(nmea_out_t *o, double deg)
{
    int64_t h = llround(deg * 100.0) % 36000;
    if (h < 0) h += 36000;
    nmea_put(o, ",%lld.%02lld", (long long)(h / 100), (long long)(h % 100));
}

/* Appends "*hh\r\n" over everything after the '$'. Returns the length, or
 * 0 (and an empty buf) if anything did not fit. */
static inline size_t nmea_finish(nmea_out_t *o)
{
    if (o->ok) {
        uint8_t ck = 0;
        for (size_t i = 1; i < o->n; i++) ck ^= (uint8_t)o->b[i];
        nmea_put(o, "*%02X\r\n", ck);
    }
    if (!o->ok) {
        if (o->cap > 0) o->b[0] = '\0';
        return 0;
    }
    return o->n;
}

#endif
