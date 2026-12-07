/* Host test for firmware/core/nmea_out.c (GGA, RMC and GST for SW Maps) and the
 * date, course and 1-sigma fields paogi_fill() adds for them. Build and run from the
 * repo root:
 *
 *   gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_nmea_out.c \
 *       firmware/core/nmea_out.c firmware/core/paogi.c -lm -o temp/test_nmea_out
 *   temp/test_nmea_out
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nmea_out.h"

static int s_fail;

#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d: ", __FILE__, __LINE__); \
                                       printf(__VA_ARGS__); printf("\n"); s_fail++; } } while (0)

typedef size_t (*fmt_fn)(const paogi_fix_t *, char *, size_t);

/* The sentence up to '*' must be body, with a correct checksum and CRLF. */
static void expect(const char *name, fmt_fn fn, const paogi_fix_t *f, const char *body)
{
    char buf[NMEA_OUT_MAX];
    size_t n = fn(f, buf, sizeof buf);
    CHECK(n == strlen(buf), "%s: length %zu, strlen %zu", name, n, strlen(buf));
    CHECK(n >= 6 && strcmp(buf + n - 2, "\r\n") == 0, "%s: no CRLF: %s", name, buf);
    const char *star = strchr(buf, '*');
    CHECK(star != NULL, "%s: no checksum: %s", name, buf);
    if (!star) return;
    size_t blen = (size_t)(star - buf);
    CHECK(blen == strlen(body) && memcmp(buf, body, blen) == 0, "%s:\n  got  %.*s\n  want %s", name, (int)blen,
          buf, body);
    unsigned ck = 0;
    for (size_t i = 1; i < blen; i++) ck ^= (unsigned char)buf[i];
    unsigned got = (unsigned)strtoul(star + 1, NULL, 16);
    CHECK(got == ck && star[3] == '\r', "%s: checksum %02X, want %02X", name, got, ck);
}

/* The filter navigating with a fresh RTK fix, moving north-east at 5 m/s. */
static paogi_in_t base_in(void)
{
    paogi_in_t in;
    memset(&in, 0, sizeof in);
    in.have_pos = true;
    in.pos_from_ins = true;
    in.lat_deg = 59.5;
    in.lon_deg = 17.25;
    in.h_ell_m = 60.0;
    in.have_undulation = true;
    in.undulation_m = 30.0f;
    in.have_nav = true;
    in.week = 2400;
    in.tow_ms = (2u * 86400u + 12u * 3600u) * 1000u; /* Tuesday 2026-01-06 12:00:00 GPS */
    in.leap_s = 18;
    in.sats = 8;
    in.rx_quality = 4;
    in.diff_age_s = 1.0f;
    in.gnss_fresh = true;
    in.hdop_valid = true;
    in.hdop = 0.7f;
    in.ins_vel_valid = true;
    in.vel_n_mps = 3.0f;
    in.vel_e_mps = 4.0f;
    in.rx_speed_valid = true;
    in.rx_speed_mps = 9.0f;
    in.rx_track_deg = 200.0f;
    return in;
}

static void test_sentences(void)
{
    paogi_in_t in = base_in();
    paogi_fix_t f;
    paogi_fill(&in, &f);
    /* 5 m/s = 9.719 kn; course atan2(4, 3) = 53.13 deg. */
    expect("gga rtk", nmea_out_gga, &f,
           "$GNGGA,115942.00,5930.0000000,N,01715.0000000,E,4,08,0.7,30.000,M,30.000,M,1.0,");
    expect("rmc rtk", nmea_out_rmc, &f,
           "$GNRMC,115942.00,A,5930.0000000,N,01715.0000000,E,9.719,53.13,060126,,,R");

    /* Standing still: no course. Float. */
    in = base_in();
    in.vel_n_mps = 0.1f;
    in.vel_e_mps = 0.1f;
    in.rx_quality = 5;
    paogi_fill(&in, &f);
    CHECK(!f.course_valid, "course while standing");
    expect("rmc still float", nmea_out_rmc, &f,
           "$GNRMC,115942.00,A,5930.0000000,N,01715.0000000,E,0.275,,060126,,,F");

    /* The filter runs on without a fresh receiver position: quality 6, E. */
    in = base_in();
    in.gnss_fresh = false;
    paogi_fill(&in, &f);
    expect("gga dr", nmea_out_gga, &f,
           "$GNGGA,115942.00,5930.0000000,N,01715.0000000,E,6,08,0.7,30.000,M,30.000,M,,");
    expect("rmc dr", nmea_out_rmc, &f,
           "$GNRMC,115942.00,A,5930.0000000,N,01715.0000000,E,9.719,53.13,060126,,,E");

    /* The receiver is the source (filter not navigating): its speed and track,
     * south and west, no undulation. */
    in = base_in();
    in.pos_from_ins = false;
    in.lat_deg = -33.5;
    in.lon_deg = -70.75;
    in.have_undulation = false;
    in.rx_quality = 1;
    paogi_fill(&in, &f);
    expect("gga single sw", nmea_out_gga, &f,
           "$GNGGA,115942.00,3330.0000000,S,07045.0000000,W,1,08,0.7,60.000,M,,,1.0,");
    expect("rmc single sw", nmea_out_rmc, &f,
           "$GNRMC,115942.00,A,3330.0000000,S,07045.0000000,W,17.495,200.00,060126,,,A");

    /* Nothing at all. */
    memset(&in, 0, sizeof in);
    paogi_fill(&in, &f);
    expect("gga none", nmea_out_gga, &f, "$GNGGA,,,,,,0,,,,,,,,");
    expect("rmc none", nmea_out_rmc, &f, "$GNRMC,,V,,,,,,,,,,N");

    /* Rodless pole without a lidar range (plans/rodless-pole.md): the
     * receiver and the filter run, but best_position() gives no position.
     * Quality 0 and no fields SW Maps could log as a point. */
    in = base_in();
    in.have_pos = false;
    paogi_fill(&in, &f);
    expect("gga rodless hold", nmea_out_gga, &f, "$GNGGA,115942.00,,,,,0,08,0.7,,,,,1.0,");
    expect("rmc rodless hold", nmea_out_rmc, &f, "$GNRMC,115942.00,V,,,,,9.719,53.13,060126,,,N");
    in.have_sd = true;
    in.sd_n_m = in.sd_e_m = in.sd_d_m = 0.01f;
    paogi_fill(&in, &f);
    expect("gst rodless hold", nmea_out_gst, &f, "$GNGST,115942.00,,,,,,,");

    /* Time but no week: no date. */
    in = base_in();
    in.week = 0;
    paogi_fill(&in, &f);
    CHECK(!f.date_valid, "date without a week");

    /* GST: the 1-sigma, the ellipse along the larger of north and east. */
    in = base_in();
    in.have_sd = true;
    in.sd_n_m = 0.012f;
    in.sd_e_m = 0.0086f;
    in.sd_d_m = 0.0234f;
    paogi_fill(&in, &f);
    expect("gst", nmea_out_gst, &f, "$GNGST,115942.00,,0.012,0.009,0.0,0.012,0.009,0.023");
    in.sd_e_m = 0.05f;
    paogi_fill(&in, &f);
    expect("gst east", nmea_out_gst, &f, "$GNGST,115942.00,,0.050,0.012,90.0,0.012,0.050,0.023");
    in = base_in();
    paogi_fill(&in, &f);
    expect("gst no sd", nmea_out_gst, &f, "$GNGST,115942.00,,,,,,,");
    memset(&in, 0, sizeof in);
    paogi_fill(&in, &f);
    expect("gst none", nmea_out_gst, &f, "$GNGST,,,,,,,,");

    /* Too small a buffer: 0 and an empty string. */
    in = base_in();
    paogi_fill(&in, &f);
    char small[20];
    CHECK(nmea_out_gga(&f, small, sizeof small) == 0 && small[0] == '\0', "small buffer");
}

static void date_case(const char *name, uint16_t week, int64_t tow_ms, int leap_s, int64_t ins_dt_ms,
                      unsigned y, unsigned m, unsigned d, uint32_t utc_ms)
{
    paogi_in_t in = base_in();
    in.week = week;
    in.tow_ms = (uint32_t)tow_ms;
    in.leap_s = leap_s;
    in.ins_dt_ms = ins_dt_ms;
    paogi_fix_t f;
    paogi_fill(&in, &f);
    CHECK(f.date_valid && f.year == y && f.month == m && f.day == d && f.utc_ms == utc_ms,
          "%s: %u-%02u-%02u %lu ms, want %u-%02u-%02u %lu ms", name, f.year, f.month, f.day,
          (unsigned long)f.utc_ms, y, m, d, (unsigned long)utc_ms);
}

static void test_dates(void)
{
    /* GPS time zero. */
    date_case("epoch", 1, 0, 0, 0, 1980, 1, 13, 0);
    /* Early in the week, leap seconds take it back into Saturday of the
     * week before. */
    date_case("week start", 2400, 10000, 18, 0, 2026, 1, 3, 86392000u);
    /* Across the year: Sunday 2024-12-29 00:00:00 GPS is still 2024-12-28 UTC. */
    date_case("new year", 2347, 0, 18, 0, 2024, 12, 28, 86382000u);
    date_case("new year +", 2347, 18000, 18, 0, 2024, 12, 29, 0);
    /* Leap day. */
    date_case("leap day", 2303, 4LL * 86400000 + 60000, 18, 0, 2024, 2, 29, 42000u);
    /* The filter output 300 ms after the epoch carries past midnight. */
    date_case("ins past midnight", 2400, 3LL * 86400000 + 17800, 18, 300, 2026, 1, 7, 100u);
}

int main(void)
{
    test_sentences();
    test_dates();
    if (s_fail) {
        printf("%d failure(s)\n", s_fail);
        return 1;
    }
    printf("test_nmea_out: all passed\n");
    return 0;
}
