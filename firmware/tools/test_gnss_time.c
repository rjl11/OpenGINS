/*
 * Host test for core/gnss_time.c: a Pico crystal 25 ppm fast, PPS edges at
 * 1 Hz with 10 Hz epochs tagged from them as the drivers do, a lost fix
 * with the PPS running on, a missed edge, edges stopping (holdover to lost),
 * a wrong receiver leap count, a default receiver date, a step, the GPS
 * week rollover and the NTP era wrap in 2036.
 *
 *   gcc -O2 -Wall -Wextra -I firmware/core firmware/tools/test_gnss_time.c firmware/core/gnss_time.c -o temp/test_gnss_time && temp/test_gnss_time
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "gnss_time.h"

static int s_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

/* The simulation: GPS second s0 at Pico time p0, the Pico clock 1 + rate. */
typedef struct {
    double   rate;
    uint64_t p0;
    int64_t  s0;
    uint32_t count;   /* port_pps_read()'s edge count */
} sim_t;

static uint64_t pico_at(const sim_t *m, int64_t s, double frac)
{
    return m->p0 + (uint64_t)llround(((double)(s - m->s0) + frac) * 1e6 * (1.0 + m->rate));
}

/* One GPS second s: its edge, then (with a fix) ten epochs tagged from it. */
static void second(gnss_time_t *g, sim_t *m, int64_t s, bool fix, int leap, uint16_t week_override)
{
    uint64_t t_pps = pico_at(m, s, 0.0);
    m->count++;
    gnss_time_pps(g, m->count, t_pps);
    if (!fix) return;
    uint16_t week = week_override ? week_override : (uint16_t)(s / 604800);
    uint32_t tow0 = (uint32_t)(s % 604800) * 1000u;
    for (uint32_t k = 0; k < 10; k++) {
        gnss_time_pps(g, m->count, t_pps); /* main.c reads the PPS before each epoch */
        gnss_time_epoch(g, week, tow0 + k * 100u, t_pps + k * 100000u, true, true, leap);
    }
}

/* |served - true| [us] at Pico time t, true = GPS second s + frac. */
static double err_us(const gnss_time_t *g, const sim_t *m, int64_t s, double frac, uint64_t now)
{
    gnss_time_utc_t u;
    uint64_t t = pico_at(m, s, frac);
    if (gnss_time_utc(g, t, now, &u) == GNSS_TIME_NONE) return 1e9;
    /* true time from the Pico time actually used (rounded to 1 us) */
    double true_frac = (double)(int64_t)(t - pico_at(m, s, 0.0)) / (1e6 * (1.0 + m->rate));
    double want_s = (double)(s - GNSS_TIME_LEAP_S + (int64_t)GNSS_TIME_NTP_AT_GPS0);
    double got = ((double)u.ntp_s - want_s) + (double)u.ntp_frac / 4294967296.0;
    return fabs(got - true_frac) * 1e6;
}

int main(void)
{
    gnss_time_t g;
    gnss_time_init(&g);
    sim_t m = { 25e-6, 7000000, 0, 0 };
    /* 2026-12-08 00:00:00 UTC = GPS week 2448, tow 172818 s. */
    m.s0 = 2448 * 604800ll + 172818;
    int64_t s = m.s0;
    gnss_time_utc_t u;
    gnss_time_status_t st;

    /* 1. Nothing yet. */
    CHECK(gnss_time_state(&g, 0) == GNSS_TIME_NONE);
    CHECK(gnss_time_utc(&g, 0, 0, &u) == GNSS_TIME_NONE);

    /* 2. An anchor at once, no rate until four intervals. */
    second(&g, &m, s, true, 18, 0);
    CHECK(g.anchored && g.anchors == 1);
    CHECK(gnss_time_state(&g, pico_at(&m, s, 0.5)) == GNSS_TIME_NONE);
    for (int i = 1; i <= 4; i++) second(&g, &m, s + i, true, 18, 0);
    s += 4;
    CHECK(gnss_time_state(&g, pico_at(&m, s, 0.5)) == GNSS_TIME_SYNC);
    /* the known date: 2026-12-08 00:00:04 UTC = NTP 4005676804 */
    CHECK(gnss_time_utc(&g, pico_at(&m, s, 0.0), pico_at(&m, s, 0.0), &u) == GNSS_TIME_SYNC);
    CHECK(u.ntp_s == 4005676804ull && u.ntp_frac < 4295u); /* < 1 us */
    CHECK(u.disp_us == GNSS_TIME_BASE_DISP_US);
    CHECK(err_us(&g, &m, s, 0.5, pico_at(&m, s, 0.5)) < 1.0);

    /* 3. A minute on: rate from 16 intervals, sub-microsecond across the
     * second, and just before the edge (a stamp taken before the edge is
     * read: negative from the anchor). */
    for (int i = 0; i < 60; i++) second(&g, &m, ++s, true, 18, 0);
    gnss_time_status(&g, pico_at(&m, s, 0.1), &st);
    CHECK(st.state == GNSS_TIME_SYNC && st.have_rate && st.run_intervals == GNSS_TIME_RATE_N);
    CHECK(fabs(st.rate_ppm - 25.0) < 0.1);
    CHECK(st.leap_rx == 18 && st.leap_mismatch == 0 && st.steps == 0 && st.gps_week == 2448);
    for (double f = 0.0; f < 1.0; f += 0.125) CHECK(err_us(&g, &m, s, f, pico_at(&m, s, f)) < 1.0);
    CHECK(err_us(&g, &m, s + 1, -0.001, pico_at(&m, s, 0.999)) < 1.0);

    /* 4. The fix is lost and the PPS runs on: synced for 60 s of edges, then
     * holdover from the last good edge; the time follows the edges. */
    for (int i = 0; i < 60; i++) second(&g, &m, ++s, false, 18, 0);
    CHECK(gnss_time_state(&g, pico_at(&m, s, 0.5)) == GNSS_TIME_SYNC);
    second(&g, &m, ++s, false, 18, 0);
    int64_t s_good = s - 1;
    for (int i = 0; i < 5; i++) second(&g, &m, ++s, false, 18, 0);
    gnss_time_status(&g, pico_at(&m, s, 0.5), &st);
    CHECK(st.state == GNSS_TIME_HOLDOVER);
    CHECK(st.pps_only_s == 66);
    CHECK(gnss_time_utc(&g, pico_at(&m, s, 0.5), pico_at(&m, s, 0.5), &u) == GNSS_TIME_HOLDOVER);
    CHECK(u.disp_us >= GNSS_TIME_BASE_DISP_US + (uint32_t)(s - s_good) * GNSS_TIME_PHI_US_PER_S - 1u);
    CHECK(err_us(&g, &m, s, 0.5, pico_at(&m, s, 0.5)) < 1.0);
    /* the fix returns: synced again at the next epoch */
    second(&g, &m, ++s, true, 18, 0);
    CHECK(gnss_time_state(&g, pico_at(&m, s, 0.5)) == GNSS_TIME_SYNC);

    /* 5. A missed edge (2 s gap): the run breaks, the anchor waits for an
     * epoch, no step. */
    uint32_t breaks = g.run_breaks, steps = g.steps;
    s += 1; /* edge s+1 lost */
    m.count++; /* ... but its count went by (an edge the read missed) */
    second(&g, &m, ++s, false, 18, 0);
    CHECK(g.run_breaks == breaks + 1 && g.t_anchor_us != g.t_edge_us);
    second(&g, &m, ++s, true, 18, 0);
    CHECK(g.t_anchor_us == g.t_edge_us && g.steps == steps);
    CHECK(gnss_time_state(&g, pico_at(&m, s, 0.5)) == GNSS_TIME_SYNC); /* rate kept */
    CHECK(err_us(&g, &m, s, 0.5, pico_at(&m, s, 0.5)) < 1.0);

    /* 6. A wrong receiver leap count is counted, the time doesn't move. */
    for (int i = 0; i < 20; i++) second(&g, &m, ++s, true, 17, 0);
    CHECK(g.leap_mismatch == 200 && g.leap_rx == 17);
    CHECK(err_us(&g, &m, s, 0.5, pico_at(&m, s, 0.5)) < 1.0);

    /* 7. A receiver's default date (week 2000) is ignored. */
    uint32_t anchors = g.anchors;
    second(&g, &m, ++s, true, 18, 2000);
    CHECK(g.anchors == anchors && g.steps == steps);

    /* 8. An epoch that names another second for the same edge: a step,
     * the epoch wins. */
    second(&g, &m, ++s, false, 18, 0);
    gnss_time_epoch(&g, (uint16_t)((s + 3) / 604800), (uint32_t)((s + 3) % 604800) * 1000u, g.t_edge_us, true, true,
                    18);
    CHECK(g.steps == steps + 1 && g.gps_s == s + 3);
    second(&g, &m, ++s, true, 18, 0); /* the next proper epoch steps back */
    CHECK(g.steps == steps + 2 && g.gps_s == s);

    /* 9. Edges stop: holdover on the rate, then lost past the bound. */
    for (int i = 0; i < 16; i++) second(&g, &m, ++s, true, 18, 0);
    CHECK(gnss_time_state(&g, pico_at(&m, s + 100, 0.0)) == GNSS_TIME_HOLDOVER);
    CHECK(err_us(&g, &m, s + 100, 0.0, pico_at(&m, s + 100, 0.0)) < 20.0);
    CHECK(gnss_time_state(&g, pico_at(&m, s + 600, 0.0)) == GNSS_TIME_HOLDOVER);
    CHECK(gnss_time_state(&g, pico_at(&m, s + 700, 0.0)) == GNSS_TIME_LOST);
    gnss_time_status(&g, pico_at(&m, s + 700, 0.0), &st);
    CHECK(st.disp_us > GNSS_TIME_HOLD_MAX_US && st.edge_age_ms >= 700000);

    /* 10. The GPS week rollover: the edge after tow 604799 s is the next
     * week's 0, with or without an epoch, and no step. */
    gnss_time_init(&g);
    m = (sim_t){ -12e-6, 3000000, 2448 * 604800ll + 604790, 0 };
    s = m.s0;
    for (int i = 0; i < 9; i++) second(&g, &m, s++, true, 18, 0);
    second(&g, &m, s, false, 18, 0); /* 604799, no epoch */
    second(&g, &m, ++s, false, 18, 0); /* week 2449, 0 */
    CHECK(g.gps_s == 2449 * 604800ll);
    second(&g, &m, ++s, true, 18, 0);
    CHECK(g.steps == 0 && g.gps_s == 2449 * 604800ll + 1);
    gnss_time_status(&g, pico_at(&m, s, 0.2), &st);
    CHECK(st.gps_week == 2449 && fabs(st.rate_ppm + 12.0) < 0.1);
    CHECK(err_us(&g, &m, s, 0.7, pico_at(&m, s, 0.7)) < 1.0);

    /* 11. NTP era 0 ends 2036-02-07 06:28:16 UTC: ntp_s runs past 2^32. */
    gnss_time_init(&g);
    int64_t wrap = 4294967296ll - (int64_t)GNSS_TIME_NTP_AT_GPS0 + GNSS_TIME_LEAP_S;
    m = (sim_t){ 0.0, 1000000, wrap - 10, 0 };
    s = m.s0;
    for (int i = 0; i < 12; i++) second(&g, &m, s++, true, 18, 0);
    s--;
    CHECK(gnss_time_utc(&g, pico_at(&m, s, 0.0), pico_at(&m, s, 0.0), &u) == GNSS_TIME_SYNC);
    CHECK(u.ntp_s == 4294967296ull + 1u && (uint32_t)u.ntp_s == 1u);

    if (s_fail == 0) {
        printf("test_gnss_time: all passed\n");
        return 0;
    }
    printf("test_gnss_time: %d failed\n", s_fail);
    return 1;
}
