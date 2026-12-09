/* UTC on the Pico's clock from the PPS and the receiver's epochs
 * (gnss_time.h, plans/ntp-server.md). */
#include "gnss_time.h"

#include <string.h>

#define RING (GNSS_TIME_RATE_N + 1u)

void gnss_time_init(gnss_time_t *g)
{
    memset(g, 0, sizeof *g);
    g->leap_rx = -1;
}

static uint32_t run_intervals(const gnss_time_t *g)
{
    return g->run_n > 0u ? g->run_n - 1u : 0u;
}

static void run_push(gnss_time_t *g, uint64_t t)
{
    g->run[g->run_head] = t;
    g->run_head = (g->run_head + 1u) % RING;
    if (g->run_n < RING) g->run_n++;

    uint32_t n = run_intervals(g);
    if (n >= GNSS_TIME_MIN_INTERVALS) {
        uint64_t newest = g->run[(g->run_head + RING - 1u) % RING];
        uint64_t oldest = g->run[(g->run_head + RING - g->run_n) % RING];
        int64_t excess_us = (int64_t)(newest - oldest) - (int64_t)n * 1000000;
        g->rate_ppb = (int32_t)(excess_us * 1000 / (int64_t)n);
        g->have_rate = true;
    }
}

/* The anchor moved to a new edge or was confirmed: does it count as synced? */
static void mark_good(gnss_time_t *g)
{
    if (g->have_rate && g->pps_only_s <= GNSS_TIME_CONFIRM_MAX_S) {
        g->ever_synced = true;
        g->t_good_us = g->t_anchor_us;
    }
}

void gnss_time_pps(gnss_time_t *g, uint32_t count, uint64_t t_edge_us)
{
    if (count == 0u || (g->have_edge && count == g->edge_count)) {
        return;
    }
    bool good = false;
    if (g->have_edge && count - g->edge_count == 1u) {
        int64_t iv = (int64_t)(t_edge_us - g->t_edge_us) - 1000000;
        good = iv >= -GNSS_TIME_EDGE_TOL_US && iv <= GNSS_TIME_EDGE_TOL_US;
    }
    if (!good) {
        if (g->have_edge) g->run_breaks++;
        g->run_n = 0u;
        g->run_head = 0u;
    }
    run_push(g, t_edge_us);

    /* The next edge of the run is the next second. */
    if (good && g->anchored && g->t_anchor_us == g->t_edge_us) {
        g->t_anchor_us = t_edge_us;
        g->gps_s++;
        g->pps_only_s++;
        mark_good(g);
    }
    g->t_edge_us = t_edge_us;
    g->edge_count = count;
    g->have_edge = true;
}

void gnss_time_epoch(gnss_time_t *g, uint16_t week, uint32_t tow_ms, uint64_t t_valid_us, bool from_pps,
                     bool solution, int leap_s)
{
    if (!solution || week < GNSS_TIME_MIN_WEEK || tow_ms >= 604800000u) {
        return;
    }
    if (leap_s >= 0) {
        g->leap_rx = leap_s;
        if (leap_s != GNSS_TIME_LEAP_S) g->leap_mismatch++;
    }
    if (!from_pps || !g->have_edge) {
        return;
    }
    /* The edge the driver tagged this epoch from: whole seconds back. */
    uint64_t sub_us = (uint64_t)(tow_ms % 1000u) * 1000u;
    if (t_valid_us < sub_us || t_valid_us - sub_us != g->t_edge_us) {
        return; /* an older edge, or one not seen here yet */
    }
    int64_t s = (int64_t)week * 604800 + (int64_t)(tow_ms / 1000u);
    if (g->anchored && g->t_anchor_us == g->t_edge_us) {
        if (g->gps_s == s && g->pps_only_s == 0u) {
            return; /* this edge is confirmed already */
        }
        if (g->gps_s != s) g->steps++;
    }
    g->anchored = true;
    g->t_anchor_us = g->t_edge_us;
    g->gps_s = s;
    g->pps_only_s = 0u;
    g->anchors++;
    mark_good(g);
}

static uint64_t hold_disp_us(const gnss_time_t *g, uint64_t now_us)
{
    uint64_t age = now_us > g->t_good_us ? now_us - g->t_good_us : 0u;
    return GNSS_TIME_BASE_DISP_US + age / 1000000u * GNSS_TIME_PHI_US_PER_S +
           age % 1000000u * GNSS_TIME_PHI_US_PER_S / 1000000u;
}

gnss_time_state_t gnss_time_state(const gnss_time_t *g, uint64_t now_us)
{
    if (!g->ever_synced) {
        return GNSS_TIME_NONE;
    }
    if (now_us < g->t_good_us || now_us - g->t_good_us < GNSS_TIME_FRESH_US) {
        return GNSS_TIME_SYNC;
    }
    return hold_disp_us(g, now_us) > GNSS_TIME_HOLD_MAX_US ? GNSS_TIME_LOST : GNSS_TIME_HOLDOVER;
}

gnss_time_state_t gnss_time_utc(const gnss_time_t *g, uint64_t t_us, uint64_t now_us, gnss_time_utc_t *out)
{
    memset(out, 0, sizeof *out);
    out->state = gnss_time_state(g, now_us);
    if (out->state == GNSS_TIME_NONE) {
        return out->state;
    }
    /* GPS seconds elapse 1 + rate Pico seconds each. */
    int64_t dt_us = (int64_t)(t_us - g->t_anchor_us);
    int64_t ns = dt_us * 1000 - dt_us * (int64_t)g->rate_ppb / 1000000;
    int64_t whole = ns / 1000000000;
    int64_t rem = ns % 1000000000;
    if (rem < 0) {
        rem += 1000000000;
        whole--;
    }
    out->ntp_s = (uint64_t)(g->gps_s + whole - GNSS_TIME_LEAP_S) + GNSS_TIME_NTP_AT_GPS0;
    out->ntp_frac = (uint32_t)(((uint64_t)rem << 32) / 1000000000u);
    uint64_t d = out->state == GNSS_TIME_SYNC ? GNSS_TIME_BASE_DISP_US : hold_disp_us(g, now_us);
    out->disp_us = d > UINT32_MAX ? UINT32_MAX : (uint32_t)d;
    return out->state;
}

void gnss_time_status(const gnss_time_t *g, uint64_t now_us, gnss_time_status_t *s)
{
    memset(s, 0, sizeof *s);
    s->state = gnss_time_state(g, now_us);
    s->edges = g->edge_count;
    s->run_breaks = g->run_breaks;
    s->run_intervals = run_intervals(g);
    s->anchors = g->anchors;
    s->steps = g->steps;
    s->pps_only_s = g->pps_only_s;
    s->edge_age_ms = -1;
    if (g->have_edge) {
        uint64_t a = now_us > g->t_edge_us ? (now_us - g->t_edge_us) / 1000u : 0u;
        s->edge_age_ms = a > INT32_MAX ? INT32_MAX : (int32_t)a;
    }
    s->have_rate = g->have_rate;
    s->rate_ppm = (float)g->rate_ppb / 1000.0f;
    if (s->state == GNSS_TIME_SYNC) {
        s->disp_us = GNSS_TIME_BASE_DISP_US;
    } else if (s->state != GNSS_TIME_NONE) {
        uint64_t d = hold_disp_us(g, now_us);
        s->disp_us = d > UINT32_MAX ? UINT32_MAX : (uint32_t)d;
    }
    s->leap_rx = g->leap_rx;
    s->leap_mismatch = g->leap_mismatch;
    s->gps_week = g->anchored ? (uint32_t)(g->gps_s / 604800) : 0u;
}

const char *gnss_time_state_name(gnss_time_state_t s)
{
    switch (s) {
    case GNSS_TIME_SYNC:     return "sync";
    case GNSS_TIME_HOLDOVER: return "holdover";
    case GNSS_TIME_LOST:     return "lost";
    default:                 return "none";
    }
}
