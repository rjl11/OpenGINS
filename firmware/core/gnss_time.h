/*
 * UTC on the Pico's clock, from the receiver's PPS and its time-tagged
 * epochs (plans/ntp-server.md, "Time model"). For the NTP server; the
 * clock's rate against GNSS is also a measurement of the Pico's crystal.
 *
 * - Each PPS edge (port_pps_read(), fed in by gnss_time_pps()) is a whole
 *   GPS second at a port_time_us() time. Edges 1 s apart (within
 *   GNSS_TIME_EDGE_TOL_US) form a run; the run's span over its last
 *   GNSS_TIME_RATE_N intervals gives the crystal's rate.
 * - Which second an edge is comes from an epoch the driver time-tagged from
 *   that edge (t_from_pps): the edge is t_valid_us less the epoch's
 *   sub-second part, and the second is week * 604800 + tow / 1000. That is
 *   the anchor. The next edge of the run advances the anchor by one second
 *   without an epoch (the UM98x pulses about 30 s on after losing the fix).
 * - UTC = GPS - GNSS_TIME_LEAP_S. UTC has no leap seconds from 20 May 2027
 *   (CGPM 2026, Resolution 5) and none was announced before (IERS Bulletin
 *   C 72), so the count is a constant. The receiver's own count is only
 *   compared with it.
 * - Synced: the anchor's edge is under GNSS_TIME_FRESH_US old, an epoch
 *   confirmed the anchor within GNSS_TIME_CONFIRM_MAX_S, and the run has
 *   GNSS_TIME_MIN_INTERVALS intervals. Holdover after that: the error
 *   bound grows by GNSS_TIME_PHI_US_PER_S (RFC 5905's PHI) from the last
 *   synced moment until it passes GNSS_TIME_HOLD_MAX_US; then lost.
 *
 * Plain C, no SDK calls, core 0 only (not thread safe): host-tested in
 * firmware/tools/test_gnss_time.c. Figures are estimates, not yet measured.
 */
#ifndef GNSS_TIME_H
#define GNSS_TIME_H

#include <stdbool.h>
#include <stdint.h>

#define GNSS_TIME_RATE_N          16u        /* intervals in the rate's span      */
#define GNSS_TIME_MIN_INTERVALS   4u         /* before the rate counts            */
#define GNSS_TIME_EDGE_TOL_US     200        /* an edge 1 s +- this after the last */
#define GNSS_TIME_FRESH_US        2000000u   /* anchor edge older: not synced     */
#define GNSS_TIME_CONFIRM_MAX_S   60u        /* edges without an epoch: not synced */
#define GNSS_TIME_BASE_DISP_US    3u         /* IRQ latency + tick + PPS          */
#define GNSS_TIME_PHI_US_PER_S    15u        /* holdover growth                   */
#define GNSS_TIME_HOLD_MAX_US     10000u     /* holdover ends past this bound     */
/* Weeks before this are a receiver's default date, not GNSS time
 * (week 2400 began 2026-01-04). */
#define GNSS_TIME_MIN_WEEK        2400u
/* GPS - UTC [s] since 2017-01-01, for good (see above). */
#define GNSS_TIME_LEAP_S          18
/* NTP seconds (era 0, from 1900-01-01) at the GPS epoch 1980-01-06. */
#define GNSS_TIME_NTP_AT_GPS0     2524953600ull

typedef enum {
    GNSS_TIME_NONE = 0,   /* never anchored since boot                     */
    GNSS_TIME_SYNC,
    GNSS_TIME_HOLDOVER,
    GNSS_TIME_LOST,       /* holdover bound passed                         */
} gnss_time_state_t;

typedef struct {
    /* edges */
    uint32_t edge_count;            /* port_pps_read()'s count, last seen  */
    uint64_t t_edge_us;             /* the last edge                       */
    bool     have_edge;
    uint64_t run[GNSS_TIME_RATE_N + 1u]; /* edge times of the run, ring    */
    uint32_t run_n, run_head;       /* edges in the ring; next slot        */
    int32_t  rate_ppb;              /* Pico us per GPS s, less 1e6, x 1000 */
    bool     have_rate;

    /* anchor: the edge at t_anchor_us is GPS second gps_s */
    bool     anchored;
    uint64_t t_anchor_us;
    int64_t  gps_s;                 /* seconds since 1980-01-06            */
    uint32_t pps_only_s;            /* anchor seconds since an epoch's     */

    /* the last anchor edge that met the sync conditions (an epoch's within
     * GNSS_TIME_CONFIRM_MAX_S, and a rate); SYNC for GNSS_TIME_FRESH_US
     * after it, holdover counted from it */
    bool     ever_synced;
    uint64_t t_good_us;

    /* counters */
    uint32_t run_breaks, anchors, steps;
    int32_t  leap_rx;               /* the receiver's count, -1 none yet   */
    uint32_t leap_mismatch;         /* epochs whose count differed         */
} gnss_time_t;

/* UTC at a Pico time, in NTP form. */
typedef struct {
    gnss_time_state_t state;
    uint64_t ntp_s;      /* seconds since 1900-01-01, not wrapped to 32 bits */
    uint32_t ntp_frac;   /* 2^-32 s                                          */
    uint32_t disp_us;    /* error bound (root dispersion)                    */
} gnss_time_utc_t;

typedef struct {
    gnss_time_state_t state;
    uint32_t edges, run_breaks, run_intervals, anchors, steps, pps_only_s;
    int32_t  edge_age_ms;    /* -1: no edge yet                            */
    bool     have_rate;
    float    rate_ppm;
    uint32_t disp_us;
    int32_t  leap_rx;        /* -1: none yet                               */
    uint32_t leap_mismatch;
    uint32_t gps_week;       /* the anchor's, 0 while not anchored         */
} gnss_time_status_t;

void gnss_time_init(gnss_time_t *g);

/* port_pps_read()'s count and last edge time; call every loop pass, and
 * before gnss_time_epoch(). */
void gnss_time_pps(gnss_time_t *g, uint32_t count, uint64_t t_edge_us);

/* One nav epoch: its GPS week and time of week, its Pico time of validity
 * and whether that came from the PPS, whether the receiver had a solution,
 * and its leap second count (-1: none). */
void gnss_time_epoch(gnss_time_t *g, uint16_t week, uint32_t tow_ms, uint64_t t_valid_us, bool from_pps,
                     bool solution, int leap_s);

/* The state at Pico time now. */
gnss_time_state_t gnss_time_state(const gnss_time_t *g, uint64_t now_us);

/* UTC at Pico time t_us, judged at now_us. Fills *out and returns its state;
 * the time is meaningful unless the state is NONE. */
gnss_time_state_t gnss_time_utc(const gnss_time_t *g, uint64_t t_us, uint64_t now_us, gnss_time_utc_t *out);

void gnss_time_status(const gnss_time_t *g, uint64_t now_us, gnss_time_status_t *s);

const char *gnss_time_state_name(gnss_time_state_t s);

#endif
