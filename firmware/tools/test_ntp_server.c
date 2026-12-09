/*
 * Host test for core/ntp_server.c: request checks, a reply's fields
 * against the GNSS time model at a known date, an unsynced reply, holdover
 * dispersion, the rate cap and its kiss, and a client's offset computed the
 * way NTP does from the four timestamps.
 *
 *   gcc -O2 -Wall -Wextra -I firmware/core firmware/tools/test_ntp_server.c firmware/core/ntp_server.c firmware/core/gnss_time.c -o temp/test_ntp_server && temp/test_ntp_server
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "ntp_server.h"

static int s_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

static double get_ts(const uint8_t *p) { return get_u32(p) + get_u32(p + 4) / 4294967296.0; }

/* A client request: version vn, mode, poll, transmit timestamp. */
static void request(uint8_t *q, unsigned vn, unsigned mode, int8_t poll, uint32_t xs, uint32_t xf)
{
    memset(q, 0, NTP_PKT_LEN);
    q[0] = (uint8_t)((vn << 3) | mode);
    q[2] = (uint8_t)poll;
    q[40] = (uint8_t)(xs >> 24); q[41] = (uint8_t)(xs >> 16); q[42] = (uint8_t)(xs >> 8); q[43] = (uint8_t)xs;
    q[44] = (uint8_t)(xf >> 24); q[45] = (uint8_t)(xf >> 16); q[46] = (uint8_t)(xf >> 8); q[47] = (uint8_t)xf;
}

/* The Pico clock exact (rate 0): edge of GPS second s at Pico p0 + (s - s0) s. */
static const int64_t S0 = 2448 * 604800ll + 172818; /* 2026-12-08 00:00:00 UTC */
static const uint64_t P0 = 5000000;
static uint32_t s_count;

static uint64_t pico_at(int64_t s, double frac) { return P0 + (uint64_t)llround(((double)(s - S0) + frac) * 1e6); }

static void second(gnss_time_t *g, int64_t s, bool fix)
{
    uint64_t t = pico_at(s, 0.0);
    gnss_time_pps(g, ++s_count, t);
    if (fix) {
        gnss_time_epoch(g, (uint16_t)(s / 604800), (uint32_t)(s % 604800) * 1000u, t, true, true, 18);
    }
}

int main(void)
{
    gnss_time_t g;
    gnss_time_init(&g);
    ntp_server_t srv;
    ntp_server_init(&srv, &g);
    uint8_t q[NTP_PKT_LEN + 20], r[NTP_PKT_LEN];

    /* 1. Not client requests: dropped. */
    request(q, 4, 3, 6, 1, 2);
    CHECK(!ntp_server_reply(&srv, q, 47, 0, 0, r));
    request(q, 4, 1, 6, 1, 2); /* symmetric active */
    CHECK(!ntp_server_reply(&srv, q, NTP_PKT_LEN, 0, 0, r));
    request(q, 2, 6, 0, 0, 0); /* mode 6 control */
    CHECK(!ntp_server_reply(&srv, q, NTP_PKT_LEN, 0, 0, r));
    request(q, 5, 3, 6, 1, 2); /* version 5 */
    CHECK(!ntp_server_reply(&srv, q, NTP_PKT_LEN, 0, 0, r));
    request(q, 0, 3, 6, 1, 2);
    CHECK(!ntp_server_reply(&srv, q, NTP_PKT_LEN, 0, 0, r));
    CHECK(srv.bad == 5 && srv.requests == 5);

    /* 2. Before any time: LI 3, stratum 16, origin copied, no timestamps. */
    request(q, 4, 3, 6, 0x11223344u, 0x55667788u);
    CHECK(ntp_server_reply(&srv, q, NTP_PKT_LEN, 1000, 1000, r));
    ntp_server_stamp_tx(&srv, r, 1100);
    CHECK(r[0] == ((3u << 6) | (4u << 3) | 4u) && r[1] == 16u);
    CHECK(get_u32(r + 24) == 0x11223344u && get_u32(r + 28) == 0x55667788u);
    CHECK(get_u32(r + 32) == 0 && get_u32(r + 40) == 0 && get_u32(r + 12) == 0);
    CHECK(srv.unsynced == 1);

    /* 3. Synced at the known date. A version 3 request with extension
     * bytes after the header; poll 2 clamped to 4, 17 to 10. */
    int64_t s = S0;
    for (int i = 0; i < 20; i++) second(&g, s++, true);
    s--; /* the last edge: 2026-12-08 00:00:19 UTC */
    request(q, 3, 3, 2, 0xdeadbeefu, 0x01020304u);
    memset(q + NTP_PKT_LEN, 0xab, 20);
    uint64_t t_rx = pico_at(s, 0.25), t_tx = pico_at(s, 0.2503);
    CHECK(ntp_server_reply(&srv, q, sizeof q, t_rx, t_rx + 200, r));
    ntp_server_stamp_tx(&srv, r, t_tx);
    CHECK(r[0] == ((0u << 6) | (3u << 3) | 4u));
    CHECK(r[1] == 1u && r[2] == 4u && (int8_t)r[3] == NTP_PRECISION);
    CHECK(memcmp(r + 12, "GPS\0", 4) == 0);
    CHECK(get_u32(r + 4) == 0); /* root delay */
    uint32_t disp = get_u32(r + 8); /* 3 us in 16.16 seconds, rounded up */
    CHECK(disp == 1u);
    CHECK(get_u32(r + 24) == 0xdeadbeefu && get_u32(r + 28) == 0x01020304u);
    const double ntp0 = 4005676800.0; /* 2026-12-08 00:00:00 UTC */
    CHECK(fabs(get_ts(r + 16) - (ntp0 + 19.0)) < 1e-6);       /* reference: the last edge */
    CHECK(fabs(get_ts(r + 32) - (ntp0 + 19.25)) < 1e-6);      /* receive */
    CHECK(fabs(get_ts(r + 40) - (ntp0 + 19.2503)) < 1e-6);    /* transmit */
    request(q, 4, 3, 17, 0, 0);
    CHECK(ntp_server_reply(&srv, q, NTP_PKT_LEN, t_rx, t_rx, r) && r[2] == 10u);

    /* 4. A client 3.5 ms behind, 2 ms each way: its offset from the four
     * timestamps is +3.5 ms. */
    {
        double c_off = -0.0035, d = 0.002;
        double true_t1 = 19.4;                    /* true time of the client's send */
        double t1 = ntp0 + true_t1 + c_off;       /* client clock */
        uint32_t t1s = (uint32_t)t1;
        request(q, 4, 3, 6, t1s, (uint32_t)((t1 - t1s) * 4294967296.0));
        uint64_t rx = pico_at(s, true_t1 - 19.0 + d), tx = rx + 150;
        CHECK(ntp_server_reply(&srv, q, NTP_PKT_LEN, rx, rx + 100, r));
        ntp_server_stamp_tx(&srv, r, tx);
        double T1 = get_ts(r + 24), T2 = get_ts(r + 32), T3 = get_ts(r + 40);
        double T4 = ntp0 + true_t1 + d + 150e-6 + d + c_off;
        double offset = ((T2 - T1) + (T3 - T4)) / 2.0, delay = (T4 - T1) - (T3 - T2);
        CHECK(fabs(offset - 0.0035) < 2e-6);
        CHECK(fabs(delay - 0.004) < 2e-6);
    }

    /* 5. Holdover: edges stop; still stratum 1 with a growing dispersion,
     * then LI 3 / stratum 16 with timestamps once lost. */
    uint64_t t_h = pico_at(s + 100, 0.0);
    request(q, 4, 3, 6, 0, 0);
    CHECK(ntp_server_reply(&srv, q, NTP_PKT_LEN, t_h, t_h, r) && r[1] == 1u && r[0] >> 6 == 0u);
    disp = get_u32(r + 8);
    CHECK(disp >= (uint32_t)(0.0015 * 65536) && disp <= (uint32_t)(0.0016 * 65536)); /* ~1.5 ms */
    uint64_t t_l = pico_at(s + 800, 0.0);
    CHECK(ntp_server_reply(&srv, q, NTP_PKT_LEN, t_l, t_l, r));
    ntp_server_stamp_tx(&srv, r, t_l + 10);
    CHECK(r[0] >> 6 == 3u && r[1] == 16u && get_u32(r + 12) == 0);
    CHECK(fabs(get_ts(r + 40) - (ntp0 + 819.00001)) < 1e-5);

    /* 6. The cap: a burst of 60 at one instant gives 50 replies, one RATE
     * kiss, nine dropped; a second later the bucket has 50 again. */
    for (int i = 0; i < 20; i++) second(&g, s++, true); /* synced again */
    s--;
    ntp_server_init(&srv, &g);
    uint64_t t_b = pico_at(s, 0.5);
    int replies = 0, kisses = 0, none = 0;
    for (int i = 0; i < 60; i++) {
        request(q, 4, 3, 6, 7, 8);
        if (!ntp_server_reply(&srv, q, NTP_PKT_LEN, t_b, t_b, r)) { none++; continue; }
        ntp_server_stamp_tx(&srv, r, t_b);
        if (r[1] == 0u) {
            kisses++;
            CHECK(memcmp(r + 12, "RATE", 4) == 0 && r[0] >> 6 == 3u && get_u32(r + 24) == 7u);
            CHECK(get_u32(r + 40) == 0); /* no transmit time in a kiss */
        } else {
            replies++;
        }
    }
    CHECK(replies == 50 && kisses == 1 && none == 9);
    CHECK(srv.replies == 50 && srv.kisses == 1 && srv.capped == 9);
    CHECK(ntp_server_reply(&srv, q, NTP_PKT_LEN, t_b + 20000, t_b + 20000, r) && r[1] == 1u); /* 1 token in 20 ms */
    replies = 0;
    for (int i = 0; i < 60; i++) {
        if (ntp_server_reply(&srv, q, NTP_PKT_LEN, t_b + 1020000, t_b + 1020000, r) && r[1] == 1u) replies++;
    }
    CHECK(replies == 50);

    /* 7. Switched off (the web setting): every request dropped and
     * counted; back on, answered again. */
    ntp_server_enable(&srv, false);
    request(q, 4, 3, 6, 0, 0);
    CHECK(!ntp_server_reply(&srv, q, NTP_PKT_LEN, t_b + 3000000, t_b + 3000000, r));
    CHECK(srv.off == 1);
    ntp_server_enable(&srv, true);
    CHECK(ntp_server_reply(&srv, q, NTP_PKT_LEN, t_b + 3000000, t_b + 3000000, r) && r[1] == 1u);

    if (s_fail == 0) {
        printf("test_ntp_server: all passed\n");
        return 0;
    }
    printf("test_ntp_server: %d failed\n", s_fail);
    return 1;
}
