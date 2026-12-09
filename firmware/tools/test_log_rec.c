/*
 * Host test for core/log_rec.c: frame layout and CRC, the record sizes
 * field_log.py expects, two sinks with their own types and drops, and the
 * splitting of raw bytes, RTCM frames and CONFIG blobs.
 *
 *   sh firmware/tools/run_host_tests.sh
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "flow_link.h"
#include "log_rec.h"

static int s_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

typedef struct {
    uint8_t  buf[65536];
    uint32_t n;
    uint32_t cap; /* the room a sink reports: cap - n */
} mem_t;

static uint32_t mem_space(void *ctx)
{
    mem_t *m = ctx;
    return m->n < m->cap ? m->cap - m->n : 0;
}

static void mem_put(void *ctx, const uint8_t *p, uint32_t n)
{
    mem_t *m = ctx;
    if (m->n + n > m->cap) { printf("FAIL put past space\n"); s_fail++; return; }
    memcpy(&m->buf[m->n], p, n);
    m->n += n;
}

typedef struct {
    unsigned type;
    uint32_t len;
    const uint8_t *pl;
} rec_t;

/* Splits a buffer into records, checking sync, length and CRC; returns the
 * count, or -1 on a bad frame. */
static int split(const mem_t *m, rec_t *out, int max)
{
    uint32_t i = 0;
    int k = 0;
    while (i < m->n) {
        if (m->n - i < 6 || m->buf[i] != LOG_SYNC0 || m->buf[i + 1] != LOG_SYNC1) return -1;
        uint32_t len = m->buf[i + 3];
        if (i + 6 + len > m->n) return -1;
        uint16_t crc = (uint16_t)(m->buf[i + 4 + len] | m->buf[i + 5 + len] << 8);
        if (crc != flow_link_crc16(&m->buf[i + 2], 2 + len)) return -1;
        if (k < max) {
            out[k].type = m->buf[i + 2];
            out[k].len = len;
            out[k].pl = &m->buf[i + 4];
        }
        k++;
        i += 6 + len;
    }
    return k;
}

static mem_t s_a, s_b;
static log_sink_t s_sa = { .space = mem_space, .put = mem_put, .ctx = &s_a };
static log_sink_t s_sb = { .space = mem_space, .put = mem_put, .ctx = &s_b };
static rec_t s_r[2048];

static void reset(uint32_t cap_a, uint32_t cap_b)
{
    s_a.n = s_b.n = 0;
    s_a.cap = cap_a;
    s_b.cap = cap_b;
    log_rec_sink_reset(&s_sa);
    log_rec_sink_reset(&s_sb);
}

int main(void)
{
    log_rec_init();
    log_rec_add_sink(&s_sa);
    log_rec_add_sink(&s_sb);
    log_rec_add_sink(&s_sa); /* twice: kept once */

    /* Nothing wanted while both sinks are off. */
    reset(sizeof s_a.buf, sizeof s_b.buf);
    s_sa.types = s_sb.types = 0;
    CHECK(!log_rec_wants(LOG_IMU));
    nav_imu_t imu = { .t_us = 123456789u, .dt_s = 0.00125f, .gyr = { 1, 2, 3 }, .acc = { 4, 5, 6 }, .mag_new = true };
    log_rec_imu(&imu, true);
    CHECK(s_a.n == 0 && s_b.n == 0);

    /* Record sizes match field_log.py's LAYOUT. */
    s_sa.types = LOG_TYPES_USB;
    s_sb.types = LOG_TYPES_USB | LOG_BIT(LOG_RAW_IMU) | LOG_BIT(LOG_RAW_GNSS) | LOG_BIT(LOG_RTCM_IN) |
                 LOG_BIT(LOG_CONFIG);
    log_rec_imu(&imu, true);
    um980_nav_t g;
    memset(&g, 0, sizeof g);
    g.week = 2400; g.tow_ms = 5000; g.t_from_pps = true; g.leap_s = 18; g.t_valid_us = 42;
    log_rec_gnss(&g); /* GNSS and, at a PPS-tagged whole second, TIME */
    um980_heading_t h;
    memset(&h, 0, sizeof h);
    log_rec_heading(&h);
    log_rec_baro(1, 101325.0f, 20.0f);
    log_rec_lidar(1, 1.5f, 100, 0);
    nav_output_t o;
    memset(&o, 0, sizeof o);
    log_rec_nav(&o);
    flow_event_t fe = { .t_us = 9, .seq = 1, .kind = FLOW_EV_STROBE, .level = 1 };
    log_rec_flow_event(&fe);
    int n = split(&s_a, s_r, 2048);
    CHECK(n == 8);
    static const struct { unsigned type; uint32_t len; } k_sz[] = {
        { LOG_IMU, 49 }, { LOG_GNSS, 92 }, { LOG_TIME, 15 }, { LOG_HEADING, 38 },
        { LOG_BARO, 16 }, { LOG_LIDAR, 15 }, { LOG_NAV, 87 }, { LOG_FLOW_EVENT, 14 },
    };
    for (int i = 0; i < 8 && i < n; i++) {
        CHECK(s_r[i].type == k_sz[i].type);
        CHECK(s_r[i].len == k_sz[i].len);
    }
    CHECK(s_a.n == s_b.n && memcmp(s_a.buf, s_b.buf, s_a.n) == 0);
    uint64_t t;
    memcpy(&t, s_r[0].pl, 8);
    CHECK(t == 123456789u);
    CHECK(s_r[0].pl[48] == 3); /* mag_new | gap */

    /* Raw bytes only to the sink that takes them, split at 247. */
    reset(sizeof s_a.buf, sizeof s_b.buf);
    uint8_t raw[600];
    for (unsigned i = 0; i < sizeof raw; i++) raw[i] = (uint8_t)(i * 13u);
    log_rec_raw(LOG_RAW_IMU, 777, raw, sizeof raw);
    CHECK(s_a.n == 0);
    n = split(&s_b, s_r, 2048);
    CHECK(n == 3);
    uint8_t join[1200];
    uint32_t jn = 0;
    for (int i = 0; i < n; i++) {
        CHECK(s_r[i].type == LOG_RAW_IMU);
        memcpy(&t, s_r[i].pl, 8);
        CHECK(t == 777);
        memcpy(&join[jn], s_r[i].pl + 8, s_r[i].len - 8);
        jn += s_r[i].len - 8;
    }
    CHECK(s_r[0].len == 255 && s_r[2].len == 8 + 106);
    CHECK(jn == sizeof raw && memcmp(join, raw, jn) == 0);

    /* RTCM: a 1029-byte frame in 246-byte pieces with the source. */
    reset(sizeof s_a.buf, sizeof s_b.buf);
    uint8_t fr[1029];
    for (unsigned i = 0; i < sizeof fr; i++) fr[i] = (uint8_t)(i ^ 0x5A);
    log_rec_rtcm_in(5, 2, fr, sizeof fr);
    n = split(&s_b, s_r, 2048);
    CHECK(n == 5);
    jn = 0;
    for (int i = 0; i < n; i++) {
        CHECK(s_r[i].type == LOG_RTCM_IN && s_r[i].pl[8] == 2);
        memcpy(&join[jn], s_r[i].pl + 9, s_r[i].len - 9);
        jn += s_r[i].len - 9;
    }
    CHECK(jn == sizeof fr && memcmp(join, fr, jn) == 0);

    /* CONFIG: pieces with offset and total, to one sink. */
    reset(sizeof s_a.buf, sizeof s_b.buf);
    log_rec_config(&s_sa, LOG_CFG_TEXT, raw, 300); /* sink a doesn't take CONFIG */
    CHECK(s_a.n == 0);
    log_rec_config(&s_sb, LOG_CFG_SETTINGS, raw, 300);
    n = split(&s_b, s_r, 2048);
    CHECK(n == 2);
    CHECK(s_r[0].pl[0] == LOG_CFG_SETTINGS && s_r[0].pl[1] == 0 && s_r[0].pl[3] == (300 & 0xFF) &&
          s_r[0].pl[4] == 1);
    CHECK(s_r[1].pl[1] == 250 && s_r[1].len == 5 + 50);
    CHECK(memcmp(s_r[1].pl + 5, raw + 250, 50) == 0);

    /* A full sink drops and later says so; the other sink loses nothing. */
    reset(100, sizeof s_b.buf);
    for (int i = 0; i < 5; i++) log_rec_imu(&imu, false); /* 55 bytes each: 1 fits in a */
    CHECK(s_sa.drop_recs == 4 && s_sa.drop_bytes == 4 * 55u);
    CHECK(split(&s_b, s_r, 2048) == 5);
    s_a.cap = 1000;
    log_rec_baro(7, 1.0f, 2.0f);
    n = split(&s_a, s_r, 2048);
    CHECK(n == 3);
    if (n == 3) {
        CHECK(s_r[1].type == LOG_DROPPED);
        uint32_t db, dr;
        memcpy(&db, s_r[1].pl, 4);
        memcpy(&dr, s_r[1].pl + 4, 4);
        CHECK(db == 220 && dr == 4);
        CHECK(s_r[2].type == LOG_BARO);
    }
    CHECK(s_sa.drop_recs == 0 && s_sa.drop_total == 220 && s_sa.drop_recs_total == 4);

    /* Speed edges: batched, flushed at 48 or when 50 ms old. */
    reset(sizeof s_a.buf, sizeof s_b.buf);
    for (int i = 0; i < 50; i++) log_rec_speed_edge(1000000u + (uint64_t)i * 100u, (uint8_t)(i & 1));
    n = split(&s_a, s_r, 2048);
    CHECK(n == 1 && s_r[0].type == LOG_SPEED_EDGES && s_r[0].len == 8 + 48 * 5);
    log_rec_poll(1000000u + 49u * 100u + 10000u);
    CHECK(split(&s_a, s_r, 2048) == 1);
    log_rec_poll(1000000u + 48u * 100u + 50001u);
    n = split(&s_a, s_r, 2048);
    CHECK(n == 2 && s_r[1].len == 8 + 2 * 5);

    /* NAV_DEBUG: 113 bytes, as field_log.py's "<QB3f3f3ffff3f11I". */
    reset(sizeof s_a.buf, sizeof s_b.buf);
    s_sb.types |= LOG_BIT(LOG_NAV_DEBUG);
    o.dbg.n_overconfident = 0xA5A5A5A5u;
    log_rec_nav_debug(&o);
    CHECK(s_a.n == 0);
    n = split(&s_b, s_r, 2048);
    CHECK(n == 1 && s_r[0].type == LOG_NAV_DEBUG && s_r[0].len == 113);
    if (n == 1) {
        uint32_t last;
        memcpy(&last, s_r[0].pl + 109, 4);
        CHECK(last == 0xA5A5A5A5u);
    }

    /* START to one sink. */
    reset(sizeof s_a.buf, sizeof s_b.buf);
    log_rec_start(&s_sb, 99, 266000000u);
    CHECK(s_a.n == 0);
    n = split(&s_b, s_r, 2048);
    CHECK(n == 1 && s_r[0].type == LOG_START && s_r[0].pl[0] == LOG_VERSION && s_r[0].len == 13 + 8);

    if (s_fail) {
        printf("%d check(s) failed\n", s_fail);
        return 1;
    }
    printf("all log_rec checks passed\n");
    return 0;
}
