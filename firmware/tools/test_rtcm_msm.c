/*
 * Host test for core/drivers/ublox_f9p/rtcm_msm.c (the NavIC MSM epoch fix). The
 * CRC is checked with core/rtcm_frame.c's own CRC-24Q.
 *
 *   gcc -O2 -Wall -Wextra -I firmware/app -I firmware/core/drivers/ublox_f9p firmware/tools/test_rtcm_msm.c firmware/core/drivers/ublox_f9p/rtcm_msm.c firmware/core/rtcm_frame.c -o temp/test_rtcm_msm && temp/test_rtcm_msm
 */
#include <stdio.h>
#include <string.h>

#include "rtcm_frame.h"
#include "rtcm_msm.h"

static int s_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

/* A frame of type t, n bytes of message (n >= 8), DF393 = mmb for an MSM. */
static size_t make_frame(uint8_t *out, unsigned t, size_t n, int mmb)
{
    out[0] = 0xD3;
    out[1] = (uint8_t)(n >> 8);
    out[2] = (uint8_t)n;
    for (size_t i = 0; i < n; i++) out[3 + i] = (uint8_t)(t + i * 13u);
    out[3] = (uint8_t)(t >> 4);
    out[4] = (uint8_t)(((t & 0xF) << 4) | 0x1); /* station 1 */
    if (mmb) out[9] |= 0x02; else out[9] &= (uint8_t)~0x02;
    uint32_t c = rtcm_crc24q(out, 3 + n);
    out[3 + n] = (uint8_t)(c >> 16);
    out[4 + n] = (uint8_t)(c >> 8);
    out[5 + n] = (uint8_t)c;
    return 6 + n;
}

typedef struct {
    unsigned type[16];
    int mmb[16];
    int crc_ok[16];
    size_t len[16];
    uint8_t body9_rest[16];  /* byte 9 without the DF393 bit */
    int n;
} got_t;

static void on_out(void *ctx, const uint8_t *f, size_t len)
{
    got_t *g = ctx;
    if (g->n >= 16) return;
    g->type[g->n] = rtcm_frame_msg_type(f, len);
    g->mmb[g->n] = (f[9] >> 1) & 1;
    g->crc_ok[g->n] = rtcm_crc24q(f, len - 3) ==
                      ((uint32_t)f[len - 3] << 16 | (uint32_t)f[len - 2] << 8 | f[len - 1]);
    g->len[g->n] = len;
    g->body9_rest[g->n] = f[9] & (uint8_t)~0x02;
    g->n++;
}

static void push(rtcm_msm_t *m, got_t *g, unsigned t, size_t n, int mmb, uint64_t now)
{
    uint8_t f[RTCM_MSM_FRAME_MAX];
    size_t len = make_frame(f, t, n, mmb);
    rtcm_msm_push(m, f, len, now, on_out, g);
}

int main(void)
{
    rtcm_msm_t m;
    got_t g;

    CHECK(rtcm_msm_is_msm(1077) && rtcm_msm_is_msm(1137) && rtcm_msm_is_msm(1071));
    CHECK(!rtcm_msm_is_msm(1006) && !rtcm_msm_is_msm(1230) && !rtcm_msm_is_msm(1070) &&
          !rtcm_msm_is_msm(1078) && !rtcm_msm_is_msm(1147));

    /* Our base: GPS, GLONASS, Galileo, SBAS, QZSS, BeiDou (two), NavIC last
     * with DF393 = 0. Out: the same minus NavIC, the last kept one ending the
     * epoch with a good CRC. */
    rtcm_msm_init(&m);
    memset(&g, 0, sizeof g);
    const unsigned seq[] = { 1077, 1087, 1097, 1107, 1117, 1127, 1127, 1137 };
    for (int i = 0; i < 8; i++) push(&m, &g, seq[i], 200 + i * 10, seq[i] != 1137, 1000 + i);
    CHECK(g.n == 7);
    for (int i = 0; i < 7 && i < g.n; i++) {
        CHECK(g.type[i] == seq[i]);
        CHECK(g.crc_ok[i]);
        CHECK(g.mmb[i] == (i < 6));
        CHECK(g.len[i] == 206u + (size_t)i * 10u);
    }
    CHECK(m.dropped == 1 && m.epoch_ends == 1 && m.held_len == 0);
    /* Only DF393 changed in byte 9. */
    uint8_t ref[RTCM_MSM_FRAME_MAX];
    make_frame(ref, 1127, 260, 1);
    CHECK(g.body9_rest[6] == (ref[9] & (uint8_t)~0x02));

    /* A base that ends on an MSM the F9P uses: nothing is changed or held
     * past the epoch end. */
    rtcm_msm_init(&m);
    memset(&g, 0, sizeof g);
    push(&m, &g, 1077, 100, 1, 0);
    CHECK(g.n == 0 && m.held_len != 0);
    push(&m, &g, 1127, 100, 0, 1);
    CHECK(g.n == 2 && g.mmb[0] == 1 && g.mmb[1] == 0 && m.held_len == 0 && m.epoch_ends == 0);

    /* A non-MSM between MSMs lets the held one go unchanged, in order. */
    rtcm_msm_init(&m);
    memset(&g, 0, sizeof g);
    push(&m, &g, 1077, 100, 1, 0);
    push(&m, &g, 1230, 20, 0, 1);
    push(&m, &g, 1087, 100, 1, 2);
    CHECK(g.n == 2 && g.type[0] == 1077 && g.mmb[0] == 1 && g.type[1] == 1230);
    /* NavIC in the middle of an epoch (DF393 = 1) is dropped, nothing ends. */
    push(&m, &g, 1137, 50, 1, 3);
    CHECK(g.n == 2 && m.held_len != 0 && m.dropped == 1);
    /* Then silence: the flush ends the epoch on the held MSM. */
    rtcm_msm_flush(&m, 4, RTCM_MSM_FLUSH_US, on_out, &g);
    CHECK(g.n == 2);
    rtcm_msm_flush(&m, 2 + RTCM_MSM_FLUSH_US, RTCM_MSM_FLUSH_US, on_out, &g);
    CHECK(g.n == 3 && g.type[2] == 1087 && g.mmb[2] == 0 && g.crc_ok[2] && m.held_len == 0);

    /* A NavIC epoch end with nothing held (the last kept one already ended
     * it) is just dropped. */
    rtcm_msm_init(&m);
    memset(&g, 0, sizeof g);
    push(&m, &g, 1077, 100, 0, 0);
    push(&m, &g, 1137, 100, 0, 1);
    CHECK(g.n == 1 && g.mmb[0] == 0 && m.epoch_ends == 0 && m.dropped == 1);

    /* The longest frame is held whole. */
    rtcm_msm_init(&m);
    memset(&g, 0, sizeof g);
    push(&m, &g, 1077, 1023, 1, 0);
    push(&m, &g, 1137, 10, 0, 1);
    CHECK(g.n == 1 && g.len[0] == 1029u && g.crc_ok[0] && g.mmb[0] == 0);

    printf(s_fail ? "test_rtcm_msm: %d failure(s)\n" : "test_rtcm_msm: all passed\n", s_fail);
    return s_fail != 0;
}
