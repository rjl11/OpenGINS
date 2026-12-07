/*
 * RTCM 3 MSM epoch fix (rtcm_msm.h).
 */
#include "rtcm_msm.h"

#include <string.h>

/* DF393, the multiple-message bit, is bit 54 of the message: after DF002
 * (12 bits), DF003 (12) and the 30-bit epoch time. The message starts at
 * frame byte 3, so it is frame byte 9, mask 0x02. */
#define MMB_BYTE    9u
#define MMB_MASK    0x02u

/* CRC-24Q, bitwise: a few hundred frames a minute don't need a table. */
static uint32_t crc24q(const uint8_t *p, size_t n)
{
    uint32_t crc = 0;
    while (n--) {
        crc ^= (uint32_t)*p++ << 16;
        for (int k = 0; k < 8; k++) {
            crc <<= 1;
            if (crc & 0x1000000u) crc ^= 0x1864CFBu;
        }
    }
    return crc & 0xFFFFFFu;
}

static unsigned msg_type(const uint8_t *f, size_t len)
{
    return len >= 6u ? ((unsigned)f[3] << 4) | (f[4] >> 4) : 0u;
}

bool rtcm_msm_is_msm(unsigned type)
{
    unsigned sys = type / 10u, k = type % 10u;
    return sys >= 107u && sys <= 113u && k >= 1u && k <= 7u;
}

static bool is_dropped(unsigned type) { return type / 10u == 113u; /* NavIC */ }

static void emit_held(rtcm_msm_t *m, bool end_epoch, rtcm_msm_out_t out, void *ctx)
{
    if (m->held_len == 0) {
        return;
    }
    if (end_epoch && (m->held[MMB_BYTE] & MMB_MASK)) {
        size_t n = m->held_len - 3u;
        m->held[MMB_BYTE] &= (uint8_t)~MMB_MASK;
        uint32_t c = crc24q(m->held, n);
        m->held[n] = (uint8_t)(c >> 16);
        m->held[n + 1] = (uint8_t)(c >> 8);
        m->held[n + 2] = (uint8_t)c;
        m->epoch_ends++;
    }
    size_t len = m->held_len;
    m->held_len = 0;
    out(ctx, m->held, len);
}

void rtcm_msm_init(rtcm_msm_t *m)
{
    memset(m, 0, sizeof *m);
}

void rtcm_msm_push(rtcm_msm_t *m, const uint8_t *frame, size_t len, uint64_t now_us,
                   rtcm_msm_out_t out, void *ctx)
{
    unsigned t = msg_type(frame, len);

    if (!rtcm_msm_is_msm(t) || len < MMB_BYTE + 1u + 3u || len > RTCM_MSM_FRAME_MAX) {
        emit_held(m, false, out, ctx);
        out(ctx, frame, len);
        return;
    }

    bool last = (frame[MMB_BYTE] & MMB_MASK) == 0;
    if (is_dropped(t)) {
        m->dropped++;
        if (last) {
            emit_held(m, true, out, ctx);
        }
        return;
    }

    emit_held(m, false, out, ctx);
    if (last) {
        out(ctx, frame, len);
    } else {
        memcpy(m->held, frame, len);
        m->held_len = len;
        m->held_us = now_us;
    }
}

void rtcm_msm_flush(rtcm_msm_t *m, uint64_t now_us, uint64_t max_age_us, rtcm_msm_out_t out,
                    void *ctx)
{
    if (m->held_len != 0 && now_us - m->held_us >= max_age_us) {
        emit_held(m, true, out, ctx);
    }
}
