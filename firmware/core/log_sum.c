#include "log_sum.h"

#include <string.h>

#define MARK_MIN 14u
#define TYPES (LOG_BIT(LOG_START) | LOG_BIT(LOG_GNSS) | LOG_BIT(LOG_NAV) | LOG_BIT(LOG_TIME) | LOG_BIT(LOG_CONFIG))

static void block_out(log_sum_t *s, bool marked)
{
    s->out(s->ctx, s->made++, s->blk, marked);
    s->fill = 0;
}

/* The caller checked the room. */
static void bytes(log_sum_t *s, const uint8_t *p, uint32_t n, bool mark_end)
{
    while (n > 0) {
        uint32_t k = LOG_SUM_BLK - s->fill;
        if (k > n) k = n;
        memcpy(&s->blk[s->fill], p, k);
        s->fill += k;
        p += k;
        n -= k;
        if (s->fill == LOG_SUM_BLK) block_out(s, mark_end && n == 0);
    }
}

void log_sum_pad(log_sum_t *s)
{
    uint8_t pl[255], f[LOG_FRAME_MAX];
    if (!s->on || !s->dirty) return;
    uint32_t r = LOG_SUM_BLK - s->fill;
    if (r < MARK_MIN) r += LOG_SUM_BLK;
    if (s->room(s->ctx) < 2u) return; /* later */
    memset(pl, 0, sizeof pl);
    memcpy(&pl[0], &s->nonce, 4);
    while (r > 0) {
        uint32_t n = r > LOG_FRAME_MAX ? LOG_FRAME_MAX : r;
        if (r - n > 0 && r - n < MARK_MIN) n = r - MARK_MIN;
        memcpy(&pl[4], &s->seq, 4);
        s->seq++;
        r -= n;
        bytes(s, f, log_rec_frame(f, LOG_MARK, pl, n - 6u), r == 0);
    }
    s->dirty = false;
}

void log_sum_frame(log_sum_t *s, const uint8_t *f, uint32_t n)
{
    if (!s->on || s->full) return;
    /* Two blocks stay free for the last MARK. */
    if (s->made + 4u > s->blocks) {
        log_sum_pad(s);
        s->full = !s->dirty;
        s->dropped++;
        return;
    }
    if (s->room(s->ctx) < 1u) {
        s->dropped++;
        return;
    }
    bytes(s, f, n, false);
    s->dirty = true;
}

static uint32_t sink_space(void *ctx)
{
    (void)ctx;
    return 4u * LOG_FRAME_MAX; /* what does not fit is counted here */
}

static void sink_put(void *ctx, const uint8_t *f, uint32_t n)
{
    log_sum_t *s = ctx;
    const uint8_t *pl = &f[4];
    uint64_t t;
    switch (f[2]) {
    case LOG_GNSS: {
        uint16_t week;
        uint32_t tow;
        memcpy(&t, &pl[0], 8);
        memcpy(&week, &pl[16], 2);
        memcpy(&tow, &pl[18], 4);
        /* Without GPS time by our clock. */
        const uint32_t sec = week != 0 ? 0x80000000u | tow / 1000u : (uint32_t)(t / 1000000u);
        if (sec == s->gnss_s) return;
        s->gnss_s = sec;
        s->nav_due = true;
        break;
    }
    case LOG_NAV:
        /* The one after each GNSS record kept, so both are of one second;
         * without GNSS one a second. */
        memcpy(&t, &pl[0], 8);
        if (!s->nav_due && t >= s->nav_us && t - s->nav_us < 1100000u) return;
        s->nav_due = false;
        s->nav_us = t;
        break;
    case LOG_CONFIG:
        if (pl[0] != LOG_CFG_TEXT) return;
        break;
    default:
        break;
    }
    log_sum_frame(s, f, n);
}

void log_sum_init(log_sum_t *s, uint32_t (*room)(void *), void (*out)(void *, uint32_t, const uint8_t *, bool), void *ctx)
{
    memset(s, 0, sizeof *s);
    s->sink = (log_sink_t){ .space = sink_space, .put = sink_put, .ctx = s };
    s->room = room;
    s->out = out;
    s->ctx = ctx;
}

void log_sum_begin(log_sum_t *s, uint32_t num, uint32_t nonce, uint32_t part, uint32_t blocks)
{
    uint8_t f[LOG_FRAME_MAX], pl[16];
    const uint32_t mib = blocks / 2048u;
    s->nonce = nonce;
    s->blocks = blocks;
    s->made = s->fill = s->seq = 0;
    s->full = false;
    s->on = true;
    s->gnss_s = 0;
    s->nav_due = true;
    memcpy(&pl[0], &nonce, 4);
    memcpy(&pl[4], &num, 4);
    memcpy(&pl[8], &part, 4);
    memcpy(&pl[12], &mib, 4);
    bytes(s, f, log_rec_frame(f, LOG_FILE, pl, sizeof pl), false);
    s->dirty = true;
    s->sink.types = TYPES;
}

void log_sum_end(log_sum_t *s)
{
    log_sum_pad(s);
    s->on = false;
    s->sink.types = 0;
}
