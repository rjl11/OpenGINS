#include "link_soak.h"

#include <string.h>

#define DG_LEN 32u

static uint32_t mix(uint32_t x)
{
    x ^= x >> 16;
    x *= 0x7FEB352Du;
    x ^= x >> 15;
    x *= 0x846CA68Bu;
    x ^= x >> 16;
    return x;
}

/* Byte i of message seq; i counts from 4 (after the number). */
static void fill(uint32_t seq, uint8_t *p, uint16_t n)
{
    uint32_t s = mix(seq ^ 0xA5A5A5A5u) | 1u;
    for (uint16_t i = 0; i < n; i++) {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        p[i] = (uint8_t)s;
    }
}

uint16_t link_soak_make(uint32_t seq, uint16_t max_len, uint8_t *buf)
{
    if (max_len < 8u) {
        max_len = 8u;
    }
    uint16_t len = (uint16_t)(8u + mix(seq) % (uint32_t)(max_len - 7u));
    memcpy(buf, &seq, 4);
    fill(seq, buf + 4, (uint16_t)(len - 4u));
    return len;
}

static bool check(const uint8_t *p, uint16_t len, uint32_t *seq_out)
{
    uint8_t ref[LINK_MSG_MAX];
    if (len < 4u || len > LINK_MSG_MAX) {
        return false;
    }
    memcpy(seq_out, p, 4);
    fill(*seq_out, ref, (uint16_t)(len - 4u));
    return memcmp(ref, p + 4, len - 4u) == 0;
}

void link_soak_tx_init(link_soak_tx_t *t, uint8_t stream, uint32_t rel_rate,
                       uint32_t dg_rate_hz, uint16_t max_len)
{
    memset(t, 0, sizeof *t);
    t->stream = stream;
    t->rel_rate = rel_rate;
    t->dg_rate_hz = dg_rate_hz;
    t->max_len = max_len > LINK_MSG_MAX ? LINK_MSG_MAX : max_len;
}

void link_soak_tx_reset(link_soak_tx_t *t)
{
    t->rel_seq = 0;
    t->dg_seq = 0;
    t->rel_tokens = 0;
}

void link_soak_rx_reset(link_soak_rx_t *r)
{
    r->rel_next = 0;
    r->dg_started = false;
}

void link_soak_tx_poll(link_soak_tx_t *t, link_t *l, uint64_t now_us)
{
    uint64_t dt = now_us - t->last_us;
    t->last_us = now_us;
    if (dt > 100000u) {
        dt = 100000u; /* no burst after a stall */
    }
    if (t->rel_rate) {
        t->rel_tokens += (int64_t)(dt * t->rel_rate / 1000000u);
        int64_t cap = (int64_t)t->rel_rate / 10 + LINK_MSG_MAX;
        if (t->rel_tokens > cap) {
            t->rel_tokens = cap;
        }
        uint8_t buf[LINK_MSG_MAX];
        while (t->rel_tokens > 0) {
            uint16_t n = link_soak_make(t->rel_seq, t->max_len, buf);
            if (!link_send(l, t->stream, LINK_MSG_TEST_DATA, buf, n)) {
                t->rel_blocked++;
                break;
            }
            t->rel_seq++;
            t->rel_sent_bytes += n;
            t->rel_tokens -= n;
        }
    }
    if (t->dg_rate_hz && link_ready(l) && (int64_t)(now_us - t->dg_next_us) >= 0) {
        uint8_t buf[DG_LEN];
        uint32_t seq = t->dg_seq;
        memcpy(buf, &seq, 4);
        fill(seq, buf + 4, DG_LEN - 4u);
        if (link_send_dgram(l, LINK_MSG_TEST_DATA, buf, DG_LEN)) {
            t->dg_seq++;
        } else {
            t->dg_refused++;
            t->dg_seq++; /* counts as lost at the far end */
        }
        t->dg_next_us = now_us + 1000000u / t->dg_rate_hz;
    }
}

void link_soak_rx_msg(link_soak_rx_t *r, const link_msg_t *m)
{
    uint32_t seq;
    bool ok = check(m->data, m->len, &seq);
    if (m->reliable) {
        if (!ok || seq != r->rel_next) {
            r->r.rel_bad++;
            if (ok) {
                r->rel_next = seq + 1u;
            }
            return;
        }
        r->rel_next++;
        r->r.rel_msgs++;
        r->r.rel_bytes += m->len;
        return;
    }
    if (!ok) {
        r->r.dg_bad++;
        return;
    }
    if (r->dg_started && (int32_t)(seq - r->dg_next) > 0) {
        r->r.dg_lost += seq - r->dg_next;
    }
    r->dg_started = true;
    r->dg_next = seq + 1u;
    r->r.dg_msgs++;
}
