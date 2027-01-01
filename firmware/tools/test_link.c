/*
 * Host test for core/link (plans/coprocessor-split.md, "The link"): COBS and
 * the CRC, then two link ends joined by a simulated 4 MBaud wire in each
 * direction that can flip bits, drop bytes and cut bursts. Checks in-order,
 * exactly-once delivery of the reliable streams, the credits (a slow
 * consumer never overflows), a peer restart and a protocol mismatch.
 *
 *   gcc -O2 -Wall -Wextra -I firmware/core/link firmware/tools/test_link.c \
 *       firmware/core/link/link.c firmware/core/link/link_cobs.c \
 *       firmware/core/link/link_soak.c -o temp/test_link && temp/test_link
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "link.h"
#include "link_blob.h"
#include "rtcm_frame.h"
#include "link_cobs.h"
#include "link_msg.h"
#include "link_soak.h"
#include "link_time.h"

static int s_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

static uint32_t s_rng = 12345u;
static uint32_t rnd(void)
{
    s_rng ^= s_rng << 13;
    s_rng ^= s_rng >> 17;
    s_rng ^= s_rng << 5;
    return s_rng;
}
/* True with probability p (0..1). */
static int chance(double p) { return (double)(rnd() & 0xFFFFFFu) < p * 16777216.0; }

/* ---- COBS and CRC ------------------------------------------------------ */

static void test_cobs(void)
{
    static const uint8_t check[] = "123456789";
    CHECK(link_crc32(check, 9) == 0xCBF43926u);

    uint8_t src[1200], enc[LINK_COBS_MAX(1200) + 1], dec[1200];
    for (int round = 0; round < 2000; round++) {
        size_t n = rnd() % sizeof src;
        int mode = round % 4;
        for (size_t i = 0; i < n; i++) {
            uint8_t b = (uint8_t)rnd();
            if (mode == 0) b = 0;
            if (mode == 1) b = b ? b : 1;           /* no zeros: 254-byte blocks */
            if (mode == 2 && (rnd() & 7u) == 0) b = 0;
            src[i] = b;
        }
        size_t e = link_cobs_encode(src, n, enc);
        CHECK(e <= LINK_COBS_MAX(n));
        for (size_t i = 0; i < e; i++) {
            CHECK(enc[i] != 0);
        }
        enc[e] = 0;
        link_cobs_dec_t d;
        link_cobs_dec_init(&d, dec, sizeof dec);
        int r = 0;
        for (size_t i = 0; i <= e; i++) {
            r = link_cobs_dec_byte(&d, enc[i]);
            if (i < e) CHECK(r == 0);
        }
        if (n == 0) {
            /* one code byte 0x01: a frame of zero bytes */
            CHECK(r == 1 && d.len == 0);
        } else {
            CHECK(r == 1 && d.len == n && memcmp(dec, src, n) == 0);
        }
    }
    /* Oversize: reported at the delimiter, and the next frame decodes. */
    uint8_t small[16];
    link_cobs_dec_t d;
    link_cobs_dec_init(&d, small, sizeof small);
    memset(src, 7, 40);
    size_t e = link_cobs_encode(src, 40, enc);
    int r = 0;
    for (size_t i = 0; i < e; i++) r = link_cobs_dec_byte(&d, enc[i]);
    CHECK(link_cobs_dec_byte(&d, 0) == -1);
    e = link_cobs_encode(src, 10, enc);
    for (size_t i = 0; i < e; i++) r = link_cobs_dec_byte(&d, enc[i]);
    CHECK(link_cobs_dec_byte(&d, 0) == 1 && d.len == 10);
    (void)r;
}

/* ---- simulated wire ------------------------------------------------------ */

#define PIPE_N (1u << 18)
#define BYTE_NS 2500u /* 4 MBaud 8N1 */

typedef struct {
    uint8_t  b[PIPE_N];
    uint64_t t_ns[PIPE_N];
    uint32_t head, tail;
    uint64_t wire_free_ns;
    double   p_flip, p_drop, p_burst;
} pipe_t;

static void pipe_send(pipe_t *p, const uint8_t *d, size_t n, uint64_t now_ns)
{
    uint64_t t = p->wire_free_ns > now_ns ? p->wire_free_ns : now_ns;
    size_t burst = 0;
    for (size_t i = 0; i < n; i++) {
        t += BYTE_NS;
        if (burst) { burst--; continue; }
        if (chance(p->p_burst)) { burst = 20 + rnd() % 300; continue; }
        if (chance(p->p_drop)) continue;
        uint8_t b = d[i];
        if (chance(p->p_flip)) b ^= (uint8_t)(1u << (rnd() & 7u));
        p->b[p->head % PIPE_N] = b;
        p->t_ns[p->head % PIPE_N] = t + 20000u; /* 20 us latency */
        p->head++;
    }
    p->wire_free_ns = t;
}

static size_t pipe_recv(pipe_t *p, uint8_t *out, size_t max, uint64_t now_ns)
{
    size_t n = 0;
    while (p->tail != p->head && n < max && p->t_ns[p->tail % PIPE_N] <= now_ns) {
        out[n++] = p->b[p->tail % PIPE_N];
        p->tail++;
    }
    return n;
}

/* ---- one end ------------------------------------------------------------ */

typedef struct {
    link_t          l;
    link_soak_tx_t  tx;
    link_soak_rx_t  rx;
    pipe_t         *out;
    uint64_t        release_ns;
    int             block_out;
    int             paused;
    /* The slow consumer on TEST_B: a 2 KB ring drained at drain_rate. */
    uint32_t        ring_fill, ring_max, drain_rate, ring_overflow;
    uint64_t        ring_drained;
    double          drain_acc;
    uint32_t        events_new, events_hello;
} end_t;

/* Blob test: documents from main to co. */
static uint8_t s_doc_rx_buf[8192];
static link_blob_rx_t s_doc_rx;
static uint32_t s_docs_ok, s_docs_bad;

static void doc_fill(uint8_t *p, uint16_t len, uint32_t n)
{
    for (uint16_t i = 0; i < len; i++) p[i] = (uint8_t)(n * 31u + i * 7u + (i >> 8));
}

/* RTCM test: frames from the coprocessor's caster into the main unit's
 * COM1 ring, as co_svc.c sends them and svc_link.c takes them. */
#define RTCM_RING 4096u
static rtcm_frame_t s_rfr;
static uint32_t s_rtcm_fill, s_rtcm_overflow, s_rtcm_ok, s_rtcm_bad, s_rtcm_next;
static uint64_t s_rtcm_bytes;

static void rtcm_cb(void *ctx, const uint8_t *f, size_t len)
{
    (void)ctx;
    s_rtcm_fill += (uint32_t)len;
    s_rtcm_bytes += len;
    if (s_rtcm_fill > RTCM_RING) s_rtcm_overflow++;
    uint32_t seq = f[5] | (uint32_t)f[6] << 8;
    if (seq == (s_rtcm_next & 0xFFFFu)) {
        s_rtcm_ok++;
    } else {
        s_rtcm_bad++;
    }
    s_rtcm_next = seq + 1u;
}

static void on_msg(void *ctx, const link_msg_t *m)
{
    end_t *e = ctx;
    if (m->type == LINK_MSG_RTCM_IN && m->len >= 2) {
        rtcm_frame_push(&s_rfr, m->data + 1, m->len - 1u, rtcm_cb, NULL);
        return;
    }
    if (m->type == LINK_MSG_DOC) {
        if (link_blob_rx_piece(&s_doc_rx, m->data, m->len) == 1) {
            static uint8_t ref[8192];
            uint32_t n = s_doc_rx.buf[0] | (uint32_t)s_doc_rx.buf[1] << 8;
            doc_fill(ref, s_doc_rx.total, n);
            ref[0] = (uint8_t)n;
            ref[1] = (uint8_t)(n >> 8);
            if (s_doc_rx.total == 7000u + n % 168u && memcmp(ref, s_doc_rx.buf, s_doc_rx.total) == 0) {
                s_docs_ok++;
            } else {
                s_docs_bad++;
            }
        }
        return;
    }
    if (m->type != LINK_MSG_TEST_DATA) return;
    if (m->reliable && m->stream == LINK_ST_TEST_B && e->ring_max) {
        e->ring_fill += m->len;
        if (e->ring_fill > e->ring_max) e->ring_overflow++;
    }
    link_soak_rx_msg(&e->rx, m);
}

static void on_event(void *ctx, link_event_t ev)
{
    end_t *e = ctx;
    if (ev == LINK_EV_PEER_NEW) {
        e->events_new++;
        link_soak_tx_reset(&e->tx);
        link_soak_rx_reset(&e->rx);
        e->ring_fill = 0;
    } else {
        e->events_hello++;
    }
}

static void end_init(end_t *e, link_role_t role, uint16_t session, uint16_t proto, pipe_t *out)
{
    memset(e, 0, sizeof *e);
    link_cfg_t c = {
        .role = role, .board = LINK_BOARD_HOST, .proto_version = proto,
        .fw = role == LINK_ROLE_MAIN ? "main-test" : "co-test",
        .session = session, .on_msg = on_msg, .on_event = on_event, .ctx = e,
    };
    link_init(&e->l, &c);
    e->out = out;
}

static void end_step(end_t *e, pipe_t *in, uint64_t now_ns)
{
    if (e->paused) return;
    uint64_t now_us = now_ns / 1000u;
    uint8_t buf[4096];
    size_t n;
    while ((n = pipe_recv(in, buf, sizeof buf, now_ns)) > 0) {
        link_rx(&e->l, buf, n, now_us);
    }
    if (e->ring_max) {
        e->drain_acc += (double)e->drain_rate * 50e-6;
        uint32_t d = (uint32_t)e->drain_acc;
        e->drain_acc -= d;
        if (d > e->ring_fill) d = e->ring_fill;
        e->ring_fill -= d;
        e->ring_drained += d;
        link_set_rx_room(&e->l, LINK_ST_TEST_B,
                         e->ring_fill < e->ring_max ? e->ring_max - e->ring_fill : 0);
    }
    link_soak_tx_poll(&e->tx, &e->l, now_us);
    link_poll(&e->l, now_us);
    if (e->block_out && now_ns >= e->release_ns) {
        link_tx_release(&e->l);
        e->block_out = 0;
        link_poll(&e->l, now_us);
    }
    if (!e->block_out) {
        const uint8_t *p = link_tx_take(&e->l, &n);
        if (p) {
            pipe_send(e->out, p, n, now_ns);
            e->release_ns = e->out->wire_free_ns;
            e->block_out = 1;
        }
    }
}

static pipe_t s_ab, s_ba;
static end_t s_a, s_b;

static void run(uint64_t *now_ns, double seconds)
{
    uint64_t end = *now_ns + (uint64_t)(seconds * 1e9);
    for (; *now_ns < end; *now_ns += 50000u) { /* main loops every 50 us */
        end_step(&s_a, &s_ba, *now_ns);
        end_step(&s_b, &s_ab, *now_ns);
    }
}

static void setup(uint16_t proto_b)
{
    memset(&s_ab, 0, sizeof s_ab);
    memset(&s_ba, 0, sizeof s_ba);
    end_init(&s_a, LINK_ROLE_MAIN, 0x1111, LINK_PROTO_VERSION, &s_ab);
    end_init(&s_b, LINK_ROLE_COPROC, 0x2222, proto_b, &s_ba);
    /* main -> co: free running on TEST_A; co -> main: TEST_B into a 2 KB
     * ring on the main unit drained at 5 kB/s (RTCM into COM1). */
    link_soak_tx_init(&s_a.tx, LINK_ST_TEST_A, 300000u, 50u, LINK_MSG_MAX);
    link_soak_tx_init(&s_b.tx, LINK_ST_TEST_B, 100000u, 100u, 300u);
    s_a.ring_max = 2048u;
    s_a.drain_rate = 5000u;
}

static void report(const char *name, const end_t *e)
{
    const link_stats_t *s = &e->l.st;
    printf("  %s: rel %u msgs %u B bad %u | dg %u lost %u | frames tx %u retx %u rto %u nak %u "
           "| rx %u crc %u cobs %u hdr %u dup %u ooo %u other %u | blocked %u\n",
           name, e->rx.r.rel_msgs, e->rx.r.rel_bytes, e->rx.r.rel_bad, e->rx.r.dg_msgs,
           e->rx.r.dg_lost, s->tx_frames, s->tx_retx_frames, s->tx_rto, s->tx_nak_retx,
           s->rx_frames, s->rx_crc_err, s->rx_cobs_err, s->rx_hdr_err, s->rx_dup, s->rx_ooo,
           s->rx_other_session, e->tx.rel_blocked);
}

static void test_clean(void)
{
    printf("clean wire, 3 s\n");
    uint64_t now = 0;
    setup(LINK_PROTO_VERSION);
    run(&now, 3.0);
    report("main", &s_a);
    report("co  ", &s_b);
    CHECK(link_proto_match(&s_a.l) && link_proto_match(&s_b.l));
    CHECK(link_peer_up(&s_a.l, now / 1000u) && link_peer_up(&s_b.l, now / 1000u));
    CHECK(s_a.events_new == 1 && s_b.events_new == 1);
    CHECK(s_b.rx.r.rel_bad == 0 && s_a.rx.r.rel_bad == 0);
    CHECK(s_b.rx.r.rel_bytes > 850000u);            /* 300 kB/s for ~3 s */
    CHECK(s_b.rx.r.dg_lost == 0 && s_a.rx.r.dg_lost == 0);
    CHECK(s_b.rx.r.dg_msgs > 140u && s_a.rx.r.dg_msgs > 280u);
    CHECK(s_a.l.st.rx_crc_err == 0 && s_b.l.st.rx_crc_err == 0);
    CHECK(s_a.l.st.tx_retx_frames == 0 && s_b.l.st.tx_retx_frames == 0);
    /* Credits: the slow consumer never overflowed and paced the sender. */
    CHECK(s_a.ring_overflow == 0);
    CHECK(s_a.rx.r.rel_bytes > 14000u && s_a.rx.r.rel_bytes < 2048u + 3u * 5000u + 600u);
    CHECK(s_b.tx.rel_blocked > 0);
}

static void test_noisy(void)
{
    printf("noisy wire (bit flips, dropped bytes, bursts), 10 s\n");
    uint64_t now = 0;
    setup(LINK_PROTO_VERSION);
    for (int i = 0; i < 2; i++) {
        pipe_t *p = i ? &s_ba : &s_ab;
        p->p_flip = 2e-5;
        p->p_drop = 1e-5;
        p->p_burst = 2e-6;
    }
    run(&now, 10.0);
    /* Let what is in flight settle on a clean wire. */
    s_ab.p_flip = s_ab.p_drop = s_ab.p_burst = 0;
    s_ba.p_flip = s_ba.p_drop = s_ba.p_burst = 0;
    s_a.tx.rel_rate = s_b.tx.rel_rate = 0;
    run(&now, 1.0);
    report("main", &s_a);
    report("co  ", &s_b);
    CHECK(s_b.rx.r.rel_bad == 0 && s_a.rx.r.rel_bad == 0);
    CHECK(s_b.l.st.rx_crc_err + s_b.l.st.rx_cobs_err > 0);
    CHECK(s_a.l.st.tx_retx_frames > 0);
    CHECK(s_b.rx.r.rel_bytes == s_a.tx.rel_sent_bytes);  /* every byte, once */
    CHECK(s_a.rx.r.rel_bytes == s_b.tx.rel_sent_bytes);
    CHECK(s_b.rx.r.rel_bytes > 2500000u);
    CHECK(s_a.ring_overflow == 0);
    CHECK(s_a.events_new == 1 && s_b.events_new == 1);
}

static void test_restart(void)
{
    printf("coprocessor restart mid-stream, and a silent peer\n");
    uint64_t now = 0;
    setup(LINK_PROTO_VERSION);
    run(&now, 1.0);
    uint32_t before = s_b.rx.r.rel_msgs;
    CHECK(before > 0);
    /* Restart: new session, its soak state from scratch. */
    link_restart(&s_b.l, 0x3333);
    link_soak_tx_reset(&s_b.tx);
    link_soak_rx_reset(&s_b.rx);
    memset(&s_b.rx.r, 0, sizeof s_b.rx.r);
    memset(&s_a.rx.r, 0, sizeof s_a.rx.r);
    run(&now, 1.0);
    report("main", &s_a);
    report("co  ", &s_b);
    CHECK(s_a.events_new == 2 && s_b.events_new == 2);
    CHECK(s_b.rx.r.rel_bad == 0 && s_a.rx.r.rel_bad == 0);
    CHECK(s_b.rx.r.rel_bytes > 200000u);
    CHECK(s_a.rx.r.rel_msgs > 0);
    CHECK(link_proto_match(&s_a.l));

    /* Silent for 2 s (held in reset without a new session), then back. */
    s_b.paused = 1;
    run(&now, 2.0);
    CHECK(!link_peer_up(&s_a.l, now / 1000u));
    CHECK(s_a.l.rto_us == LINK_RTO_MAX_US);
    s_b.paused = 0;
    s_ab.tail = s_ab.head; /* what was sent meanwhile never arrived */
    uint32_t mid = s_b.rx.r.rel_bytes;
    run(&now, 2.0);
    report("main", &s_a);
    report("co  ", &s_b);
    CHECK(link_peer_up(&s_a.l, now / 1000u));
    CHECK(s_b.rx.r.rel_bad == 0 && s_a.rx.r.rel_bad == 0);
    CHECK(s_b.rx.r.rel_bytes > mid + 300000u);
    CHECK(s_a.events_new == 2);
}

/* Documents of about 7 KB in pieces while the soak runs, on a noisy wire. */
/* The peer holds CTS: the block out never finishes and the other half of the
 * TX buffer fills, so a resend can't be encoded. The timeout must count once
 * per resend, not on every poll. */
static void test_stall(void)
{
    printf("transmitter held for 2 s\n");
    uint64_t now = 0;
    setup(LINK_PROTO_VERSION);
    run(&now, 1.0);
    for (int i = 0; i < 1000 && !s_a.block_out; i++) run(&now, 50e-6);
    CHECK(s_a.block_out);
    uint32_t rto = s_a.l.st.tx_rto;
    s_a.release_ns = UINT64_MAX;
    run(&now, 2.0);
    rto = s_a.l.st.tx_rto - rto;
    printf("  %u timeouts\n", rto);
    CHECK(rto >= 1 && rto <= 10);
    s_a.release_ns = now;
    uint32_t mid = s_b.rx.r.rel_bytes;
    run(&now, 1.0);
    report("main", &s_a);
    report("co  ", &s_b);
    CHECK(s_b.rx.r.rel_bad == 0 && s_a.rx.r.rel_bad == 0);
    CHECK(s_b.rx.r.rel_bytes > mid + 150000u);
    CHECK(s_a.l.rto_us == LINK_RTO_US);
}

static void test_blob(void)
{
    printf("documents in pieces (link_blob), noisy wire\n");
    uint64_t now = 0;
    setup(LINK_PROTO_VERSION);
    s_ab.p_flip = 1e-5;
    s_ab.p_burst = 1e-6;
    link_blob_rx_init(&s_doc_rx, s_doc_rx_buf, sizeof s_doc_rx_buf);
    s_docs_ok = s_docs_bad = 0;
    static uint8_t doc[8192];
    link_blob_tx_t tx = { 0 };
    uint32_t started = 0, done = 0;
    uint64_t end = now + 5000000000ull;
    for (; now < end; now += 50000u) {
        if (!tx.active && link_ready(&s_a.l)) {
            if (started) done++;
            uint16_t len = (uint16_t)(7000u + started % 168u);
            doc_fill(doc, len, started);
            doc[0] = (uint8_t)started;
            doc[1] = (uint8_t)(started >> 8);
            link_blob_tx_start(&tx, LINK_MSG_DOC, LINK_ST_DOC, 0, doc, len);
            started++;
        }
        link_blob_tx_poll(&tx, &s_a.l);
        end_step(&s_a, &s_ba, now);
        end_step(&s_b, &s_ab, now);
    }
    s_ab.p_flip = s_ab.p_burst = 0;
    run(&now, 0.5);
    printf("  %u documents sent, %u received whole, %u bad, piece errors %u\n", done, s_docs_ok,
           s_docs_bad, s_doc_rx.errors);
    CHECK(s_docs_bad == 0 && s_doc_rx.errors == 0);
    CHECK(done > 20u && s_docs_ok >= done); /* beside the 300 kB/s soak */
    CHECK(s_b.rx.r.rel_bad == 0);

    /* A piece out of order (as after a restart) is dropped; the next
     * document starts clean. */
    uint8_t p[LINK_BLOB_HDR + 4] = { 3, 0, 8, 0, 4, 0, 1, 2, 3, 4 };
    link_blob_rx_t r;
    uint8_t buf[16];
    link_blob_rx_init(&r, buf, sizeof buf);
    CHECK(link_blob_rx_piece(&r, p, sizeof p) == -1);
    p[4] = 0;
    CHECK(link_blob_rx_piece(&r, p, sizeof p) == 0);
    p[4] = 4;
    CHECK(link_blob_rx_piece(&r, p, sizeof p) == 1 && r.total == 8 && r.id == 3);
    p[2] = 20; p[4] = 0; /* longer than the buffer */
    CHECK(link_blob_rx_piece(&r, p, sizeof p) == -1);
}

/* An RTCM3 frame with payload len (>= 6), message 1077, seq in bytes 5..6. */
static size_t rtcm_make(uint8_t *f, uint16_t len, uint32_t seq)
{
    f[0] = 0xD3;
    f[1] = (uint8_t)(len >> 8);
    f[2] = (uint8_t)len;
    f[3] = 1077u >> 4;
    f[4] = (uint8_t)((1077u & 15u) << 4);
    f[5] = (uint8_t)seq;
    f[6] = (uint8_t)(seq >> 8);
    for (uint16_t i = 4; i < len; i++) f[3 + i] = (uint8_t)(seq + i);
    uint32_t c = rtcm_crc24q(f, 3u + len);
    f[3 + len] = (uint8_t)(c >> 16);
    f[4 + len] = (uint8_t)(c >> 8);
    f[5 + len] = (uint8_t)c;
    return 6u + len;
}

/* RTCM frames of 6..1029 bytes, split into messages on the RTCM stream,
 * reassembled on the main unit; the credit is the COM1 ring's room, drained
 * slower than the caster would send. Noisy wire, soak running beside. */
static void test_rtcm(void)
{
    printf("RTCM over the link into a slow COM1 ring, noisy wire\n");
    uint64_t now = 0;
    setup(LINK_PROTO_VERSION);
    s_ab.p_flip = s_ba.p_flip = 1e-5;
    rtcm_frame_init(&s_rfr);
    s_rtcm_fill = s_rtcm_overflow = s_rtcm_ok = s_rtcm_bad = s_rtcm_next = 0;
    s_rtcm_bytes = 0;
    uint8_t f[RTCM_FRAME_MAX];
    size_t flen = 0;
    uint32_t seq = 0, waits = 0;
    double drain = 0;
    const double rate = 8000.0; /* COM1 bytes/s */
    for (uint64_t end = now + 10000000000ull; now < end; now += 50000u) {
        drain += rate * 50e-6;
        uint32_t d = (uint32_t)drain;
        drain -= d;
        s_rtcm_fill = d > s_rtcm_fill ? 0 : s_rtcm_fill - d;
        uint32_t room = RTCM_RING - (s_rtcm_fill < RTCM_RING ? s_rtcm_fill : RTCM_RING);
        room = room > s_rfr.n ? room - (uint32_t)s_rfr.n : 0;
        link_set_rx_room(&s_a.l, LINK_ST_RTCM, room);
        /* The coprocessor: a frame goes whole once the credit has room. */
        if (link_ready(&s_b.l)) {
            if (flen == 0) flen = rtcm_make(f, (uint16_t)(6u + rnd() % 1018u), seq);
            size_t pieces = (flen + LINK_MSG_MAX - 2u) / (LINK_MSG_MAX - 1u);
            if (link_send_room(&s_b.l, LINK_ST_RTCM) >= flen + pieces) {
                uint8_t msg[LINK_MSG_MAX];
                msg[0] = 0;
                for (size_t at = 0; at < flen; at += LINK_MSG_MAX - 1u) {
                    size_t n = flen - at < LINK_MSG_MAX - 1u ? flen - at : LINK_MSG_MAX - 1u;
                    memcpy(msg + 1, f + at, n);
                    CHECK(link_send(&s_b.l, LINK_ST_RTCM, LINK_MSG_RTCM_IN, msg, (uint16_t)(n + 1u)));
                }
                seq++;
                flen = 0;
            } else {
                waits++;
            }
        }
        end_step(&s_a, &s_ba, now);
        end_step(&s_b, &s_ab, now);
    }
    s_ab.p_flip = s_ba.p_flip = 0;
    run(&now, 1.0);
    printf("  %u frames sent, %u in order, %u out of order, %u crc, ring overflows %u, "
           "%.0f B/s through, %u waits\n",
           seq, s_rtcm_ok, s_rtcm_bad, s_rfr.crc_errors, s_rtcm_overflow,
           (double)s_rtcm_bytes / 11.0, waits);
    CHECK(s_rtcm_bad == 0 && s_rfr.crc_errors == 0 && s_rtcm_overflow == 0);
    CHECK(s_rtcm_ok + 1u >= seq && s_rtcm_ok > 100u);
    CHECK((double)s_rtcm_bytes / 11.0 > rate * 0.8); /* the ring kept busy */
}

static void test_mismatch(void)
{
    printf("protocol version mismatch\n");
    uint64_t now = 0;
    setup(LINK_PROTO_VERSION + 1u);
    run(&now, 0.5);
    CHECK(!link_proto_match(&s_a.l) && !link_proto_match(&s_b.l));
    const link_hello_t *h = link_peer_hello(&s_a.l);
    CHECK(h && h->proto_version == LINK_PROTO_VERSION + 1u && strcmp(h->fw, "co-test") == 0);
    CHECK(h && h->role == LINK_ROLE_COPROC);
    CHECK(link_peer_up(&s_a.l, now / 1000u));
}

/* The time fit: a coprocessor clock 30 ppm fast and 12.345 s behind, its
 * edge stamps late by 0..2 us (interrupt latency),
 * both stamps rounded to whole microseconds as the timers give them. */
static void test_time(void)
{
    printf("time fit\n");
    link_time_t t;
    link_time_init(&t);
    double off;
    CHECK(!link_time_offset(&t, 0, &off));
    uint64_t main_us = 50000000u;
    for (int i = 0; i < 100; i++, main_us += 100003u) {
        double co = (double)main_us * (1.0 + 30e-6) - 12345000.0 + (double)(rnd() % 2000u) * 1e-3; /* edge IRQ latency 0..2 us */
        link_time_add(&t, (uint64_t)co, main_us);
    }
    uint64_t co_q = (uint64_t)((double)main_us * (1.0 + 30e-6) - 12345000.0);
    CHECK(link_time_offset(&t, co_q, &off));
    double err = (double)co_q + off - (double)main_us;
    printf("  rms %u ns max %u ns, prediction error %.3f us, rate %.2f ppm\n", t.resid_rms_ns,
           t.resid_max_ns, err, t.c1 * 1e6);
    CHECK(err > -1.5 && err < 1.5);
    CHECK(t.resid_rms_ns > 100u && t.resid_rms_ns < 900u && t.resid_max_ns < 2500u);
    CHECK(t.c1 < -25e-6 && t.c1 > -35e-6);
    /* The main unit restarts: its clock jumps back; the fit starts over. */
    link_time_add(&t, co_q + 100000u, 1000000u);
    CHECK(t.restarts == 1 && t.n == 1 && !t.valid);
}

int main(void)
{
    test_cobs();
    test_time();
    test_clean();
    test_noisy();
    test_restart();
    test_stall();
    test_blob();
    test_rtcm();
    test_mismatch();
    if (s_fail == 0) {
        printf("test_link: all passed\n");
        return 0;
    }
    printf("test_link: %d failed\n", s_fail);
    return 1;
}
