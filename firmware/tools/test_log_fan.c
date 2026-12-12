/*
 * Host test for core/log_fan.c: one ring, a fast and a slow reader. The fast
 * one gets every unit; the slow one only whole frames (or lines), its gaps
 * reported exactly by DROPPED frames; a reader caught mid-unit gets the
 * unit's rest first; injection; an idle reader never holds the writer.
 *
 *   sh firmware/tools/run_host_tests.sh
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "log_fan.h"
#include "log_rec.h"

static int s_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

/* What one reader received. */
typedef struct {
    uint8_t buf[4 << 20];
    uint32_t n;
} out_t;

static out_t s_out[2];

/* Takes up to max bytes for reader i (several peeks). */
static void drain(log_fan_t *f, unsigned i, uint32_t max)
{
    while (max > 0) {
        const uint8_t *p;
        uint32_t n = log_fan_peek(f, i, &p);
        if (n == 0) return;
        if (n > max) n = max;
        memcpy(&s_out[i].buf[s_out[i].n], p, n);
        s_out[i].n += n;
        log_fan_consume(f, i, n);
        max -= n;
    }
}

static uint32_t s_rng = 12345u;
static uint32_t rnd(void)
{
    s_rng = s_rng * 1103515245u + 12345u;
    return s_rng >> 8;
}

/* Parses a reader's stream as frames: every frame whole with a good CRC;
 * IMU-type frames carry a u32 sequence number. Checks the sequence is
 * complete once DROPPED counts are added. Returns the frames seen. */
static unsigned check_frames(const out_t *o, uint32_t expect_last, bool expect_drops, unsigned *starts)
{
    uint32_t pos = 0, next_seq = 0, dropped_units = 0, frames = 0;
    bool saw_drop = false;
    *starts = 0;
    while (pos < o->n) {
        if (o->n - pos < 6 || o->buf[pos] != LOG_SYNC0 || o->buf[pos + 1] != LOG_SYNC1) {
            printf("FAIL bad sync at %u\n", (unsigned)pos);
            s_fail++;
            return frames;
        }
        uint32_t len = o->buf[pos + 3];
        uint8_t ref[LOG_FRAME_MAX];
        uint32_t fl = log_rec_frame(ref, o->buf[pos + 2], &o->buf[pos + 4], len);
        if (pos + fl > o->n || memcmp(ref, &o->buf[pos], fl) != 0) {
            printf("FAIL bad frame at %u\n", (unsigned)pos);
            s_fail++;
            return frames;
        }
        unsigned type = o->buf[pos + 2];
        if (type == LOG_IMU) {
            uint32_t seq;
            memcpy(&seq, &o->buf[pos + 4], 4);
            if (seq != next_seq + dropped_units) {
                printf("FAIL seq %u, expected %u (+%u dropped)\n", (unsigned)seq, (unsigned)next_seq,
                       (unsigned)dropped_units);
                s_fail++;
                return frames;
            }
            next_seq = seq + 1;
            dropped_units = 0;
        } else if (type == LOG_DROPPED) {
            uint32_t b, r;
            memcpy(&b, &o->buf[pos + 4], 4);
            memcpy(&r, &o->buf[pos + 8], 4);
            CHECK(r > 0 && b >= r * 10u);
            dropped_units += r;
            saw_drop = true;
        } else if (type == LOG_START) {
            (*starts)++;
        }
        pos += fl;
        frames++;
    }
    CHECK(next_seq + dropped_units == expect_last + 1);
    CHECK(saw_drop == expect_drops);
    return frames;
}

static void put_imu(log_fan_t *f, uint32_t seq)
{
    uint8_t pl[255];
    uint32_t len = 4u + rnd() % 120u + 6u; /* 10 .. 129 payload bytes */
    memset(pl, (int)(seq & 0xFFu), len);
    memcpy(pl, &seq, 4);
    uint8_t fr[LOG_FRAME_MAX];
    uint32_t n = log_rec_frame(fr, LOG_IMU, pl, len);
    CHECK(n <= log_fan_space(f));
    log_fan_put(f, fr, n);
}

static void test_frames(uint32_t fast_chunk)
{
    static uint8_t ring[1024];
    log_fan_t f;
    log_fan_init(&f, ring, sizeof ring);
    log_fan_reset(&f, false);
    log_fan_set_active(&f, 0, true);
    log_fan_set_active(&f, 1, true);
    memset(s_out, 0, sizeof s_out);

    /* The slow reader joins with a START set aside for it alone. */
    uint8_t st[LOG_FRAME_MAX];
    uint32_t sn = log_rec_frame(st, LOG_START, (const uint8_t *)"\4", 1);
    CHECK(log_fan_inject(&f, 1, st, sn));
    CHECK(!log_fan_inject(&f, 1, st, sn)); /* already one waiting */

    const uint32_t N = 20000;
    for (uint32_t seq = 0; seq < N; seq++) {
        put_imu(&f, seq);
        drain(&f, 0, fast_chunk != 0 ? fast_chunk + rnd() % fast_chunk : 1u << 22); /* fast */
        drain(&f, 1, 13u + rnd() % 40u);   /* slow: odd chunk sizes */
    }
    drain(&f, 0, 1u << 22);
    drain(&f, 1, 1u << 20);
    unsigned starts;
    check_frames(&s_out[0], N - 1, false, &starts);
    CHECK(starts == 0);
    unsigned fr1 = check_frames(&s_out[1], N - 1, true, &starts);
    CHECK(starts == 1);
    CHECK(f.r[0].skip_units == 0);
    CHECK(f.r[1].skip_units > 0);
    CHECK(fr1 < N);
    CHECK(f.used_max <= sizeof ring);
    printf("frames: fast %u B, slow %u B in %u frames, %u skipped (%u B)\n", (unsigned)s_out[0].n,
           (unsigned)s_out[1].n, fr1, (unsigned)f.r[1].skip_units, (unsigned)f.r[1].skip_bytes);
}

static void test_idle_reader(void)
{
    static uint8_t ring[256];
    log_fan_t f;
    log_fan_init(&f, ring, sizeof ring);
    log_fan_reset(&f, false);
    CHECK(log_fan_space(&f) == sizeof ring);
    log_fan_set_active(&f, 1, true);
    memset(s_out, 0, sizeof s_out);
    /* Reader 0 is idle: reader 1 alone sets the room. */
    for (uint32_t seq = 0; seq < 500; seq++) {
        put_imu(&f, seq);
        drain(&f, 1, 1u << 20);
    }
    unsigned starts;
    check_frames(&s_out[1], 499, false, &starts);
    /* Reader 0 joins now: nothing old. */
    log_fan_set_active(&f, 0, true);
    CHECK(log_fan_pending(&f, 0) == 0);
    /* Reader 1 leaves: no longer holds the writer back. */
    log_fan_set_active(&f, 1, false);
    put_imu(&f, 500);
    CHECK(log_fan_pending(&f, 0) > 0);
}

static void test_lines(void)
{
    static uint8_t ring[512];
    log_fan_t f;
    log_fan_init(&f, ring, sizeof ring);
    log_fan_reset(&f, true);
    log_fan_set_active(&f, 0, true);
    log_fan_set_active(&f, 1, true);
    memset(s_out, 0, sizeof s_out);
    const unsigned N = 5000;
    for (unsigned seq = 0; seq < N; seq++) {
        char line[128];
        int len = snprintf(line, sizeof line, "$L,%u,", seq);
        unsigned pad = rnd() % 60u;
        for (unsigned k = 0; k < pad; k++) line[len++] = 'x';
        line[len++] = '\r';
        line[len++] = '\n';
        CHECK((uint32_t)len <= log_fan_space(&f));
        log_fan_put(&f, (const uint8_t *)line, (uint32_t)len);
        drain(&f, 0, 1u << 20);
        drain(&f, 1, 7u + rnd() % 20u);
    }
    drain(&f, 1, 1u << 20);
    /* Both: whole lines with rising numbers; the fast one has them all. */
    for (unsigned i = 0; i < 2; i++) {
        s_out[i].buf[s_out[i].n] = '\0';
        char *s = (char *)s_out[i].buf;
        long prev = -1;
        unsigned lines = 0;
        bool ok = true;
        while (*s) {
            char *nl = strchr(s, '\n');
            if (nl == NULL || strncmp(s, "$L,", 3) != 0 || nl[-1] != '\r') { ok = false; break; }
            long v = strtol(s + 3, NULL, 10);
            if (v <= prev) { ok = false; break; }
            if (i == 0 && v != prev + 1) { ok = false; break; }
            prev = v;
            lines++;
            s = nl + 1;
        }
        CHECK(ok);
        CHECK(prev == (long)N - 1);
        if (i == 1) CHECK(lines < N && lines + f.r[1].skip_units == N);
    }
    /* No DROPPED frame in lines mode. */
    CHECK(memchr(s_out[1].buf, LOG_SYNC0, s_out[1].n) == NULL);

    /* Text in pieces (printf), then a reader rewound for its history: it
     * starts at a whole line and gets everything up to now. */
    log_fan_reset(&f, true);
    log_fan_set_active(&f, 1, false);
    for (unsigned seq = 0; seq < 200; seq++) {
        char line[64];
        int len = snprintf(line, sizeof line, "$L,%u,abcdefgh\r\n", seq);
        for (int at = 0; at < len; at += 5) log_fan_put(&f, (const uint8_t *)line + at, (uint32_t)(len - at < 5 ? len - at : 5));
    }
    log_fan_set_active(&f, 1, true);
    log_fan_rewind(&f, 1);
    s_out[1].n = 0;
    drain(&f, 1, 1u << 20);
    s_out[1].buf[s_out[1].n] = '\0';
    CHECK(s_out[1].n > 400 && s_out[1].n <= sizeof ring);
    CHECK(strncmp((char *)s_out[1].buf, "$L,", 3) == 0);
    CHECK(strstr((char *)s_out[1].buf, "$L,199,abcdefgh\r\n") != NULL);
}

int main(void)
{
    log_rec_init();
    test_frames(0);   /* the fast reader takes everything each time   */
    test_frames(100); /* ... or 100-199 bytes, often stopping mid-frame */
    test_idle_reader();
    test_lines();
    if (s_fail) {
        printf("test_log_fan: %d failures\n", s_fail);
        return 1;
    }
    printf("test_log_fan: ok\n");
    return 0;
}
