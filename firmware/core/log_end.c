#include "log_end.h"

#include <string.h>

#include "log_rec.h"

#define BLK 512u

typedef struct {
    log_end_read_fn read;
    void *ctx;
    uint8_t *buf;
    uint32_t buf_blocks, blocks, nonce;
    bool failed;
} find_t;

/* A pad is at most a block and a few bytes, its last MARK whole in one block. */
static bool has_mark(const uint8_t *b, uint32_t nonce)
{
    for (uint32_t i = 0; i + 14u <= BLK; i++) {
        if (b[i] != LOG_SYNC0 || b[i + 1] != LOG_SYNC1 || b[i + 2] != LOG_MARK || b[i + 3] < 8u) continue;
        if (memcmp(&b[i + 4], &nonce, 4) == 0) return true;
    }
    return false;
}

/* The last block with a MARK in window w, counted from 1; 0 = none. */
static uint32_t last_in(find_t *f, uint32_t w)
{
    const uint32_t first = w * LOG_END_WINDOW;
    uint32_t end = f->blocks - first < LOG_END_WINDOW ? f->blocks : first + LOG_END_WINDOW;
    while (end > first) {
        const uint32_t n = end - first < f->buf_blocks ? end - first : f->buf_blocks;
        if (!f->read(f->ctx, end - n, f->buf, n)) {
            f->failed = true;
            return 0;
        }
        for (uint32_t i = n; i-- > 0;) {
            if (has_mark(&f->buf[i * BLK], f->nonce)) return end - n + i + 1u;
        }
        end -= n;
    }
    return 0;
}

log_end_t log_end_find(log_end_read_fn read, void *ctx, uint32_t file_num, uint32_t blocks, uint8_t *buf,
                       uint32_t buf_blocks, uint32_t *used, uint32_t *nonce)
{
    find_t f = { .read = read, .ctx = ctx, .buf = buf, .buf_blocks = buf_blocks, .blocks = blocks };
    uint8_t frame[LOG_FRAME_MAX];
    uint32_t num;
    *used = 0;
    if (blocks == 0) return LOG_END_EMPTY;
    if (!read(ctx, 0, buf, 1)) return LOG_END_READ;
    memcpy(&f.nonce, &buf[4], 4);
    memcpy(&num, &buf[8], 4);
    *nonce = f.nonce;
    if (buf[2] != LOG_FILE || buf[3] != 16u || num != file_num || log_rec_frame(frame, LOG_FILE, &buf[4], 16) != 22u ||
        memcmp(frame, buf, 22) != 0) {
        return LOG_END_EMPTY;
    }
    if (!read(ctx, blocks - 1u, buf, 1)) return LOG_END_READ;
    if (has_mark(buf, f.nonce)) {
        *used = blocks;
        return LOG_END_OK;
    }
    /* Windows up to the end have a MARK, those after it none. */
    uint32_t lo = 0, hi = (blocks - 1u) / LOG_END_WINDOW + 1u;
    uint32_t end = last_in(&f, 0);
    while (!f.failed && hi - lo > 1u) {
        const uint32_t mid = lo + (hi - lo) / 2u, e = last_in(&f, mid);
        if (e != 0) {
            lo = mid;
            end = e;
        } else {
            hi = mid;
        }
    }
    if (f.failed) return LOG_END_READ;
    *used = end;
    return end != 0 ? LOG_END_OK : LOG_END_EMPTY;
}
