#include "log_fan.h"

#include <string.h>

static uint8_t at(const log_fan_t *f, uint32_t pos) { return f->buf[pos & (f->size - 1u)]; }

/* Length of the unit starting at pos (pos < wr). */
static uint32_t unit_len(const log_fan_t *f, uint32_t pos)
{
    if (!f->lines) {
        return 4u + (uint32_t)at(f, pos + 3u) + 2u;
    }
    uint32_t n = 0;
    while (pos + n != f->wr) {
        if (at(f, pos + n++) == '\n') break;
    }
    return n;
}

void log_fan_init(log_fan_t *f, uint8_t *buf, uint32_t size)
{
    memset(f, 0, sizeof *f);
    f->buf = buf;
    f->size = size;
}

static void reader_clear(log_fan_reader_t *r, uint32_t wr)
{
    r->rd = r->b = wr;
    r->tail_n = r->tail_off = 0;
    r->drop_bytes = r->drop_units = 0;
}

void log_fan_reset(log_fan_t *f, bool lines)
{
    f->wr = 0;
    f->lines = lines;
    f->used_max = 0;
    for (unsigned i = 0; i < LOG_FAN_READERS; i++) {
        log_fan_reader_t *r = &f->r[i];
        reader_clear(r, 0);
        r->skip_bytes = r->skip_units = r->sent = 0;
    }
}

uint32_t log_fan_space(const log_fan_t *f)
{
    uint32_t used = 0;
    bool any = false;
    for (unsigned i = 0; i < LOG_FAN_READERS; i++) {
        const log_fan_reader_t *r = &f->r[i];
        if (!r->active) continue;
        uint32_t u = f->wr - r->rd;
        if (!any || u < used) used = u;
        any = true;
    }
    return f->size - used;
}

/* A put of n would overwrite the start of the unit reader r is in (its
 * length is read from there): move it past whole units. */
static void make_room(log_fan_t *f, log_fan_reader_t *r, uint32_t n)
{
    while (f->wr + n - r->b > f->size) {
        uint32_t u = unit_len(f, r->b);
        if (r->rd != r->b) {
            /* In the middle of a unit: its rest goes out first. */
            uint32_t rest = r->b + u - r->rd;
            uint32_t keep = rest <= sizeof r->tail ? rest : (uint32_t)sizeof r->tail;
            for (uint32_t k = 0; k < keep; k++) r->tail[k] = at(f, r->rd + k);
            r->tail_n = (uint16_t)keep;
            r->tail_off = 0;
            r->rd = r->b = r->b + u;
            continue;
        }
        r->rd = r->b = r->b + u;
        r->drop_bytes += u;
        r->drop_units++;
        r->skip_bytes += u;
        r->skip_units++;
    }
}

void log_fan_put(log_fan_t *f, const uint8_t *p, uint32_t n)
{
    for (unsigned i = 0; i < LOG_FAN_READERS; i++) {
        if (f->r[i].active) make_room(f, &f->r[i], n);
    }
    uint32_t off = f->wr & (f->size - 1u);
    uint32_t first = f->size - off < n ? f->size - off : n;
    memcpy(&f->buf[off], p, first);
    memcpy(f->buf, p + first, n - first);
    f->wr += n;
    for (unsigned i = 0; i < LOG_FAN_READERS; i++) {
        const log_fan_reader_t *r = &f->r[i];
        if (r->active && f->wr - r->rd > f->used_max) f->used_max = f->wr - r->rd;
    }
}

void log_fan_set_active(log_fan_t *f, unsigned i, bool on)
{
    log_fan_reader_t *r = &f->r[i];
    if (on && !r->active) reader_clear(r, f->wr);
    r->active = on;
}

void log_fan_rewind(log_fan_t *f, unsigned i)
{
    log_fan_reader_t *r = &f->r[i];
    uint32_t start = f->wr > f->size ? f->wr - f->size : 0u;
    reader_clear(r, start);
    if (start != 0) {
        /* The oldest bytes may be the end of a line: start after it. */
        while (r->rd != f->wr) {
            if (at(f, r->rd++) == '\n') break;
        }
        r->b = r->rd;
    }
}

bool log_fan_inject(log_fan_t *f, unsigned i, const uint8_t *p, uint32_t n)
{
    log_fan_reader_t *r = &f->r[i];
    if (r->tail_off < r->tail_n || r->rd != r->b || n > sizeof r->tail) return false;
    memcpy(r->tail, p, n);
    r->tail_n = (uint16_t)n;
    r->tail_off = 0;
    return true;
}

uint32_t log_fan_peek(log_fan_t *f, unsigned i, const uint8_t **p)
{
    log_fan_reader_t *r = &f->r[i];
    if (r->tail_off < r->tail_n) {
        *p = &r->tail[r->tail_off];
        return (uint32_t)(r->tail_n - r->tail_off);
    }
    if (r->drop_units != 0) {
        if (!f->lines) {
            uint8_t d[8];
            memcpy(&d[0], &r->drop_bytes, 4);
            memcpy(&d[4], &r->drop_units, 4);
            r->tail_n = (uint16_t)log_rec_frame(r->tail, LOG_DROPPED, d, 8);
            r->tail_off = 0;
        }
        r->drop_bytes = r->drop_units = 0;
        if (r->tail_n != 0) {
            *p = r->tail;
            return r->tail_n;
        }
    }
    uint32_t used = f->wr - r->rd;
    if (used == 0) return 0;
    uint32_t off = r->rd & (f->size - 1u);
    uint32_t n = f->size - off;
    if (n > used) n = used;
    *p = &f->buf[off];
    return n;
}

void log_fan_consume(log_fan_t *f, unsigned i, uint32_t n)
{
    log_fan_reader_t *r = &f->r[i];
    r->sent += n;
    if (r->tail_off < r->tail_n) {
        r->tail_off = (uint16_t)(r->tail_off + n);
        if (r->tail_off >= r->tail_n) r->tail_n = r->tail_off = 0;
        return;
    }
    r->rd += n;
    while (r->b != r->rd) {
        uint32_t u = unit_len(f, r->b);
        if (r->rd - r->b < u) break;
        r->b += u;
    }
}

uint32_t log_fan_pending(const log_fan_t *f, unsigned i)
{
    return f->wr - f->r[i].rd;
}
