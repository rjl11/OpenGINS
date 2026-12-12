/*
 * One byte ring, several readers (plans/network-serial-port.md, "How"):
 * the USB log's stream (log_rec frames, or NMEA lines in NMEA mode) goes
 * out to the USB port and to the network console from the same ring, each
 * through its own cursor.
 *
 * Every log_fan_put() is one unit: a whole log_rec frame, or (lines mode)
 * one NMEA sentence ending in '\n'. In lines mode a put may also be any
 * piece of text (printf output): units are then whatever ends in '\n', and
 * a reader that falls behind skips to a line start. The writer keeps room for the fastest
 * active reader only (log_fan_space()); a slower one that would be
 * overwritten skips whole units instead, so a slow network client never
 * makes the USB port drop. A reader caught in the middle of a unit first
 * gets the unit's remaining bytes (kept aside), then, in record mode, a
 * LOG_DROPPED frame with the bytes and units it skipped, then the ring
 * again from a unit start. Its stream stays whole frames.
 *
 * Platform-free (shared with the Teensy port). Core 0 only, not thread
 * safe. Host test: firmware/tools/test_log_fan.c.
 */
#ifndef LOG_FAN_H
#define LOG_FAN_H

#include <stdbool.h>
#include <stdint.h>

#include "log_rec.h"

#define LOG_FAN_READERS 2u

typedef struct {
    bool active;
    uint32_t rd;                 /* next ring byte to send (free-running)       */
    uint32_t b;                  /* start of the unit rd is in (b <= rd)        */
    uint8_t tail[LOG_FRAME_MAX]; /* sent before the ring: a unit's rest, a
                                    DROPPED frame or an injected frame         */
    uint16_t tail_n, tail_off;
    uint32_t drop_bytes, drop_units;  /* skipped, not yet reported (DROPPED)  */
    uint32_t skip_bytes, skip_units;  /* skipped since log_fan_reset()        */
    uint32_t sent;                    /* bytes taken since log_fan_reset()    */
} log_fan_reader_t;

typedef struct {
    uint8_t *buf;
    uint32_t size; /* a power of 2 */
    uint32_t wr;   /* free-running */
    bool lines;    /* units are '\n'-terminated lines, not log_rec frames */
    uint32_t used_max;
    log_fan_reader_t r[LOG_FAN_READERS];
} log_fan_t;

void log_fan_init(log_fan_t *f, uint8_t *buf, uint32_t size);
/* Empties the ring and every reader (their active flags stay), clears the
 * counters; lines: the unit kind until the next reset. */
void log_fan_reset(log_fan_t *f, bool lines);

/* Room for the next unit: what the fastest active reader leaves (the whole
 * ring with none active). */
uint32_t log_fan_space(const log_fan_t *f);
/* One whole unit, n <= log_fan_space() (in lines mode any n <= size: the
 * readers that would be overwritten skip lines). */
void log_fan_put(log_fan_t *f, const uint8_t *p, uint32_t n);

/* A reader joins at the next unit (nothing old), or leaves. */
void log_fan_set_active(log_fan_t *f, unsigned i, bool on);
/* Lines mode: reader i starts at the oldest whole line still in the ring
 * (a new client's history). */
void log_fan_rewind(log_fan_t *f, unsigned i);
/* A whole unit (e.g. a START frame) to reader i alone, before its next ring
 * byte; only while nothing is set aside for it. False if it can't. */
bool log_fan_inject(log_fan_t *f, unsigned i, const uint8_t *p, uint32_t n);

/* Contiguous bytes reader i may send now (*p), 0 if none. */
uint32_t log_fan_peek(log_fan_t *f, unsigned i, const uint8_t **p);
/* n of them (at most what log_fan_peek() gave) were sent. */
void log_fan_consume(log_fan_t *f, unsigned i, uint32_t n);
/* Bytes waiting for reader i in the ring (not counting a set-aside unit). */
uint32_t log_fan_pending(const log_fan_t *f, unsigned i);

#endif /* LOG_FAN_H */
