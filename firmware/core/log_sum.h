/*
 * The 1 Hz summary beside an SD log (SUMnnnnn.BIN, plans/remote-log-upload.md):
 * a log sink that keeps the first GNSS and NAV record of each second, every
 * TIME, START and DROPPED and the CONFIG text, and gives them out as 512-byte
 * blocks. The same format as a log: a FILE record with a nonce of its own
 * first, MARK records confirm what is before them, so log_end.c and
 * field_log.py read it as they are.
 *
 * Platform-free; who writes the blocks is the caller's business
 * (app/sd_log.c). Never holds the log up: a record with no room is dropped
 * and counted here.
 */
#ifndef LOG_SUM_H
#define LOG_SUM_H

#include <stdbool.h>
#include <stdint.h>

#include "log_rec.h"

#define LOG_SUM_BLK 512u

typedef struct {
    log_sink_t sink;             /* add it with log_rec_add_sink()              */
    /* How many blocks can be taken now. */
    uint32_t (*room)(void *ctx);
    /* Block number i of the file. marked: it ends with a MARK, so the file
     * may end here. */
    void (*out)(void *ctx, uint32_t i, const uint8_t *block, bool marked);
    void    *ctx;
    bool     on, full;           /* full: the file's place is used up           */
    uint32_t nonce, blocks;      /* of the file; room for this many             */
    uint32_t made, fill, seq;    /* blocks given out, bytes in the present one  */
    bool     dirty;              /* records since the last MARK                 */
    uint32_t dropped;            /* records, since log_sum_init()               */
    uint32_t gnss_s;             /* second of the last GNSS record kept         */
    uint64_t nav_us;             /* time of the last NAV record kept            */
    bool     nav_due;
    uint8_t  blk[LOG_SUM_BLK];
} log_sum_t;

void log_sum_init(log_sum_t *s, uint32_t (*room)(void *), void (*out)(void *, uint32_t, const uint8_t *, bool), void *ctx);
/* A new file: its FILE record. size_mib: for that record. */
void log_sum_begin(log_sum_t *s, uint32_t num, uint32_t nonce, uint32_t part, uint32_t blocks);
/* A frame past the sink, e.g. the log's own DROPPED record. */
void log_sum_frame(log_sum_t *s, const uint8_t *f, uint32_t n);
/* MARKs to the end of the block; nothing if nothing is unconfirmed. */
void log_sum_pad(log_sum_t *s);
/* The file ends: pads, and takes no more. */
void log_sum_end(log_sum_t *s);

#endif /* LOG_SUM_H */
