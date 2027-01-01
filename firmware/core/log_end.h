/*
 * Where an SD log file (app/sd_log.c) really ends. A file is reserved at its
 * full size without being cleared, so one cut off by a power loss has older
 * data in its tail. Its data ends at the last MARK record with the nonce of
 * its own FILE record, the rule field_log.py uses; a MARK comes about once a
 * second and the last one of a pad ends its 512-byte block.
 *
 * Platform-free. Reads through a callback, about 10 windows of
 * LOG_END_WINDOW blocks for a file that was cut off, two blocks for a whole one.
 */
#ifndef LOG_END_H
#define LOG_END_H

#include <stdbool.h>
#include <stdint.h>

/* Several times what the logger writes between two MARKs (512 KB). */
#define LOG_END_WINDOW 1024u

/* n blocks of 512 bytes from block `first` of the file; false on an error. */
typedef bool (*log_end_read_fn)(void *ctx, uint32_t first, uint8_t *buf, uint32_t n);

typedef enum {
    LOG_END_OK,
    LOG_END_EMPTY, /* reserved, never written (or not a log of this number) */
    LOG_END_READ,  /* the card did not answer */
} log_end_t;

/* file_num: the number in the file's name. blocks: its size. buf holds
 * buf_blocks (>= 1). *used: blocks from the start that hold the log. */
log_end_t log_end_find(log_end_read_fn read, void *ctx, uint32_t file_num, uint32_t blocks, uint8_t *buf,
                       uint32_t buf_blocks, uint32_t *used, uint32_t *nonce);

#endif /* LOG_END_H */
