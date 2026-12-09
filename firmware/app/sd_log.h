/*
 * SD card log (plans/sd-card-logging.md): the log records (core/log_rec.h)
 * written to a microSD card with no host, from boot for as long as the unit
 * is powered.
 *
 * Files LOGnnnnn.BIN in the card's root, each reserved contiguous at its full
 * size (sd_file_mib) when it is created, so the data goes to the card as raw
 * sectors in one open multi-block write (drivers/sd_card/sd_spi.h) and the
 * file system is written only when a file is made, deleted or (at a clean
 * stop) cut to its length. A power cut loses at most the last second and
 * leaves a valid file system.
 *
 * Each file starts with a FILE record (a random nonce and the file number),
 * then START (the first file of a log only) and CONFIG; once a second the
 * partial 512-byte block is padded with a MARK record carrying the nonce, and
 * field_log.py keeps only records confirmed by a MARK with the file's nonce,
 * so a file cut by a power cut never shows stale data from an older log in
 * its tail. The next file is reserved as soon as one is started; when the
 * free space would not hold it, the oldest LOG*.BIN is deleted first. Files
 * renamed to anything else are never deleted.
 *
 * FatFs calls are one per main-loop pass and run only while the stream is
 * paused; the longest is in the status (fs_step_max_us).
 *
 * Core 0 only.
 */
#ifndef SD_LOG_H
#define SD_LOG_H

#include <stdbool.h>
#include <stdint.h>

#include "log_rec.h"

typedef struct {
    bool     on;          /* settings_t.sd_log                         */
    bool     raw_imu;     /* LOG_RAW_IMU                                */
    bool     raw_gnss;    /* LOG_RAW_GNSS                               */
    bool     rtcm;        /* LOG_RTCM_IN                                */
    uint32_t file_mib;    /* size of each file                          */
} sd_log_config_t;

/* Writes the CONFIG records of a new file to sink s (log_rec_config()). */
typedef void (*sd_log_config_fn)(log_sink_t *s);
/* FAT time for new files (get_fattime() layout), 0 if unknown. */
typedef uint32_t (*sd_log_time_fn)(void);

typedef struct {
    const char *state;        /* "off", "no card", "logging", ...        */
    bool     card;            /* a card answered                          */
    uint32_t card_mib;
    const char *fs;           /* "exFAT", "FAT32", ... or ""              */
    uint32_t free_mib;        /* at the last check                        */
    uint32_t file_num;        /* being written, 0 none                    */
    uint32_t file_mib;
    uint32_t file_used_kib;   /* written to the card in this file         */
    uint32_t files_made, files_deleted;
    uint32_t bytes_per_s;     /* to the card, last full second            */
    uint32_t ring_used, ring_max, ring_size;
    uint32_t busy_max_us, busy_last_us;
    uint32_t busy_hist[6];    /* < 1, < 4, < 16, < 64, < 256 ms, more     */
    uint32_t fs_step_max_us;  /* longest FatFs call                       */
    uint32_t dropped_bytes, dropped_recs;
    uint32_t errors;
    const char *last_error;   /* "" none                                  */
    uint32_t spi_hz;
    int32_t  minutes_left;    /* at the current rate, -1 unknown          */
} sd_log_status_t;

/* Pins and SPI from board_pins.h; false if no DMA channel is free (the log
 * stays off). */
bool sd_log_init(sd_log_config_fn config_fn, sd_log_time_fn time_fn);

/* Settings; applied live (on -> off closes the file cleanly). */
void sd_log_configure(const sd_log_config_t *c);

/* Call on every main-loop pass. Returns true if it did work. */
bool sd_log_poll(uint64_t now);

void sd_log_status(sd_log_status_t *out);

#endif /* SD_LOG_H */
