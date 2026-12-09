#include "sd_log.h"

#include <stdio.h>
#include <string.h>

#include "board_pins.h"
#include "ff.h"
#include "hardware/clocks.h"
#include "pico/rand.h"
#include "pico/time.h"
#include "sd_card.h"
#include "usb_log.h"

#define BLK          512u
#define RING_SIZE    (96u * BLK)            /* 48 KB, whole blocks          */
#define MARK_MIN     (6u + 8u)              /* smallest MARK frame          */
#define ROLL_AT      (2u * LOG_FRAME_MAX + MARK_MIN) /* bytes left: next file */
#define HDR_ROOM     2048u                  /* FILE, START, CONFIG at a new file */
#define FLUSH_US     1000000u               /* pad the partial block this often */
#define RETRY_US     5000000u               /* no card / no file system      */
#define FULL_RETRY_US 10000000u             /* card full: check again        */
#define SPARE_BYTES  (1024u * 1024u)        /* left free beyond a new file   */
#define MIB_MIN      16u
#define MIB_MAX      4095u

typedef enum {
    ST_OFF,     /* setting off, or no DMA channel                         */
    ST_WAIT,    /* waiting to probe again                                 */
    ST_PROBE,   /* finding the card                                       */
    ST_MOUNT,
    ST_SCAN,    /* the LOG*.BIN numbers on the card                       */
    ST_RUN,     /* logging                                                */
    ST_DRAIN,   /* switched off: writing what the ring holds              */
    ST_FINISH,  /* switched off: the file cut to its length               */
} st_t;

typedef struct {
    bool     used;
    uint32_t num, lba, sectors;
    uint32_t written; /* blocks on the card */
    uint32_t nonce;
} file_t;

static bool s_hw;
static sd_spi_t s_sd;
static FATFS s_fs;
static FIL s_fil;
static sd_log_config_t s_cfg;
static sd_log_config_fn s_config_fn;
static st_t s_st = ST_OFF;
static uint64_t s_wait_until;
static bool s_mounted;

/* ring: whole 512-byte blocks go to the card from s_rd */
static uint8_t s_ring[RING_SIZE] __attribute__((aligned(4)));
static uint32_t s_wr, s_rd, s_used, s_ring_max;
static bool s_inflight; /* the block at s_rd is going to the card */

/* files: s_cons is being written to the card, s_prod is where new records
 * go (the same, or the next once the ring passed a file end), s_next is
 * reserved and waiting */
static file_t s_files[3];
static file_t *s_cons, *s_prod, *s_next;
static uint32_t s_prod_left; /* bytes left in s_prod at the ring's write side */
static uint32_t s_newest, s_oldest; /* LOG numbers on the card */
static uint32_t s_part;     /* files in this log */
static bool s_started;      /* START written for this log */
static uint32_t s_mark_seq;
static bool s_job_prep;     /* reserve the next file when the stream allows */
static uint64_t s_full_until;
static uint64_t s_next_flush;

/* status */
static uint32_t s_files_made, s_files_deleted, s_errors;
static const char *s_last_error = "";
static const char *s_fs_name = "";
static uint32_t s_free_mib;
static uint32_t s_fs_step_max_us;
static uint32_t s_bytes, s_bytes_prev, s_bps;
static uint64_t s_next_sec;

static uint32_t types_wanted(void);

/* ---- ring and sink ------------------------------------------------------ */

static void ring_put(const uint8_t *p, uint32_t n)
{
    uint32_t first = RING_SIZE - s_wr < n ? RING_SIZE - s_wr : n;
    memcpy(&s_ring[s_wr], p, first);
    memcpy(s_ring, p + first, n - first);
    s_wr = (s_wr + n) % RING_SIZE;
    s_used += n;
    if (s_used > s_ring_max) s_ring_max = s_used;
    s_prod_left -= n;
}

/* MARK records filling exactly r bytes (r == 0 or r >= MARK_MIN). */
static void pad(uint32_t r)
{
    uint8_t pl[255], f[LOG_FRAME_MAX];
    memset(pl, 0, sizeof pl);
    while (r > 0) {
        uint32_t n = r > LOG_FRAME_MAX ? LOG_FRAME_MAX : r;
        if (r - n > 0 && r - n < MARK_MIN) n = r - MARK_MIN;
        memcpy(&pl[0], &s_prod->nonce, 4);
        memcpy(&pl[4], &s_mark_seq, 4);
        s_mark_seq++;
        ring_put(f, log_rec_frame(f, LOG_MARK, pl, n - 6u));
        r -= n;
    }
}

/* Pads the partial block (MARK confirms everything before it). */
static void pad_block(void)
{
    if (s_prod == NULL) return;
    uint32_t r = (BLK - s_wr % BLK) % BLK;
    if (r == 0) return;
    if (r < MARK_MIN) r += BLK;
    if (RING_SIZE - s_used < r || s_prod_left < r + MARK_MIN) return;
    pad(r);
}

static log_sink_t s_sink;

static void set_types(void)
{
    /* Once the log has started, also between files (records dropped and
     * counted while the next file is made). */
    uint32_t t = (s_st == ST_RUN && (s_prod != NULL || s_started)) ? types_wanted() : 0u;
    if (t != s_sink.types) {
        bool text = (t & LOG_BIT(LOG_TEXT)) != (s_sink.types & LOG_BIT(LOG_TEXT));
        s_sink.types = t;
        if (text) usb_log_text_apply();
    }
}

static void start_file(file_t *f);

/* Near the end of the producer's file: fill it up and go on in the next. */
static void prod_fit(void)
{
    if (s_prod == NULL || s_prod_left >= ROLL_AT) return;
    if (RING_SIZE - s_used < s_prod_left + HDR_ROOM) return; /* later */
    pad(s_prod_left);
    s_prod = NULL;
    if (s_next != NULL) {
        file_t *f = s_next;
        s_next = NULL;
        start_file(f);
    }
    set_types();
}

static uint32_t sink_space(void *ctx)
{
    (void)ctx;
    prod_fit();
    if (s_prod == NULL) return 0;
    uint32_t free = RING_SIZE - s_used;
    uint32_t room = s_prod_left > MARK_MIN ? s_prod_left - MARK_MIN : 0u;
    return free < room ? free : room;
}

static void sink_put(void *ctx, const uint8_t *p, uint32_t n)
{
    (void)ctx;
    ring_put(p, n);
}

static log_sink_t s_sink = { .space = sink_space, .put = sink_put };

static uint32_t types_wanted(void)
{
    uint32_t t = LOG_TYPES_USB | LOG_BIT(LOG_CONFIG) | LOG_BIT(LOG_FILE) | LOG_BIT(LOG_MARK) |
                 LOG_BIT(LOG_NAV_DEBUG);
    if (s_cfg.raw_imu) t |= LOG_BIT(LOG_RAW_IMU);
    if (s_cfg.raw_gnss) t |= LOG_BIT(LOG_RAW_GNSS);
    if (s_cfg.rtcm) t |= LOG_BIT(LOG_RTCM_IN);
    return t;
}

/* A reserved file becomes the producer's: FILE, START (once per log),
 * CONFIG go first. */
static void start_file(file_t *f)
{
    s_prod = f;
    s_prod_left = f->sectors * BLK;
    if (s_cons == NULL) s_cons = f;
    s_part++;
    uint32_t mib = f->sectors / 2048u;
    uint8_t pl[16];
    memcpy(&pl[0], &f->nonce, 4);
    memcpy(&pl[4], &f->num, 4);
    memcpy(&pl[8], &s_part, 4);
    memcpy(&pl[12], &mib, 4);
    uint8_t fr[LOG_FRAME_MAX];
    ring_put(fr, log_rec_frame(fr, LOG_FILE, pl, sizeof pl));
    /* START and CONFIG go through the sink (its types must take them). */
    uint32_t keep = s_sink.types;
    s_sink.types = types_wanted();
    if (!s_started) {
        log_rec_sink_reset(&s_sink);
        log_rec_start(&s_sink, time_us_64(), (uint32_t)clock_get_hz(clk_sys));
        s_started = true;
    }
    if (s_config_fn != NULL) s_config_fn(&s_sink);
    s_sink.types = keep;
    s_job_prep = true; /* reserve the one after */
}

/* ---- errors and restart ------------------------------------------------- */

static void reset_files(void)
{
    memset(s_files, 0, sizeof s_files);
    s_cons = s_prod = s_next = NULL;
    s_wr = s_rd = s_used = 0;
    s_inflight = false;
    s_job_prep = false;
    s_started = false;
    s_part = 0;
}

static void restart(const char *why, uint64_t now, uint32_t after_us)
{
    if (why != NULL) {
        s_errors++;
        s_last_error = why;
        printf("[sd] %s\n", why);
    }
    if (s_sd.st != SD_STREAM_IDLE) sd_spi_stream_abort(&s_sd);
    if (s_mounted) {
        f_mount(NULL, "", 0);
        s_mounted = false;
    }
    reset_files();
    s_st = ST_WAIT;
    s_wait_until = now + after_us;
    set_types();
}

/* ---- FatFs steps (stream closed) --------------------------------------- */

static void name_of(char *b, size_t cap, uint32_t num) { snprintf(b, cap, "LOG%05lu.BIN", (unsigned long)num); }

static bool is_log_name(const char *n, uint32_t *num)
{
    if (strlen(n) != 12) return false;
    if ((n[0] | 0x20) != 'l' || (n[1] | 0x20) != 'o' || (n[2] | 0x20) != 'g') return false;
    uint32_t v = 0;
    for (int i = 3; i < 8; i++) {
        if (n[i] < '0' || n[i] > '9') return false;
        v = v * 10u + (uint32_t)(n[i] - '0');
    }
    if (n[8] != '.' || (n[9] | 0x20) != 'b' || (n[10] | 0x20) != 'i' || (n[11] | 0x20) != 'n') return false;
    *num = v;
    return true;
}

static void fs_time(uint64_t t0)
{
    uint32_t us = (uint32_t)(time_us_64() - t0);
    if (us > s_fs_step_max_us) s_fs_step_max_us = us;
}

static bool in_use(uint32_t num)
{
    for (int i = 0; i < 3; i++) {
        if (s_files[i].used && s_files[i].num == num) return true;
    }
    return false;
}

static file_t *free_slot(void)
{
    for (int i = 0; i < 3; i++) {
        if (!s_files[i].used) return &s_files[i];
    }
    return NULL;
}

/* One step of reserving the next file: make room, or create it. Returns
 * false on a card error. */
static bool prep_step(uint64_t now)
{
    if (now < s_full_until) return true;
    uint32_t mib = s_cfg.file_mib < MIB_MIN ? MIB_MIN : s_cfg.file_mib > MIB_MAX ? MIB_MAX : s_cfg.file_mib;
    if (s_fs.fs_type != FS_EXFAT && mib > 4095u) mib = 4095u;
    uint64_t need = (uint64_t)mib * 1024u * 1024u;

    DWORD free_cl;
    FATFS *fs;
    uint64_t t0 = time_us_64();
    FRESULT fr = f_getfree("", &free_cl, &fs);
    fs_time(t0);
    if (fr != FR_OK) return false;
    uint64_t free_b = (uint64_t)free_cl * fs->csize * BLK;
    s_free_mib = (uint32_t)(free_b >> 20);
    if (free_b < need + SPARE_BYTES) {
        /* Full: delete the oldest LOG file not in use, one per step. */
        while (s_oldest <= s_newest && in_use(s_oldest)) s_oldest++;
        if (s_oldest > s_newest) {
            s_last_error = "card full, nothing to delete";
            s_full_until = now + FULL_RETRY_US;
            return true;
        }
        char name[16];
        name_of(name, sizeof name, s_oldest);
        t0 = time_us_64();
        fr = f_unlink(name);
        fs_time(t0);
        if (fr == FR_OK) {
            s_files_deleted++;
            printf("[sd] card full: deleted %s\n", name);
        } else if (fr != FR_NO_FILE && fr != FR_NO_PATH) {
            return false;
        }
        s_oldest++;
        return true;
    }

    file_t *f = free_slot();
    if (f == NULL) return true;
    char name[16];
    name_of(name, sizeof name, s_newest + 1u);
    t0 = time_us_64();
    fr = f_open(&s_fil, name, FA_CREATE_NEW | FA_WRITE);
    if (fr == FR_EXIST) {
        fs_time(t0);
        s_newest++; /* a name taken by something else: the next one */
        return true;
    }
    if (fr == FR_OK) fr = f_expand(&s_fil, (FSIZE_t)need, 1);
    if (fr == FR_OK) {
        f->num = s_newest + 1u;
        f->lba = (uint32_t)(s_fs.database + (LBA_t)s_fs.csize * (s_fil.obj.sclust - 2u));
        f->sectors = (uint32_t)(need / BLK);
        f->written = 0;
        f->nonce = get_rand_32();
        fr = f_close(&s_fil);
    } else {
        f_close(&s_fil);
        f_unlink(name);
    }
    fs_time(t0);
    if (fr == FR_DENIED) {
        /* no contiguous room this size: treat as full */
        s_last_error = "no contiguous space for a new file";
        s_full_until = now + FULL_RETRY_US;
        return true;
    }
    if (fr != FR_OK) return false;
    f->used = true;
    s_newest = f->num;
    if (s_oldest == 0) s_oldest = f->num;
    s_files_made++;
    s_job_prep = false;
    s_full_until = 0;
    if (s_last_error[0] == 'c' || s_last_error[0] == 'n') s_last_error = "";
    if (s_prod == NULL && s_st == ST_RUN) {
        start_file(f); /* sets s_job_prep for the one after */
        set_types();
    } else {
        s_next = f;
    }
    return true;
}

/* At a clean stop: the last file cut to what was written, reserved files
 * nobody wrote deleted. */
static void finish(void)
{
    char name[16];
    for (int i = 0; i < 3; i++) {
        file_t *f = &s_files[i];
        if (!f->used) continue;
        name_of(name, sizeof name, f->num);
        uint64_t t0 = time_us_64();
        if (f->written == 0) {
            f_unlink(name);
        } else if (f->written < f->sectors && f_open(&s_fil, name, FA_WRITE | FA_OPEN_EXISTING) == FR_OK) {
            f_lseek(&s_fil, (FSIZE_t)f->written * BLK);
            f_truncate(&s_fil);
            f_close(&s_fil);
        }
        fs_time(t0);
        f->used = false;
    }
    f_mount(NULL, "", 0);
    s_mounted = false;
    reset_files();
    printf("[sd] stopped\n");
}

/* ---- public ------------------------------------------------------------- */

bool sd_log_init(sd_log_config_fn config_fn, sd_log_time_fn time_fn)
{
    s_config_fn = config_fn;
    log_rec_add_sink(&s_sink);
    s_hw = sd_spi_init(&s_sd, PIN_SD_SPI, PIN_SD_SCK, PIN_SD_MOSI, PIN_SD_MISO, PIN_SD_CS, SD_SPI_HZ);
    if (!s_hw) {
        s_last_error = "no free DMA channel";
        return false;
    }
    sd_card_attach(&s_sd, time_fn);
    s_next_sec = time_us_64() + 1000000u;
    return true;
}

void sd_log_configure(const sd_log_config_t *c)
{
    s_cfg = *c;
    if (!s_hw) return;
    if (c->on && (s_st == ST_OFF || s_st == ST_DRAIN || s_st == ST_FINISH)) {
        if (s_st == ST_OFF) {
            sd_spi_probe_reset(&s_sd);
            s_st = ST_PROBE;
        }
        /* DRAIN / FINISH run to their end, then the poll starts again. */
    } else if (!c->on) {
        if (s_st == ST_RUN) {
            pad_block();
            s_prod = NULL;
            s_next_flush = 0;
            s_st = ST_DRAIN;
            printf("[sd] stopping\n");
        } else if (s_st == ST_WAIT || s_st == ST_PROBE || s_st == ST_MOUNT || s_st == ST_SCAN) {
            restart(NULL, 0, 0);
            s_st = ST_OFF;
        }
    }
    set_types();
}

/* The block stream: write full blocks, follow file ends, pause for jobs. */
static bool stream_step(uint64_t now)
{
    sd_stream_state_t ss = sd_spi_stream_poll(&s_sd, now);
    if (ss == SD_STREAM_FAILED) {
        restart("card write failed (card pulled?)", now, 1000000u);
        return true;
    }
    if (ss == SD_STREAM_READY && s_inflight) {
        s_inflight = false;
        s_rd = (s_rd + BLK) % RING_SIZE;
        s_used -= BLK;
        s_cons->written++;
        s_bytes += BLK;
    }
    if (ss == SD_STREAM_READY) {
        bool file_end = s_cons->written >= s_cons->sectors;
        bool job = s_st == ST_RUN && s_job_prep && now >= s_full_until;
        if (file_end || job || (s_st == ST_DRAIN && s_used < BLK)) {
            sd_spi_stream_close(&s_sd);
            return true;
        }
        if (s_used >= BLK) {
            sd_spi_stream_write(&s_sd, &s_ring[s_rd]);
            s_inflight = true;
            return true;
        }
        return false;
    }
    if (ss != SD_STREAM_IDLE) return false;

    /* Stream closed: next file, a FatFs job, or open again. */
    if (s_cons != NULL && s_cons->written >= s_cons->sectors) {
        s_cons->used = false;
        /* The producer is in the next file, or (it is waiting for one) the
         * ring is empty and start_file() sets the consumer later. */
        s_cons = (s_prod != NULL && s_prod != s_cons) ? s_prod : NULL;
    }
    if (s_job_prep && now >= s_full_until && s_st == ST_RUN) {
        if (!prep_step(now)) restart("card error while making a file", now, RETRY_US);
        return true;
    }
    if (s_st == ST_DRAIN && s_used < BLK) {
        s_st = ST_FINISH;
        return true;
    }
    if (s_cons != NULL && s_used >= BLK) {
        int rc = sd_spi_stream_open(&s_sd, s_cons->lba + s_cons->written);
        if (rc != SD_SPI_OK) restart("card refused the write", now, 1000000u);
        return true;
    }
    return false;
}

bool sd_log_poll(uint64_t now)
{
    if (now >= s_next_sec) {
        s_bps = s_bytes - s_bytes_prev;
        s_bytes_prev = s_bytes;
        s_next_sec += 1000000u;
    }
    if (!s_hw) return false;

    switch (s_st) {
    case ST_OFF:
        return false;
    case ST_WAIT:
        if (now < s_wait_until) return false;
        if (!s_cfg.on) {
            s_st = ST_OFF;
            return false;
        }
        sd_spi_probe_reset(&s_sd);
        s_st = ST_PROBE;
        return true;
    case ST_PROBE: {
        int rc = sd_spi_probe(&s_sd, now);
        if (rc == SD_SPI_PENDING) return true;
        if (rc != SD_SPI_OK) {
            s_last_error = rc == SD_SPI_NO_CARD ? "no card" : sd_spi_strerror(rc);
            s_st = ST_WAIT;
            s_wait_until = now + RETRY_US;
            return true;
        }
        s_st = ST_MOUNT;
        return true;
    }
    case ST_MOUNT: {
        uint64_t t0 = time_us_64();
        FRESULT fr = f_mount(&s_fs, "", 1);
        fs_time(t0);
        if (fr != FR_OK) {
            restart(fr == FR_NO_FILESYSTEM ? "no FAT32 / exFAT file system on the card" : "card mount failed", now,
                    RETRY_US);
            return true;
        }
        s_mounted = true;
        s_fs_name = s_fs.fs_type == FS_EXFAT ? "exFAT" : s_fs.fs_type == FS_FAT32 ? "FAT32" : "FAT12/16";
        s_st = ST_SCAN;
        return true;
    }
    case ST_SCAN: {
        DIR d;
        FILINFO fi;
        uint32_t lo = UINT32_MAX, hi = 0, num;
        uint64_t t0 = time_us_64();
        FRESULT fr = f_opendir(&d, "/");
        while (fr == FR_OK && (fr = f_readdir(&d, &fi)) == FR_OK && fi.fname[0] != '\0') {
            if (!(fi.fattrib & AM_DIR) && is_log_name(fi.fname, &num)) {
                if (num < lo) lo = num;
                if (num > hi) hi = num;
            }
        }
        f_closedir(&d);
        fs_time(t0);
        if (fr != FR_OK) {
            restart("card directory unreadable", now, RETRY_US);
            return true;
        }
        s_newest = hi;
        s_oldest = lo == UINT32_MAX ? 0 : lo;
        reset_files();
        s_job_prep = true;
        s_full_until = 0;
        s_mark_seq = 0;
        s_next_flush = now + FLUSH_US;
        s_st = ST_RUN;
        s_last_error = "";
        printf("[sd] %s card, %lu MiB; LOG files %lu .. %lu\n", s_fs_name,
               (unsigned long)(s_sd.sectors / 2048u), (unsigned long)s_oldest, (unsigned long)s_newest);
        return true;
    }
    case ST_RUN:
    case ST_DRAIN: {
        bool worked = false;
        if (s_st == ST_RUN && s_prod != NULL) {
            prod_fit();
            if (now >= s_next_flush) {
                s_next_flush = now + FLUSH_US;
                pad_block();
                worked = true;
            }
        }
        worked |= stream_step(now);
        set_types();
        return worked;
    }
    case ST_FINISH:
        finish();
        s_st = ST_OFF;
        if (s_cfg.on) { /* switched on again meanwhile */
            sd_spi_probe_reset(&s_sd);
            s_st = ST_PROBE;
        }
        set_types();
        return true;
    }
    return false;
}

void sd_log_status(sd_log_status_t *o)
{
    static const char *const k_state[] = { "off", "waiting", "finding card", "mounting", "reading card",
                                           "logging", "stopping", "stopping" };
    memset(o, 0, sizeof *o);
    o->state = !s_hw ? "no DMA" : (s_st == ST_WAIT && s_last_error[0]) ? s_last_error : k_state[s_st];
    if (s_st == ST_RUN && s_prod == NULL && s_cons == NULL) o->state = s_last_error[0] ? s_last_error : "making a file";
    o->card = s_sd.present;
    o->card_mib = s_sd.present ? s_sd.sectors / 2048u : 0u;
    o->fs = s_mounted ? s_fs_name : "";
    o->free_mib = s_free_mib;
    const file_t *f = s_cons != NULL ? s_cons : s_prod;
    if (f != NULL) {
        o->file_num = f->num;
        o->file_mib = f->sectors / 2048u;
        o->file_used_kib = f->written / 2u;
    }
    o->files_made = s_files_made;
    o->files_deleted = s_files_deleted;
    o->bytes_per_s = s_bps;
    o->ring_used = s_used;
    o->ring_max = s_ring_max;
    o->ring_size = RING_SIZE;
    o->busy_max_us = s_sd.busy_max_us;
    o->busy_last_us = s_sd.busy_last_us;
    memcpy(o->busy_hist, s_sd.busy_hist, sizeof o->busy_hist);
    o->fs_step_max_us = s_fs_step_max_us;
    o->dropped_bytes = s_sink.drop_total;
    o->dropped_recs = s_sink.drop_recs_total;
    o->errors = s_errors;
    o->last_error = s_last_error;
    o->spi_hz = s_sd.hz;
    o->minutes_left = (s_bps > 0 && s_mounted) ? (int32_t)((uint64_t)s_free_mib * 1048576u / s_bps / 60u) : -1;
}
