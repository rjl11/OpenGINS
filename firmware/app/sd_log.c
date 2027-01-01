#include "sd_log.h"

#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "board_pins.h"
#include "ff.h"
#include "diskio.h" /* after ff.h: its types */
#include "hardware/clocks.h"
#include "pico/rand.h"
#include "pico/time.h"
#include "log_sum.h"
#include "sd_card.h"
#include "usb_log.h"

#define BLK          512u
#define RING_SIZE    (64u * BLK)            /* 32 KB, whole blocks          */
#define MARK_MIN     (6u + 8u)              /* smallest MARK frame          */
#define ROLL_AT      (2u * LOG_FRAME_MAX + MARK_MIN) /* bytes left: next file */
#define HDR_ROOM     2048u                  /* FILE, START, CONFIG at a new file */
#define FLUSH_US     1000000u               /* pad the partial block this often */
#define RETRY_US     5000000u               /* no card / no file system      */
#define FULL_RETRY_US 10000000u             /* card full: check again        */
#define SPARE_BYTES  (1024u * 1024u)        /* left free beyond a new file   */
#define MIB_MIN      16u
#define MIB_MAX      4095u
#define LOOK_US      2000000u               /* log off: the card stays mounted after a request */
#define SUM_SHARE    16u                    /* a summary's place: this part of its log's */
#define SUM_FLUSH_US 10000000u              /* its partial block is padded this often    */
#define SUM_QUEUE    8u                     /* blocks waiting for the card               */

typedef enum {
    ST_OFF,     /* setting off, or no DMA channel                         */
    ST_WAIT,    /* waiting to probe again                                 */
    ST_PROBE,   /* finding the card                                       */
    ST_MOUNT,
    ST_SCAN,    /* the LOG*.BIN numbers on the card                       */
    ST_RUN,     /* logging                                                */
    ST_DRAIN,   /* switched off: writing what the ring holds              */
    ST_FINISH,  /* switched off: the file cut to its length               */
    ST_LOOK,    /* off, but mounted: files are asked for                  */
} st_t;

typedef struct {
    bool     used;
    uint32_t num, lba, sectors;
    uint32_t written; /* blocks on the card */
    uint32_t nonce;
    int8_t   sum;     /* its summary in s_sums, -1 none */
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
static file_t *s_made; /* reserved, its summary not yet */
static uint32_t s_prod_left; /* bytes left in s_prod at the ring's write side */
static uint32_t s_newest, s_oldest; /* LOG numbers on the card */
static uint32_t s_part;     /* files in this log */
static bool s_started;      /* START written for this log */
static uint32_t s_mark_seq;
static bool s_job_prep;     /* reserve the next file when the stream allows */
static uint64_t s_full_until;
static bool s_in_pieces;    /* enough free space, but not in one piece */
static uint64_t s_next_flush;

/* status */
static uint32_t s_files_made, s_files_deleted, s_errors;
static const char *s_last_error = "";
static const char *s_fs_name = "";
static uint32_t s_free_mib;
static volatile uint32_t s_volume, s_files_seq;
static uint32_t s_fs_step_max_us;
static uint32_t s_bytes, s_bytes_prev, s_bps;
static uint64_t s_next_sec;

static uint32_t types_wanted(void);

/* ---- the summary (declared here, below) --------------------------------- */

static void sum_frame(const uint8_t *f, uint32_t n);
static void sum_start(file_t *f);
static void sum_config(void);
static void sum_reset(void);
#if APP_SD_FILES
static bool sum_in_use(uint32_t num);
#endif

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
    if (p[2] == LOG_DROPPED) sum_frame(p, n); /* the log's gaps show in its summary */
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
    sum_start(f);
    if (!s_started) {
        log_rec_sink_reset(&s_sink);
        log_rec_start(&s_sink, time_us_64(), (uint32_t)clock_get_hz(clk_sys));
        s_started = true;
    }
    if (s_config_fn != NULL) s_config_fn(&s_sink);
    sum_config();
    s_sink.types = keep;
    s_job_prep = true; /* reserve the one after */
}

/* ---- errors and restart ------------------------------------------------- */

static void reset_files(void)
{
    memset(s_files, 0, sizeof s_files);
    s_cons = s_prod = s_next = s_made = NULL;
    sum_reset();
    s_wr = s_rd = s_used = 0;
    s_inflight = false;
    s_job_prep = false;
    s_in_pieces = false;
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

static void name_of(char *b, size_t cap, uint32_t num) { snprintf(b, cap, "LOG%05lu.BIN", (unsigned long)(num % 100000u)); }
#if APP_SD_FILES
static void sum_name_of(char *b, size_t cap, uint32_t num) { snprintf(b, cap, "SUM%05lu.BIN", (unsigned long)(num % 100000u)); }
#endif

/* LOGnnnnn.BIN, or SUMnnnnn.BIN (*sum). */
static bool is_log_name(const char *n, uint32_t *num, bool *sum)
{
    if (strlen(n) != 12) return false;
    const char a = (char)(n[0] | 0x20), b = (char)(n[1] | 0x20), c = (char)(n[2] | 0x20);
    *sum = a == 's' && b == 'u' && c == 'm';
    if (!*sum && (a != 'l' || b != 'o' || c != 'g')) return false;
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

#if APP_SD_FILES
/* ---- files for a download (sd_log.h, "Files") --------------------------- */

static const sd_log_files_cb_t *s_cb[SD_LOG_CLIENTS];
static volatile bool s_list_want[SD_LOG_CLIENTS];
static volatile uint32_t s_open_want[SD_LOG_CLIENTS]; /* file number, 0 = none; OPEN_SUM: its summary */
static volatile uint32_t s_hold[SD_LOG_CLIENTS];
static uint32_t s_held[SD_LOG_CLIENTS];               /* s_hold at the last pass */
static sd_log_file_t s_list[SD_LOG_LIST_MAX];
#define OPEN_SUM 0x80000000u

static bool files_wanted(void)
{
    for (int k = 0; k < SD_LOG_CLIENTS; k++) {
        if (s_list_want[k] || s_open_want[k] != 0) return true;
    }
    return false;
}

static void files_fail(const char *why)
{
    for (int k = 0; k < SD_LOG_CLIENTS; k++) {
        if (s_list_want[k]) {
            s_list_want[k] = false;
            s_cb[k]->list(NULL, 0, 0, 0, why);
        }
        const uint32_t want = s_open_want[k];
        if (want != 0) {
            s_open_want[k] = 0;
            s_cb[k]->open(want & ~OPEN_SUM, (want & OPEN_SUM) != 0, 0, 0, why);
        }
    }
}

static void list_files(const sd_log_files_cb_t *cb)
{
    DIR d;
    FILINFO fi;
    uint32_t num, n = 0, total = 0;
    bool sum;
    uint64_t t0 = time_us_64();
    FRESULT fr = f_opendir(&d, "/");
    while (fr == FR_OK && (fr = f_readdir(&d, &fi)) == FR_OK && fi.fname[0] != '\0') {
        if ((fi.fattrib & AM_DIR) || !is_log_name(fi.fname, &num, &sum)) continue;
        if (!sum) total++;
        /* A log and its summary share an entry; the other one was most
         * likely the last. */
        uint32_t at = n;
        while (at > 0 && s_list[at - 1u].num != num) at--;
        if (at > 0) {
            at--;
        } else {
            at = n;
            if (n == SD_LOG_LIST_MAX) { /* full: in place of the oldest */
                at = 0;
                for (uint32_t i = 1; i < n; i++) {
                    if (s_list[i].num < s_list[at].num) at = i;
                }
                if (num < s_list[at].num) continue;
            } else {
                n++;
            }
            s_list[at] = (sd_log_file_t){ .num = num, .open = in_use(num) };
        }
        if (sum) {
            s_list[at].sum_size = fi.fsize;
        } else {
            s_list[at].size = fi.fsize;
            s_list[at].fat_time = (uint32_t)fi.fdate << 16 | fi.ftime;
        }
    }
    f_closedir(&d);
    if (fr == FR_OK && s_st != ST_RUN) { /* the logger keeps it up to date */
        DWORD free_cl;
        FATFS *fs;
        fr = f_getfree("", &free_cl, &fs);
        if (fr == FR_OK) s_free_mib = (uint32_t)((uint64_t)free_cl * fs->csize * BLK >> 20);
    }
    fs_time(t0);
    cb->list(s_list, n, total, s_free_mib, fr == FR_OK ? NULL : "card directory unreadable");
}

/* The logger's files are in one piece; a copy made on a PC may not be. */
static bool in_one_piece(void)
{
    if (s_fs.fs_type == FS_EXFAT && s_fil.obj.stat == 2) return true; /* "no FAT chain" */
    const FSIZE_t step = (FSIZE_t)s_fs.csize * BLK;
    DWORD cl = s_fil.obj.sclust;
    for (FSIZE_t at = 0; at < f_size(&s_fil); at += step, cl++) {
        if (f_lseek(&s_fil, at + BLK) != FR_OK || s_fil.clust != cl) return false;
    }
    return true;
}

static void find_file(const sd_log_files_cb_t *cb, uint32_t num, bool sum)
{
    char name[16];
    uint32_t lba = 0;
    uint64_t size = 0, t0 = time_us_64();
    const char *err = NULL;
    if (sum) sum_name_of(name, sizeof name, num);
    else name_of(name, sizeof name, num);
    if (sum ? sum_in_use(num) : in_use(num)) {
        err = "the file is being written";
    } else if (f_open(&s_fil, name, FA_READ) != FR_OK) {
        err = "no such file";
    } else {
        size = f_size(&s_fil);
        lba = (uint32_t)(s_fs.database + (LBA_t)s_fs.csize * (s_fil.obj.sclust - 2u));
        if (size < BLK) err = "the file is empty";
        else if (!in_one_piece()) err = "the file is in pieces on the card";
        f_close(&s_fil);
    }
    fs_time(t0);
    cb->open(num, sum, lba, size, err);
}

/* Mounted, no stream open: one answer per pass, the clients in turn. */
static void files_serve(void)
{
    static unsigned s_turn;
    for (unsigned i = 0; i < SD_LOG_CLIENTS; i++) {
        const unsigned k = (s_turn + i) % SD_LOG_CLIENTS;
        const uint32_t want = s_open_want[k];
        if (s_list_want[k]) {
            s_list_want[k] = false;
            list_files(s_cb[k]);
        } else if (want != 0) {
            s_open_want[k] = 0;
            find_file(s_cb[k], want & ~OPEN_SUM, (want & OPEN_SUM) != 0);
        } else {
            continue;
        }
        s_turn = k + 1u;
        return;
    }
}

/* A held file the full-card rule passed over is its oldest again. */
static void hold_step(void)
{
    for (int k = 0; k < SD_LOG_CLIENTS; k++) {
        const uint32_t h = s_hold[k];
        if (h == s_held[k]) continue;
        if (s_held[k] != 0 && s_held[k] < s_oldest) s_oldest = s_held[k];
        s_held[k] = h;
    }
}

void sd_log_files_init(sd_log_client_t who, const sd_log_files_cb_t *cb) { s_cb[who] = cb; }
void sd_log_list_request(sd_log_client_t who) { s_list_want[who] = s_cb[who] != NULL; }
void sd_log_open_request(sd_log_client_t who, uint32_t num, bool sum)
{
    if (s_cb[who] == NULL) return;
    s_hold[who] = num;
    s_open_want[who] = num | (sum ? OPEN_SUM : 0u);
}
void sd_log_release(sd_log_client_t who)
{
    s_open_want[who] = 0;
    s_hold[who] = 0;
}
static bool held(uint32_t num)
{
    for (int k = 0; k < SD_LOG_CLIENTS; k++) {
        if (num == s_hold[k]) return true;
    }
    return false;
}

/* The volume serial number from the boot sector (FatFs keeps it to itself). */
static void read_volume(void)
{
    static uint8_t b[BLK] __attribute__((aligned(4)));
    uint32_t v = 0;
    const unsigned at = s_fs.fs_type == FS_EXFAT ? 100u : s_fs.fs_type == FS_FAT32 ? 67u : 39u;
    if (disk_read(0, b, s_fs.volbase, 1) == RES_OK) memcpy(&v, &b[at], 4);
    s_volume = v;
}
uint32_t sd_log_volume(void) { return s_volume; }
uint32_t sd_log_files_seq(void) { return s_files_seq; }
#else
static bool files_wanted(void) { return false; }
static void files_fail(const char *why) { (void)why; }
static void files_serve(void) {}
static void hold_step(void) {}
static bool held(uint32_t num) { (void)num; return false; }
static void read_volume(void) {}
#endif

/* ---- the summary --------------------------------------------------------- */

#if APP_UPLOAD
#if !APP_SD_FILES
#error "APP_UPLOAD needs APP_SD_FILES"
#endif
typedef struct {
    bool     used, closing;
    uint32_t num, lba, sectors, nonce;
    uint32_t queued, written; /* blocks                                     */
    uint32_t good;            /* of those written, up to the last MARK      */
} sum_t;
static sum_t s_sums[4];
static log_sum_t s_sum;
static int s_sum_prod = -1;   /* s_sum writes into this one */
static uint64_t s_sum_flush;
static struct {
    int8_t   sum;
    bool     marked;
    uint32_t lba;
    uint8_t  b[BLK] __attribute__((aligned(4)));
} s_sq[SUM_QUEUE];
static uint32_t s_sq_rd, s_sq_n;
/* The stream is lent to the summary: 0 no, else what comes next. */
static enum { SUM_IO_NONE, SUM_IO_OPEN, SUM_IO_WRITE, SUM_IO_CLOSE } s_sum_io;
static uint32_t s_sum_io_n;   /* blocks from s_sq_rd on in this write */

static uint32_t sum_room(void *ctx)
{
    (void)ctx;
    return SUM_QUEUE - s_sq_n;
}
static void sum_out(void *ctx, uint32_t i, const uint8_t *b, bool marked)
{
    (void)ctx;
    sum_t *m = &s_sums[s_sum_prod];
    const uint32_t at = (s_sq_rd + s_sq_n) % SUM_QUEUE;
    s_sq[at].sum = (int8_t)s_sum_prod;
    s_sq[at].marked = marked;
    s_sq[at].lba = m->lba + i;
    memcpy(s_sq[at].b, b, BLK);
    s_sq_n++;
    m->queued++;
}

static void sum_frame(const uint8_t *f, uint32_t n) { log_sum_frame(&s_sum, f, n); }

static void sum_stop(void)
{
    if (s_sum_prod < 0) return;
    log_sum_end(&s_sum);
    s_sums[s_sum_prod].closing = true;
    s_sum_prod = -1;
}

static void sum_start(file_t *f)
{
    sum_stop();
    if (f->sum < 0) return;
    s_sum_prod = f->sum;
    const sum_t *m = &s_sums[s_sum_prod];
    log_sum_begin(&s_sum, m->num, m->nonce, s_part, m->sectors);
    if (!s_started) log_rec_start(&s_sum.sink, time_us_64(), (uint32_t)clock_get_hz(clk_sys));
}
static void sum_config(void)
{
    if (s_sum_prod >= 0 && s_config_fn != NULL) s_config_fn(&s_sum.sink);
}

static void sum_reset(void)
{
    s_sum.on = false;
    s_sum.sink.types = 0;
    s_sum_prod = -1;
    s_sum_io = SUM_IO_NONE;
    s_sq_rd = s_sq_n = 0;
    memset(s_sums, 0, sizeof s_sums);
}

static bool sum_in_use(uint32_t num)
{
    for (unsigned i = 0; i < sizeof s_sums / sizeof s_sums[0]; i++) {
        if (s_sums[i].used && s_sums[i].num == num) return true;
    }
    return false;
}

/* A summary beside the new log f; without one when that fails. */
static void sum_make(file_t *f)
{
    char name[16];
    int i = 0;
    f->sum = -1;
    while (i < (int)(sizeof s_sums / sizeof s_sums[0]) && s_sums[i].used) i++;
    if (i == (int)(sizeof s_sums / sizeof s_sums[0])) return;
    const uint32_t sectors = f->sectors / SUM_SHARE;
    sum_name_of(name, sizeof name, f->num);
    uint64_t t0 = time_us_64();
    FRESULT fr = f_open(&s_fil, name, FA_CREATE_NEW | FA_WRITE);
    if (fr == FR_OK) {
        fr = f_expand(&s_fil, (FSIZE_t)sectors * BLK, 1);
        const uint32_t lba = (uint32_t)(s_fs.database + (LBA_t)s_fs.csize * (s_fil.obj.sclust - 2u));
        const FRESULT fc = f_close(&s_fil);
        if (fr == FR_OK && fc == FR_OK) {
            s_sums[i] = (sum_t){ .used = true, .num = f->num, .lba = lba, .sectors = sectors, .nonce = get_rand_32() };
            f->sum = (int8_t)i;
        } else {
            f_unlink(name);
        }
    }
    fs_time(t0);
    if (f->sum < 0) printf("[sd] no summary %s (error %d)\n", name, (int)fr);
}

/* A closed summary with all of it on the card, or -1. */
static int sum_to_cut(void)
{
    for (int i = 0; i < (int)(sizeof s_sums / sizeof s_sums[0]); i++) {
        if (s_sums[i].used && s_sums[i].closing && s_sums[i].written == s_sums[i].queued) return i;
    }
    return -1;
}

static void sum_tell(const sum_t *m, bool closed)
{
    for (int k = 0; k < SD_LOG_CLIENTS; k++) {
        if (s_cb[k] != NULL && s_cb[k]->sum != NULL) s_cb[k]->sum(m->num, m->nonce, m->lba, m->good, closed);
    }
}

/* Cuts it to its length, or deletes it unused. */
static void sum_cut(int i)
{
    char name[16];
    sum_t *m = &s_sums[i];
    sum_name_of(name, sizeof name, m->num);
    uint64_t t0 = time_us_64();
    if (m->written == 0) {
        f_unlink(name);
    } else if (m->written < m->sectors && f_open(&s_fil, name, FA_WRITE | FA_OPEN_EXISTING) == FR_OK) {
        f_lseek(&s_fil, (FSIZE_t)m->written * BLK);
        f_truncate(&s_fil);
        f_close(&s_fil);
    }
    fs_time(t0);
    m->used = false;
    if (m->written > 0) sum_tell(m, true);
    s_files_seq++;
}

static bool sum_job(void) { return s_sq_n > 0 || (s_st == ST_RUN && sum_to_cut() >= 0); }

/* The log's stream is closed: lends the card to the summary. */
static bool sum_begin_io(uint64_t now)
{
    if (s_sq_n == 0) return false;
    if (sd_spi_stream_open(&s_sd, s_sq[s_sq_rd].lba) != SD_SPI_OK) {
        restart("card refused the write", now, 1000000u);
        return true;
    }
    s_sum_io = SUM_IO_OPEN;
    s_sum_io_n = 0;
    return true;
}

static bool sum_io_step(sd_stream_state_t ss)
{
    if (ss == SD_STREAM_READY && s_sum_io != SUM_IO_CLOSE) {
        /* All that follow each other on the card go in one write. */
        const uint32_t at = (s_sq_rd + s_sum_io_n) % SUM_QUEUE;
        if (s_sum_io_n < s_sq_n && s_sq[at].lba == s_sq[s_sq_rd].lba + s_sum_io_n) {
            sd_spi_stream_write(&s_sd, s_sq[at].b);
            s_sum_io_n++;
            s_sum_io = SUM_IO_WRITE;
        } else {
            sd_spi_stream_close(&s_sd);
            s_sum_io = SUM_IO_CLOSE;
        }
        return true;
    }
    if (ss != SD_STREAM_IDLE) return false;
    /* Closed: on the card. */
    sum_t *m = &s_sums[s_sq[s_sq_rd].sum];
    bool marked = false;
    for (; s_sum_io_n > 0; s_sum_io_n--) {
        m->written++;
        if (s_sq[s_sq_rd].marked) {
            m->good = m->written;
            marked = true;
        }
        s_sq_rd = (s_sq_rd + 1u) % SUM_QUEUE;
        s_sq_n--;
    }
    s_sum_io = SUM_IO_NONE;
    if (marked) sum_tell(m, false);
    return true;
}

static void sum_flush(uint64_t now)
{
    if (now < s_sum_flush) return;
    s_sum_flush = now + SUM_FLUSH_US;
    log_sum_pad(&s_sum);
}
static void sum_init(void)
{
    log_sum_init(&s_sum, sum_room, sum_out, NULL);
    log_rec_add_sink(&s_sum.sink);
}
static void sum_finish(void)
{
    for (int i = 0; i < (int)(sizeof s_sums / sizeof s_sums[0]); i++) {
        if (s_sums[i].used) sum_cut(i);
    }
}
static void sum_delete(uint32_t num)
{
    char name[16];
    sum_name_of(name, sizeof name, num);
    f_unlink(name);
}
#define SUM_BYTES(need) ((need) / SUM_SHARE)
#define SUM_IO() (s_sum_io != SUM_IO_NONE)
#else
static void sum_frame(const uint8_t *f, uint32_t n) { (void)f; (void)n; }
static void sum_start(file_t *f) { (void)f; }
static void sum_config(void) {}
static void sum_reset(void) {}
static void sum_stop(void) {}
static void sum_make(file_t *f) { f->sum = -1; }
static int sum_to_cut(void) { return -1; }
static void sum_cut(int i) { (void)i; }
#if APP_SD_FILES
static bool sum_in_use(uint32_t num) { (void)num; return false; }
#endif
static bool sum_job(void) { return false; }
static bool sum_begin_io(uint64_t now) { (void)now; return false; }
static bool sum_io_step(sd_stream_state_t ss) { (void)ss; return false; }
static void sum_flush(uint64_t now) { (void)now; }
static void sum_init(void) {}
static void sum_finish(void) {}
static void sum_delete(uint32_t num) { (void)num; }
#define SUM_BYTES(need) 0u
#define SUM_IO() false
#endif

/* One step of reserving the next file: make room, or create it. Returns
 * false on a card error. */
static bool prep_step(uint64_t now)
{
    if (s_made != NULL) { /* the log is there: now its summary, then use it */
        file_t *f = s_made;
        s_made = NULL;
        sum_make(f);
        s_job_prep = false;
        s_files_seq++;
        if (s_prod == NULL && s_st == ST_RUN) {
            start_file(f); /* sets s_job_prep for the one after */
            set_types();
        } else {
            s_next = f;
        }
        return true;
    }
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
    if (free_b < need + SUM_BYTES(need) + SPARE_BYTES || s_in_pieces) {
        /* Full: delete the oldest LOG file not in use, one per step. */
        while (s_oldest <= s_newest && (in_use(s_oldest) || held(s_oldest))) s_oldest++;
        if (s_oldest > s_newest) {
            s_last_error = "card full, nothing to delete";
            s_in_pieces = false;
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
            sum_delete(s_oldest);
            s_files_seq++;
            printf("[sd] card full: deleted %s\n", name);
        } else if (fr != FR_NO_FILE && fr != FR_NO_PATH) {
            return false;
        }
        s_oldest++;
        s_in_pieces = false; /* try again */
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
        s_in_pieces = true;
        return true;
    }
    if (fr != FR_OK) return false;
    f->used = true;
    s_newest = f->num;
    if (s_oldest == 0) s_oldest = f->num;
    s_files_made++;
    s_full_until = 0;
    if (s_last_error[0] == 'c' || s_last_error[0] == 'n') s_last_error = "";
    s_made = f;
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
    sum_finish();
    s_files_seq++;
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
    sum_init();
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
    if (c->on && s_st == ST_LOOK) {
        f_mount(NULL, "", 0);
        s_mounted = false;
        s_st = ST_OFF;
    }
    if (c->on && (s_st == ST_OFF || s_st == ST_DRAIN || s_st == ST_FINISH)) {
        if (s_st == ST_OFF) {
            sd_spi_probe_reset(&s_sd);
            s_st = ST_PROBE;
        }
        /* DRAIN / FINISH run to their end, then the poll starts again. */
    } else if (!c->on) {
        if (s_st == ST_RUN) {
            pad_block();
            sum_stop();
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
    if (SUM_IO()) return sum_io_step(ss);
    if (ss == SD_STREAM_READY && s_inflight) {
        s_inflight = false;
        s_rd = (s_rd + BLK) % RING_SIZE;
        s_used -= BLK;
        s_cons->written++;
        s_bytes += BLK;
    }
    if (ss == SD_STREAM_READY) {
        bool file_end = s_cons->written >= s_cons->sectors;
        bool job = s_st == ST_RUN && ((s_job_prep && now >= s_full_until) || files_wanted());
        job = job || sum_job();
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
    if (sum_begin_io(now)) return true;
    if (s_st == ST_RUN && files_wanted()) {
        files_serve();
        return true;
    }
    if (s_job_prep && now >= s_full_until && s_st == ST_RUN) {
        if (!prep_step(now)) restart("card error while making a file", now, RETRY_US);
        return true;
    }
    if (s_st == ST_RUN && sum_to_cut() >= 0) {
        sum_cut(sum_to_cut());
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
    if (!s_hw) {
        files_fail("no card interface");
        return false;
    }
    hold_step();

    switch (s_st) {
    case ST_OFF:
        if (!files_wanted()) return false;
        sd_spi_probe_reset(&s_sd);
        s_st = ST_PROBE;
        return true;
    case ST_WAIT:
        if (s_last_error[0]) files_fail(s_last_error);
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
            files_fail(s_last_error);
            s_st = s_cfg.on ? ST_WAIT : ST_OFF;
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
        read_volume();
        s_files_seq++;
        s_fs_name = s_fs.fs_type == FS_EXFAT ? "exFAT" : s_fs.fs_type == FS_FAT32 ? "FAT32" : "FAT12/16";
        s_st = ST_SCAN;
        return true;
    }
    case ST_SCAN: {
        DIR d;
        FILINFO fi;
        uint32_t lo = UINT32_MAX, hi = 0, num;
        bool sum;
        uint64_t t0 = time_us_64();
        FRESULT fr = f_opendir(&d, "/");
        while (fr == FR_OK && (fr = f_readdir(&d, &fi)) == FR_OK && fi.fname[0] != '\0') {
            if (!(fi.fattrib & AM_DIR) && is_log_name(fi.fname, &num, &sum)) {
                if (!sum && num < lo) lo = num;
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
        if (!s_cfg.on) { /* only looked at (files_wanted()) */
            s_wait_until = now + LOOK_US;
            s_st = ST_LOOK;
            return true;
        }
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
    case ST_LOOK:
        if (files_wanted()) {
            files_serve();
            s_wait_until = now + LOOK_US;
            return true;
        }
        if (now < s_wait_until) return false;
        f_mount(NULL, "", 0);
        s_mounted = false;
        s_st = ST_OFF;
        return true;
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
            sum_flush(now);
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
                                           "logging", "stopping", "stopping", "off" };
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
#if APP_UPLOAD
    if (s_sum_prod >= 0) o->sum_kib = s_sums[s_sum_prod].written / 2u;
    o->sum_dropped = s_sum.dropped;
#endif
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
