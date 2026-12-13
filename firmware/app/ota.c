#include "ota.h"

#include <stdio.h>
#include <string.h>

#include "boot/picobin.h"
#include "boot/picoboot_constants.h" /* REBOOT2_FLAG_* */
#include "boot/uf2.h"
#include "hardware/flash.h"
#include "hardware/structs/watchdog.h"
#include "hardware/sync.h"
#include "pico/bootrom.h"
#include "pico/flash.h"
#include "pico/time.h"

#if !APP_NET_COPROC /* no httpd on the main unit of the split */
#include "lwip/apps/httpd.h"
#endif

#include "web/web.h"

/* The bootrom's TBYB watchdog is 16.7 s from the jump into the image; the buy
 * waits until the main loop has run this long, so a new image that doesn't
 * get that far (stuck in init, faulting) falls back to the previous one. */
#define BUY_AFTER_US        4000000u
#define REBOOT_DELAY_US     1000000u   /* lets the reply leave first */
#define FLASH_TIMEOUT_MS    500u       /* to lock core 1 out, not the erase */
#define UF2_BLOCK           512u
#define UF2_PAYLOAD         256u
/* Body bytes buffered between httpd and the flash writes: at most one TCP
 * window (TCP_WND, about 5.8 KB in lwipopts.h) beyond the bytes handed back
 * with httpd_post_data_recved(), plus the request's first segment. On the
 * main unit of the split the link's credit is the FIFO's free room, so it
 * never overfills, and 4 KB (8 UF2 blocks, one poll's worth) is enough. */
#if APP_NET_COPROC
#define FIFO_BYTES          4096u
#else
#define FIFO_BYTES          12288u
#endif
#define BLOCKS_PER_POLL     8u

typedef enum {
    OTA_IDLE,
    OTA_RX,       /* receiving and writing */
    OTA_DRAIN,    /* failed: the rest of the body is read and dropped */
    OTA_DONE,     /* written; reboot at s_reboot_at */
} ota_state_t;

/* ---- boot ---------------------------------------------------------------- */

static int s_part = -1;            /* running partition, -1 without a table */
static int s_other = -1;           /* the update's target */
static uint32_t s_part_off, s_part_size;   /* the running one, flash offsets */
static uint32_t s_other_off, s_other_size;
static bool s_buy_pending;
static char s_last[96];            /* how the last update went, for the status */

/* One 4 KB buffer: the bootrom's workarea at boot and for the buy, then the
 * sector being assembled during a transfer (never both at once). */
static uint8_t __attribute__((aligned(4))) s_sec[FLASH_SECTOR_SIZE];

/* ---- transfer (lwIP context writes, main loop reads) ---------------------- */

static volatile ota_state_t s_state = OTA_IDLE;
static void *volatile s_conn;
static uint32_t s_len;             /* Content-Length */
static volatile uint32_t s_rx;     /* body bytes httpd gave us */
static volatile uint32_t s_head;   /* FIFO write index (lwIP context) */
static volatile uint32_t s_tail;   /* FIFO read index (main loop) */
static volatile bool s_overflow;
static uint8_t s_fifo[FIFO_BYTES];
static uint32_t s_acked;           /* handed back to httpd (window) */
static volatile bool s_final;      /* the last recved: the next finished is the end */
static char s_err[128];
static char s_why[128];               /* why a new update would be refused */
static ota_ack_fn s_ack_fn;           /* another transport's window (ota.h) */
static bool (*s_buy_gate)(void);

/* Main-loop side of the transfer. */
static uint32_t s_blocks, s_nblocks;  /* main-family UF2 blocks seen / total */
static int32_t s_sec_idx = -1;        /* sector in s_sec, offset / 4 KB in the partition */
static uint32_t s_next_sec;           /* first sector not yet written */
static uint32_t s_written;            /* bytes of image written */
static uint64_t s_reboot_at;
static uint64_t s_t0;

static inline void barrier(void) { __asm volatile("dmb" ::: "memory"); }

/* ---- partitions ----------------------------------------------------------- */

static bool part_location(int p, uint32_t *off, uint32_t *size)
{
    uint32_t buf[3];
    int rc = rom_get_partition_table_info(buf, 3, PT_INFO_PARTITION_LOCATION_AND_FLAGS |
                                                     PT_INFO_SINGLE_PARTITION | ((uint32_t)p << 24));
    if (rc < 0) {
        /* Not loaded (after a RAM or watchdog-vector boot): load it. */
        rom_load_partition_table(s_sec, sizeof s_sec, false);
        rc = rom_get_partition_table_info(buf, 3, PT_INFO_PARTITION_LOCATION_AND_FLAGS |
                                                     PT_INFO_SINGLE_PARTITION | ((uint32_t)p << 24));
    }
    if (rc != 3 || !(buf[0] & PT_INFO_PARTITION_LOCATION_AND_FLAGS)) {
        return false;
    }
    uint32_t first = (buf[1] & PICOBIN_PARTITION_LOCATION_FIRST_SECTOR_BITS) >>
                     PICOBIN_PARTITION_LOCATION_FIRST_SECTOR_LSB;
    uint32_t last = (buf[1] & PICOBIN_PARTITION_LOCATION_LAST_SECTOR_BITS) >>
                    PICOBIN_PARTITION_LOCATION_LAST_SECTOR_LSB;
    if (last < first) {
        return false;
    }
    *off = first * FLASH_SECTOR_SIZE;
    *size = (last + 1u - first) * FLASH_SECTOR_SIZE;
    return true;
}

static const uint8_t *flash_raw(uint32_t off)
{
    /* Untranslated: the running partition is mapped at XIP_BASE, the rest of
     * the flash isn't reachable there. */
    return (const uint8_t *)(XIP_NOCACHE_NOALLOC_NOTRANSLATE_BASE + off);
}

static bool sector_blank(uint32_t off)
{
    const uint32_t *w = (const uint32_t *)flash_raw(off);
    for (uint32_t i = 0; i < 16u; i++) { /* the start of a block loop is enough */
        if (w[i] != 0xFFFFFFFFu) {
            return false;
        }
    }
    return true;
}

void ota_init(void)
{
    boot_info_t bi;
    memset(&bi, 0, sizeof bi);
    if (!rom_get_boot_info(&bi)) {
        snprintf(s_why, sizeof s_why, "no boot info from the bootrom");
        return;
    }
    s_part = bi.partition;
    s_buy_pending = (bi.tbyb_and_update_info & BOOT_TBYB_AND_UPDATE_FLAG_BUY_PENDING) != 0;

    if (s_part < 0 || !part_location(s_part, &s_part_off, &s_part_size)) {
        s_part = -1;
        snprintf(s_why, sizeof s_why, "no partition table: install it once over USB (BUILDING.md, \"Flash\")");
        printf("[ota] not booted from a partition: no network update until the partition table is installed\n");
        return;
    }
    /* Our table (firmware/link/partition_table.json): A = 0, B = 1. */
    if (rom_get_b_partition(0) == 1 && (s_part == 0 || s_part == 1)) {
        s_other = 1 - s_part;
    }
    if (s_other < 0 || !part_location(s_other, &s_other_off, &s_other_size)) {
        s_other = -1;
        snprintf(s_why, sizeof s_why, "partition table without an A/B pair at 0 and 1");
        printf("[ota] %s\n", s_why);
        return;
    }

    int boot_type = rom_get_last_boot_type();
    if (boot_type == BOOT_TYPE_FLASH_UPDATE) {
        uint32_t base = bi.reboot_params[0];
        if (base == XIP_BASE + s_part_off) {
            snprintf(s_last, sizeof s_last, "updated into partition %c", 'A' + s_part);
        } else if (base == XIP_BASE + s_other_off) {
            /* The bootrom didn't launch the new image (bad hash, wrong
             * architecture, ...) and booted this one instead. */
            snprintf(s_last, sizeof s_last, "update in partition %c rejected by the bootrom; previous image kept",
                     'A' + s_other);
        }
    }
    printf("[ota] running from partition %c (0x%06lx, %lu KB)%s; updates go to %c%s%s\n", 'A' + s_part,
           (unsigned long)s_part_off, (unsigned long)(s_part_size / 1024u),
           s_buy_pending ? ", on trial until bought" : "", 'A' + s_other, s_last[0] ? ": " : "", s_last);
}

/* ---- the buy ---------------------------------------------------------------- */

static void erase_job(void *param)
{
    flash_range_erase(*(const uint32_t *)param, FLASH_SECTOR_SIZE);
}

static void buy(void)
{
    s_buy_pending = false;
    int rc = rom_explicit_buy(s_sec, sizeof s_sec); /* runs under flash_safe_execute() */
    if (rc != 0) {
        printf("[ota] explicit_buy failed (%d): the previous image boots next time\n", rc);
        snprintf(s_why, sizeof s_why, "this image could not be bought (%d); reboot first", rc);
        return;
    }
    /* The bootrom's TBYB watchdog is not used otherwise (reset_reason.c). */
    hw_clear_bits(&watchdog_hw->ctrl, WATCHDOG_CTRL_ENABLE_BITS);
    if (s_other < 0) {
        /* A TBYB image on a flash without the partition table (copied to the
         * BOOTSEL drive): bought, so it boots again, but no update. */
        printf("[ota] image bought (no partition table)\n");
        return;
    }
    /* Sever the previous image, as the bootrom does for a downgrade, so the
     * choice at the next boot never depends on the two images' versions. */
    if (!sector_blank(s_other_off)) {
        uint32_t off = s_other_off;
        flash_safe_execute(erase_job, &off, FLASH_TIMEOUT_MS);
    }
    printf("[ota] partition %c bought; the previous image in %c is erased\n", 'A' + s_part, 'A' + s_other);
}

/* ---- image checks ----------------------------------------------------------- */

/* The image's first sector holds the start of its block loop: an IMAGE_DEF
 * for an Arm executable on the RP2350, flagged TBYB (so it falls back if it
 * fails, and so a build without network update, or for another layout,
 * can't be installed by mistake). */
static bool first_sector_ok(const uint8_t *sec)
{
    const uint32_t *w = (const uint32_t *)sec;
    for (uint32_t i = 0; i + 1u < FLASH_SECTOR_SIZE / 4u; i++) {
        if (w[i] != PICOBIN_BLOCK_MARKER_START) {
            continue;
        }
        uint32_t item = w[i + 1u];
        if ((item & 0xFFu) != PICOBIN_BLOCK_ITEM_1BS_IMAGE_TYPE) {
            continue;
        }
        uint32_t flags = item >> 16;
        bool exe = (flags & PICOBIN_IMAGE_TYPE_IMAGE_TYPE_BITS) == PICOBIN_IMAGE_TYPE_IMAGE_TYPE_EXE;
        bool arm = ((flags & PICOBIN_IMAGE_TYPE_EXE_CPU_BITS) >> PICOBIN_IMAGE_TYPE_EXE_CPU_LSB) ==
                   PICOBIN_IMAGE_TYPE_EXE_CPU_ARM;
        bool rp2350 = ((flags & PICOBIN_IMAGE_TYPE_EXE_CHIP_BITS) >> PICOBIN_IMAGE_TYPE_EXE_CHIP_LSB) ==
                      PICOBIN_IMAGE_TYPE_EXE_CHIP_RP2350;
        bool tbyb = (flags & PICOBIN_IMAGE_TYPE_EXE_TBYB_BITS) != 0;
        return exe && arm && rp2350 && tbyb;
    }
    return false;
}

/* ---- flash writes ------------------------------------------------------------ */

typedef struct {
    uint32_t off;
    const uint8_t *data; /* NULL: erase only */
} sector_job_t;

static void sector_job(void *param)
{
    const sector_job_t *j = param;
    flash_range_erase(j->off, FLASH_SECTOR_SIZE);
    if (j->data != NULL) {
        flash_range_program(j->off, j->data, FLASH_SECTOR_SIZE);
    }
}

static void fail(const char *why)
{
    if (s_state == OTA_RX) {
        snprintf(s_err, sizeof s_err, "%s", why);
        printf("[ota] update failed: %s\n", why);
        s_state = OTA_DRAIN;
    }
}

static bool write_sector(uint32_t idx, const uint8_t *data)
{
    sector_job_t j = { s_other_off + idx * FLASH_SECTOR_SIZE, data };
    int rc = flash_safe_execute(sector_job, &j, FLASH_TIMEOUT_MS);
    if (rc != PICO_OK) {
        fail("flash write not possible (core 1 lockout)");
        return false;
    }
    const uint8_t *got = flash_raw(j.off);
    bool ok = true;
    if (data != NULL) {
        ok = memcmp(got, data, FLASH_SECTOR_SIZE) == 0;
    } else {
        for (uint32_t i = 0; i < FLASH_SECTOR_SIZE && ok; i++) {
            ok = got[i] == 0xFFu;
        }
    }
    if (!ok) {
        fail("flash verify failed");
    }
    return ok;
}

/* Writes the sector in s_sec (and erases any skipped before it). */
static bool flush_sector(void)
{
    if (s_sec_idx < 0) {
        return true;
    }
    uint32_t idx = (uint32_t)s_sec_idx;
    if (idx == 0 && !first_sector_ok(s_sec)) {
        fail("not an OpenGINS network-update image (needs a TBYB Arm image: build with OTA=on)");
        return false;
    }
    while (s_next_sec < idx) {
        if (!write_sector(s_next_sec++, NULL)) {
            return false;
        }
    }
    if (!write_sector(idx, s_sec)) {
        return false;
    }
    s_next_sec = idx + 1u;
    s_written += FLASH_SECTOR_SIZE;
    s_sec_idx = -1;
    return true;
}

/* One UF2 block from the FIFO. Returns false once the transfer has failed. */
static bool take_block(const struct uf2_block *b)
{
    if (b->magic_start0 != UF2_MAGIC_START0 || b->magic_start1 != UF2_MAGIC_START1 ||
        b->magic_end != UF2_MAGIC_END) {
        fail("not a UF2 file");
        return false;
    }
    if (!(b->flags & UF2_FLAG_FAMILY_ID_PRESENT) || (b->flags & UF2_FLAG_NOT_MAIN_FLASH)) {
        return true; /* not for the flash */
    }
    if (b->file_size == ABSOLUTE_FAMILY_ID) {
        return true; /* picotool's RP2350-E10 workaround block */
    }
    if (b->file_size != RP2350_ARM_S_FAMILY_ID) {
        fail("UF2 for another chip or for RISC-V");
        return false;
    }
    if (s_nblocks == 0) {
        s_nblocks = b->num_blocks;
    }
    uint32_t a = b->target_addr - XIP_BASE;
    if (b->num_blocks != s_nblocks || b->block_no != s_blocks || b->payload_size != UF2_PAYLOAD ||
        b->target_addr < XIP_BASE || (a & (UF2_PAYLOAD - 1u)) != 0 || a + UF2_PAYLOAD > s_other_size) {
        fail(a + UF2_PAYLOAD > s_other_size ? "image larger than the partition" : "UF2 blocks out of order");
        return false;
    }
    int32_t idx = (int32_t)(a / FLASH_SECTOR_SIZE);
    if (idx != s_sec_idx) {
        if (s_sec_idx >= 0 && idx < s_sec_idx) {
            fail("UF2 blocks out of order");
            return false;
        }
        if (!flush_sector()) {
            return false;
        }
        if ((uint32_t)idx < s_next_sec) {
            fail("UF2 blocks out of order");
            return false;
        }
        memset(s_sec, 0xFF, sizeof s_sec);
        s_sec_idx = idx;
    }
    memcpy(s_sec + (a % FLASH_SECTOR_SIZE), b->data, UF2_PAYLOAD);
    s_blocks++;
    return true;
}

static void finish_image(void)
{
    if (s_state != OTA_RX) {
        return;
    }
    if (!flush_sector()) {
        return;
    }
    if (s_nblocks == 0 || s_blocks != s_nblocks) {
        fail("UF2 incomplete");
        return;
    }
    s_state = OTA_DONE;
    printf("[ota] %lu KB written to partition %c in %.1f s; rebooting into it\n",
           (unsigned long)(s_written / 1024u), 'A' + s_other, (double)(time_us_64() - s_t0) / 1e6);
}

/* ---- httpd window (under the lwIP lock) ------------------------------------- */

#if !APP_NET_COPROC
typedef struct {
    void *conn;
    uint32_t n;
} recved_t;

static void recved_locked(void *arg)
{
    recved_t *r = arg;
    if (s_conn != r->conn) {
        return; /* closed meanwhile */
    }
    while (r->n > 0) {
        u16_t k = r->n > 0xFFFFu ? 0xFFFFu : (u16_t)r->n;
        r->n -= k;
        if (r->n == 0 && s_acked + k == s_len) {
            s_final = true; /* httpd_post_finished() follows from inside */
        }
        s_acked += k;
        httpd_post_data_recved(r->conn, k);
    }
}

#endif

static void ack(uint32_t n)
{
    if (n == 0 || s_conn == NULL) {
        return;
    }
    if (s_ack_fn) {
        s_acked += n;
        bool final = s_acked == s_len;
        if (final) {
            s_final = true;
        }
        s_ack_fn(s_conn, n, final);
        return;
    }
#if !APP_NET_COPROC
    recved_t r = { s_conn, n };
    web_locked(recved_locked, &r);
#endif
}

void ota_set_ack(ota_ack_fn fn) { s_ack_fn = fn; }

void ota_set_buy_gate(bool (*ok)(void)) { s_buy_gate = ok; }

const char *ota_error(void) { return s_err; }

uint32_t ota_rx_room(void)
{
    if (s_conn == NULL) {
        return 0;
    }
    if (s_state == OTA_DRAIN) {
        return FIFO_BYTES;
    }
    return s_state == OTA_RX ? FIFO_BYTES - (s_head - s_tail) : 0u;
}

/* ---- main loop ----------------------------------------------------------------- */

bool ota_poll(uint64_t now)
{
    if (s_buy_pending && now >= BUY_AFTER_US && (s_buy_gate == NULL || s_buy_gate())) {
        buy();
        return true;
    }
    if (s_state == OTA_DONE && s_conn == NULL && s_reboot_at == 0) {
        s_reboot_at = now + REBOOT_DELAY_US;
    }
    if (s_reboot_at != 0 && now >= s_reboot_at) {
        rom_reboot(REBOOT2_FLAG_REBOOT_TYPE_FLASH_UPDATE | REBOOT2_FLAG_NO_RETURN_ON_SUCCESS, 100,
                   XIP_BASE + s_other_off, 0);
        for (;;) {
            tight_loop_contents();
        }
    }
    if (s_conn == NULL || (s_state != OTA_RX && s_state != OTA_DRAIN)) {
        return false;
    }

    uint32_t head = s_head;
    barrier();
    uint32_t avail = head - s_tail;
    uint32_t used = 0;
    if (s_overflow) {
        fail("receive buffer overflow");
    }
    if (s_state == OTA_RX) {
        for (uint32_t k = 0; k < BLOCKS_PER_POLL && avail - used >= UF2_BLOCK; k++) {
            struct uf2_block b;
            uint32_t at = (s_tail + used) % FIFO_BYTES;
            uint32_t first = FIFO_BYTES - at < UF2_BLOCK ? FIFO_BYTES - at : UF2_BLOCK;
            memcpy(&b, s_fifo + at, first);
            memcpy((uint8_t *)&b + first, s_fifo, UF2_BLOCK - first);
            used += UF2_BLOCK;
            int32_t before = s_sec_idx;
            if (!take_block(&b)) {
                break;
            }
            if (before >= 0 && s_sec_idx != before) {
                break; /* one sector write per pass */
            }
        }
    }
    if (s_state == OTA_DRAIN) {
        used = avail; /* drop it */
    }
    barrier();
    s_tail += used;

    /* The whole body is in: write the last sector before the final window
     * update, so the reply (from httpd_post_finished(), inside it) is the
     * result. */
    uint32_t rx = s_rx;
    if (rx == s_len && s_head == s_tail) {
        finish_image();
    }
    /* Bytes httpd gave us minus those still waiting in the FIFO. */
    uint32_t done = rx - (s_head - s_tail);
    if (s_state == OTA_DRAIN || s_state == OTA_DONE) {
        done = rx;
    }
    if (done > s_acked) { /* lwIP may have added bytes between the reads */
        ack(done - s_acked);
    }
    return used > 0;
}

/* ---- lwIP context ---------------------------------------------------------------- */

static bool refuse(const char *why)
{
    printf("[ota] update refused: %s\n", why);
    snprintf(s_err, sizeof s_err, "%s", why);
    return false;
}

bool ota_post_begin(void *connection, int content_len)
{
    if (s_conn != NULL || s_state == OTA_DONE) {
        return refuse("an update is already in progress");
    }
    if (s_why[0]) {
        return refuse(s_why);
    }
    if (s_buy_pending) {
        return refuse("this image is still on trial; wait a few seconds");
    }
    web_info_t wi;
    web_get_info(&wi);
    if (wi.state == WEB_WIFI_AP) { /* as config_web.c's actions */
        return refuse("refused over the open access point: use the station network");
    }
    if (content_len <= 0 || content_len % (int)UF2_BLOCK != 0 ||
        (uint32_t)content_len / UF2_BLOCK * UF2_PAYLOAD > s_other_size + 2u * UF2_PAYLOAD) {
        return refuse("not a UF2 file of a size that fits the partition");
    }
    s_conn = connection;
    s_len = (uint32_t)content_len;
    s_rx = 0;
    s_head = s_tail = 0;
    s_overflow = false;
    s_acked = 0;
    s_final = false;
    s_err[0] = '\0';
    s_blocks = s_nblocks = 0;
    s_sec_idx = -1;
    s_next_sec = 0;
    s_written = 0;
    s_t0 = time_us_64();
    s_state = OTA_RX;
    printf("[ota] receiving %lu bytes into partition %c\n", (unsigned long)s_len, 'A' + s_other);
    return true;
}

void ota_post_data(void *connection, const void *data, size_t len)
{
    if (connection != s_conn) {
        return;
    }
    s_rx += (uint32_t)len;
    if (s_state != OTA_RX) {
        return; /* dropped; ota_poll() acks it */
    }
    uint32_t head = s_head;
    if (FIFO_BYTES - (head - s_tail) < len) {
        s_overflow = true;
        return;
    }
    const uint8_t *p = data;
    for (size_t i = 0; i < len; i++) {
        s_fifo[(head + i) % FIFO_BYTES] = p[i];
    }
    barrier();
    s_head = head + (uint32_t)len;
}

bool ota_post_finished(void *connection, char *out, size_t cap, size_t *out_len)
{
    if (connection == NULL || connection != s_conn) {
        return false;
    }
    s_conn = NULL;
    if (!s_final) {
        /* Closed before the whole body was in. */
        if (s_state == OTA_RX || s_state == OTA_DRAIN) {
            if (s_state == OTA_RX) {
                snprintf(s_err, sizeof s_err, "connection closed after %lu of %lu bytes",
                         (unsigned long)s_rx, (unsigned long)s_len);
                printf("[ota] %s\n", s_err);
            }
            s_state = OTA_IDLE;
        }
    }
    int n;
    if (s_state == OTA_DONE) {
        n = snprintf(out, cap, "{\"ok\":true,\"written_kb\":%lu,\"partition\":\"%c\",\"rebooting\":true}",
                     (unsigned long)(s_written / 1024u), 'A' + s_other);
    } else {
        n = snprintf(out, cap, "{\"ok\":false,\"error\":\"%s\"}", s_err[0] ? s_err : "update failed");
        s_state = OTA_IDLE;
    }
    *out_len = n < 0 ? 0 : ((size_t)n < cap ? (size_t)n : cap - 1u);
    return true;
}

/* ---- status ------------------------------------------------------------------------ */

bool ota_busy(void) { return s_state == OTA_RX || s_state == OTA_DONE; }

void ota_json(jw_t *w)
{
    static const char *const k_state[] = { "idle", "receiving", "failed", "rebooting" };
    char p[2] = { s_part >= 0 ? (char)('A' + s_part) : '-', '\0' };
    jw_obj(w, "ota");
    jw_str(w, "partition", p);
    jw_bool(w, "trial", s_buy_pending);
    jw_bool(w, "ready", s_other >= 0 && !s_buy_pending && s_state == OTA_IDLE && s_why[0] == '\0');
    if (s_why[0]) {
        jw_str(w, "why", s_why);
    }
    jw_str(w, "state", k_state[s_state]);
    if (s_state == OTA_RX) {
        jw_int(w, "rx", s_rx);
        jw_int(w, "len", s_len);
        jw_int(w, "written_kb", s_written / 1024u);
    }
    if (s_err[0]) {
        jw_str(w, "error", s_err);
    }
    if (s_last[0]) {
        jw_str(w, "last", s_last);
    }
    jw_end(w, '}');
}
