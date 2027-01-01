/* Host test for core/log_end.c: files cut off at any point, with an older
 * log's data behind the end, whole ones, and files never written. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "log_end.h"
#include "log_rec.h"

static int s_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

#define BLOCKS 32768u /* 16 MiB */
static uint8_t *s_file;
static uint32_t s_reads, s_fail_from = UINT32_MAX;

static bool rd(void *ctx, uint32_t first, uint8_t *buf, uint32_t n)
{
    (void)ctx;
    CHECK(first + n <= BLOCKS);
    s_reads += n;
    if (first >= s_fail_from) return false;
    memcpy(buf, s_file + first * 512u, n * 512u);
    return true;
}

/* A log of `blocks` blocks: FILE, then data with a MARK every `every`. */
static void write_log(uint32_t num, uint32_t nonce, uint32_t blocks, uint32_t every)
{
    uint8_t pl[255] = { 0 }, fr[LOG_FRAME_MAX];
    for (uint32_t i = 0; i < blocks * 512u; i++) s_file[i] = (uint8_t)rand();
    memcpy(&pl[0], &nonce, 4);
    memcpy(&pl[4], &num, 4);
    memcpy(s_file, fr, log_rec_frame(fr, LOG_FILE, pl, 16));
    for (uint32_t b = every; b <= blocks; b += every) {
        const uint32_t n = log_rec_frame(fr, LOG_MARK, pl, 8u + b % 200u);
        memcpy(&s_file[b * 512u - n], fr, n);
    }
}

int main(void)
{
    static uint8_t buf[128 * 512];
    uint32_t used, nonce;
    log_rec_init();
    s_file = malloc(BLOCKS * 512u);
    write_log(6, 0x11111111u, BLOCKS, 100);

    /* Whole: two blocks read. */
    s_reads = 0;
    write_log(6, 0x11111111u, BLOCKS, 128);
    CHECK(log_end_find(rd, NULL, 6, BLOCKS, buf, 128, &used, &nonce) == LOG_END_OK && used == BLOCKS);
    CHECK(nonce == 0x11111111u && s_reads == 2);

    /* Cut off anywhere, the older log behind it. */
    for (int i = 0; i < 300; i++) {
        const uint32_t every = 1u + (uint32_t)rand() % 400u;
        const uint32_t want = every * (1u + (uint32_t)rand() % (i % 2 ? 4u : (BLOCKS - 1u) / every));
        if (i % 25 == 0) write_log(6, 0x11111111u, BLOCKS, 128);
        write_log(7, 0x22220000u + (uint32_t)i, want, every);
        s_reads = 0;
        CHECK(log_end_find(rd, NULL, 7, BLOCKS, buf, i % 3 ? 128 : 7, &used, &nonce) == LOG_END_OK);
        CHECK(used == want);
        CHECK(s_reads < 9u * LOG_END_WINDOW);
    }
    /* Reserved, not written: an old log's FILE record has another number. */
    CHECK(log_end_find(rd, NULL, 8, BLOCKS, buf, 128, &used, &nonce) == LOG_END_EMPTY && used == 0);
    memset(s_file, 0, 512);
    CHECK(log_end_find(rd, NULL, 0, BLOCKS, buf, 128, &used, &nonce) == LOG_END_EMPTY);
    CHECK(log_end_find(rd, NULL, 7, 0, buf, 128, &used, &nonce) == LOG_END_EMPTY);
    write_log(7, 5, 3000, 100);
    s_fail_from = 2000;
    CHECK(log_end_find(rd, NULL, 7, BLOCKS, buf, 128, &used, &nonce) == LOG_END_READ);
    if (s_fail == 0) printf("ok: log_end\n");
    free(s_file);
    return s_fail != 0;
}
