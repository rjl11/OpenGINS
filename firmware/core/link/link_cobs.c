#include "link_cobs.h"

size_t link_cobs_encode(const uint8_t *src, size_t len, uint8_t *dst)
{
    size_t out = 1;      /* dst[0] is the first block's code byte */
    size_t code_at = 0;
    uint8_t code = 1;
    for (size_t i = 0; i < len; i++) {
        if (src[i] == 0) {
            dst[code_at] = code;
            code_at = out++;
            code = 1;
        } else {
            dst[out++] = src[i];
            if (++code == 0xFFu) {
                dst[code_at] = code;
                code_at = out++;
                code = 1;
            }
        }
    }
    dst[code_at] = code;
    return out;
}

void link_cobs_dec_init(link_cobs_dec_t *d, uint8_t *buf, size_t cap)
{
    d->buf = buf;
    d->cap = cap;
    d->len = 0;
    d->code = 0;
    d->left = 0;
    d->err = false;
}

int link_cobs_dec_byte(link_cobs_dec_t *d, uint8_t b)
{
    if (b == 0) {
        int r;
        if (d->code == 0) {
            r = 0;                       /* empty frame: nothing between zeros */
        } else if (d->err || d->left != 0) {
            r = -1;
        } else {
            r = 1;
        }
        d->code = 0;
        d->left = 0;
        d->err = false;
        if (r != 1) {
            d->len = 0;
        }
        return r;
    }
    if (d->code == 0) {                  /* first byte of a frame */
        d->len = 0;
    }
    if (d->left == 0) {                  /* a new block's code byte */
        if (d->code != 0 && d->code != 0xFFu) {
            if (d->len < d->cap) {
                d->buf[d->len++] = 0;    /* the zero the last block stood for */
            } else {
                d->err = true;
            }
        }
        d->code = b;
        d->left = (uint8_t)(b - 1u);
        return 0;
    }
    if (d->len < d->cap) {
        d->buf[d->len++] = b;
    } else {
        d->err = true;
    }
    d->left--;
    return 0;
}

static uint32_t s_crc_table[256];
static bool s_crc_ready;

static void crc_table_init(void)
{
    for (uint32_t i = 0; i < 256u; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) {
            c = (c & 1u) ? (c >> 1) ^ 0xEDB88320u : c >> 1;
        }
        s_crc_table[i] = c;
    }
    s_crc_ready = true;
}

uint32_t link_crc32(const uint8_t *p, size_t len)
{
    if (!s_crc_ready) {
        crc_table_init();
    }
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        c = s_crc_table[(c ^ p[i]) & 0xFFu] ^ (c >> 8);
    }
    return c ^ 0xFFFFFFFFu;
}
