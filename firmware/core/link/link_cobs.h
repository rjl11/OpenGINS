/* COBS framing and the CRC-32 of the main unit <-> coprocessor link
 * (plans/coprocessor-split.md, "Frames and messages").
 *
 * A frame on the wire is COBS(frame bytes) followed by one zero byte, so the
 * receiver finds the next frame after any error. The decoder works one byte
 * at a time, so the encoded bytes are never buffered.
 *
 * Platform-free C11: shared by the Pico main unit, the Pico 2 W
 * coprocessor and the host test (firmware/tools/test_link.c).
 */
#ifndef LINK_COBS_H
#define LINK_COBS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Encoded size of n bytes, not counting the zero delimiter. */
#define LINK_COBS_MAX(n) ((n) + (n) / 254u + 1u)

/* Encodes len bytes into dst (LINK_COBS_MAX(len) bytes of room), without the
 * delimiter. Returns the encoded length. */
size_t link_cobs_encode(const uint8_t *src, size_t len, uint8_t *dst);

/* Streaming decoder into the caller's buffer. */
typedef struct {
    uint8_t *buf;
    size_t   cap;
    size_t   len;   /* decoded bytes so far                                */
    uint8_t  code;  /* the current block's code byte                       */
    uint8_t  left;  /* data bytes left in the current block                */
    bool     err;   /* overflow: the frame is discarded at the delimiter   */
} link_cobs_dec_t;

void link_cobs_dec_init(link_cobs_dec_t *d, uint8_t *buf, size_t cap);

/* Feeds one byte. Returns 1 when a frame ended with this byte (d->len bytes
 * in d->buf), -1 when a frame ended malformed (truncated block or overflow),
 * 0 otherwise; an empty frame (two zeros in a row) returns 0. The caller
 * reads the frame before the next call, which starts a new one. */
int link_cobs_dec_byte(link_cobs_dec_t *d, uint8_t b);

/* CRC-32 (IEEE 802.3, reflected, as zlib, the RP2350's DMA sniffer in its
 * reflected mode, with ~0 in and out). */
uint32_t link_crc32(const uint8_t *p, size_t len);

#endif
