/* Blobs larger than one link message (page documents up to 7 KB, POST
 * bodies) as numbered pieces on a reliable stream
 * (plans/coprocessor-split.md, "Frames and messages"). Each piece is
 *   u8 id, u8 reserved, u16 total length, u16 offset, then the bytes.
 * The stream is reliable and in order, so a receiver only checks that the
 * offsets follow on; a piece that doesn't (after a peer restart) starts
 * over at the next offset 0. Platform-free C11, host test in
 * firmware/tools/test_link.c.
 */
#ifndef LINK_BLOB_H
#define LINK_BLOB_H

#include <stdbool.h>
#include <stdint.h>

#include "link.h"

#define LINK_BLOB_HDR    6u
#define LINK_BLOB_PIECE  (LINK_MSG_MAX - LINK_BLOB_HDR)

typedef struct {
    const uint8_t *data;   /* the caller's; unchanged until done          */
    uint16_t len, off;
    uint8_t  id, type, stream;
    bool     active;
} link_blob_tx_t;

typedef struct {
    uint8_t *buf;
    uint16_t cap;
    uint16_t total, got;
    uint8_t  id;
    bool     active;
    uint32_t errors;       /* pieces out of order or too long            */
} link_blob_rx_t;

/* Starts sending len bytes (at most 65535) as message type on stream. */
void link_blob_tx_start(link_blob_tx_t *t, uint8_t type, uint8_t stream, uint8_t id,
                        const void *data, uint16_t len);

/* Sends the pieces the link takes now. Returns true when the whole blob is
 * queued (and t is free again). */
bool link_blob_tx_poll(link_blob_tx_t *t, link_t *l);

/* Drops a blob being sent: the next one starts at offset 0, so the
 * receiver discards the part it has. */
void link_blob_tx_cancel(link_blob_tx_t *t);

void link_blob_rx_init(link_blob_rx_t *r, uint8_t *buf, uint16_t cap);

/* The id of a piece, or -1 if it is too short. */
int link_blob_piece_id(const uint8_t *msg, uint16_t len);

/* Takes one piece. Returns 1 when the blob is complete (r->buf, r->total),
 * 0 while it isn't, -1 for a piece that doesn't fit (dropped). */
int link_blob_rx_piece(link_blob_rx_t *r, const uint8_t *msg, uint16_t len);

#endif
