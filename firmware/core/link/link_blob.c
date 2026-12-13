#include "link_blob.h"

#include <string.h>

void link_blob_tx_start(link_blob_tx_t *t, uint8_t type, uint8_t stream, uint8_t id,
                        const void *data, uint16_t len)
{
    t->data = data;
    t->len = len;
    t->off = 0;
    t->id = id;
    t->type = type;
    t->stream = stream;
    t->active = true;
}

void link_blob_tx_cancel(link_blob_tx_t *t) { t->active = false; }

bool link_blob_tx_poll(link_blob_tx_t *t, link_t *l)
{
    while (t->active) {
        uint16_t n = (uint16_t)(t->len - t->off);
        if (n > LINK_BLOB_PIECE) {
            n = LINK_BLOB_PIECE;
        }
        uint8_t msg[LINK_MSG_MAX];
        msg[0] = t->id;
        msg[1] = 0;
        msg[2] = (uint8_t)t->len;
        msg[3] = (uint8_t)(t->len >> 8);
        msg[4] = (uint8_t)t->off;
        msg[5] = (uint8_t)(t->off >> 8);
        memcpy(msg + LINK_BLOB_HDR, t->data + t->off, n);
        if (!link_send(l, t->stream, t->type, msg, (uint16_t)(LINK_BLOB_HDR + n))) {
            return false;
        }
        t->off = (uint16_t)(t->off + n);
        if (t->off >= t->len) {
            t->active = false;
        }
    }
    return true;
}

void link_blob_rx_init(link_blob_rx_t *r, uint8_t *buf, uint16_t cap)
{
    memset(r, 0, sizeof *r);
    r->buf = buf;
    r->cap = cap;
}

int link_blob_piece_id(const uint8_t *msg, uint16_t len)
{
    return len >= LINK_BLOB_HDR ? msg[0] : -1;
}

int link_blob_rx_piece(link_blob_rx_t *r, const uint8_t *msg, uint16_t len)
{
    if (len < LINK_BLOB_HDR) {
        r->errors++;
        return -1;
    }
    uint16_t total = (uint16_t)(msg[2] | (msg[3] << 8));
    uint16_t off = (uint16_t)(msg[4] | (msg[5] << 8));
    uint16_t n = (uint16_t)(len - LINK_BLOB_HDR);
    if (off == 0) {
        r->active = true;
        r->id = msg[0];
        r->total = total;
        r->got = 0;
    }
    if (!r->active || off != r->got || total != r->total || msg[0] != r->id ||
        (uint32_t)off + n > total || total > r->cap) {
        r->active = false;
        r->errors++;
        return -1;
    }
    memcpy(r->buf + off, msg + LINK_BLOB_HDR, n);
    r->got = (uint16_t)(r->got + n);
    if (r->got == r->total) {
        r->active = false;
        return 1;
    }
    return 0;
}
