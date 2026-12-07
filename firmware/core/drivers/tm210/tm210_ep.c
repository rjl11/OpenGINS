/* EasyProfile codec (tm210_ep.h). Moved out of tm210.c. */
#include "tm210_ep.h"

#include <string.h>

static uint16_t rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

static uint32_t rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void wr_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }

static void wr_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static float rd_f32(const uint8_t *p)
{
    float f;
    memcpy(&f, p, sizeof f);
    return f;
}

uint16_t tm210_ep_crc16(const uint8_t *p, size_t n)
{
    uint16_t c = 0xFFFF;
    while (n--) {
        c ^= *p++;
        for (int i = 0; i < 8; i++) {
            c = (c & 1u) ? (uint16_t)((c >> 1) ^ 0xA001u) : (uint16_t)(c >> 1);
        }
    }
    return c;
}

int tm210_ep_feed(tm210_ep_rx_t *r, uint8_t c)
{
    if (r->len == 0) {
        if (c == TM210_EP_SYNC0) {
            r->pkt[0] = c;
            r->len = 1;
        }
        return TM210_EP_NONE;
    }
    if (r->len == 1) {
        if (c == TM210_EP_SYNC1) {
            r->pkt[1] = c;
            r->len = 2;
        } else if (c != TM210_EP_SYNC0) {
            r->len = 0;
        }
        return TM210_EP_NONE;
    }
    if (r->len == 2) {
        if (c < 4 || (uint32_t)c + 5u > sizeof r->pkt) {
            r->len = 0;
            return TM210_EP_NONE;
        }
        r->pkt[2] = c;
        r->len = 3;
        r->need = (uint32_t)c + 5u;
        return TM210_EP_NONE;
    }
    r->pkt[r->len++] = c;
    if (r->len < r->need) {
        return TM210_EP_NONE;
    }
    r->len = 0;
    if (tm210_ep_crc16(&r->pkt[2], r->need - 4u) != rd_u16(&r->pkt[r->need - 2u])) {
        return TM210_EP_CRC_ERROR;
    }
    return TM210_EP_PACKET;
}

size_t tm210_ep_encode(uint8_t *b, uint8_t cmd, uint16_t from_id, uint16_t to_id,
                       const uint8_t *payload, uint8_t plen)
{
    b[0] = TM210_EP_SYNC0;
    b[1] = TM210_EP_SYNC1;
    b[2] = (uint8_t)(4 + plen);
    wr_u32(&b[3], (uint32_t)cmd | ((uint32_t)from_id << 10) | ((uint32_t)to_id << 21));
    memcpy(&b[7], payload, plen);
    wr_u16(&b[7 + plen], tm210_ep_crc16(&b[2], 5u + plen));
    return 9u + plen;
}

void tm210_ep_header(const uint8_t *pkt, uint8_t *cmd, uint16_t *from_id,
                     const uint8_t **payload, uint32_t *plen)
{
    uint32_t header = rd_u32(&pkt[3]);
    *cmd = (uint8_t)(header & 0x7Fu); /* the 3 bits above CMD are ignored */
    *from_id = (uint16_t)((header >> 10) & 0x7FFu);
    *payload = &pkt[7];
    *plen = pkt[2] - 4u;
}

void tm210_ep_decode_raw(const uint8_t *p, tm210_ep_raw_t *w)
{
    w->ts_us = rd_u32(p);
    for (int i = 0; i < 3; i++) {
        w->gyr[i] = rd_f32(p + 4 + 4 * i);
        w->acc[i] = rd_f32(p + 16 + 4 * i);
        w->mag[i] = rd_f32(p + 28 + 4 * i);
    }
}

void tm210_ep_decode_status(const uint8_t *p, float *temp_c, uint16_t *rate_hz, uint8_t *qos)
{
    *temp_c = rd_f32(p + 4);
    *rate_hz = rd_u16(p + 8);
    *qos = (uint8_t)(rd_u16(p + 10) & 7u);
}
