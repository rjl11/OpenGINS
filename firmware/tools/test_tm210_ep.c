/* Host test for the EasyProfile codec of the TM210 / TM171
 * (core/drivers/tm210/tm210_ep.c), with the byte vectors of
 * pi/flow/tests/test_tm171.cpp. Exits 0 when all checks pass. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "tm210_ep.h"

static int s_fail;

#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

static size_t from_hex(const char *h, uint8_t *out)
{
    size_t n = 0;
    while (*h) {
        if (*h == ' ') { h++; continue; }
        unsigned v;
        sscanf(h, "%2x", &v);
        out[n++] = (uint8_t)v;
        h += 2;
    }
    return n;
}

/* The Setting our TM171 sent as delivered (2026-11-16 and 2026-11-21). */
static const char *k_factory = "3fa8180000008004c4095e010a000a0001001900";

int main(void)
{
    CHECK(tm210_ep_crc16((const uint8_t *)"123456789", 9) == 0x4B37);

    uint8_t f[32], want[64], pkt[64];
    size_t fn = from_hex(k_factory, f);
    size_t wn = from_hex("aa55181508a00f3fa8180000008004c4095e010a000a0001001900395c", want);
    size_t pn = tm210_ep_encode(pkt, TM210_EP_CMD_SETTING, TM210_EP_ID_HOST, 125, f, (uint8_t)fn);
    CHECK(pn == wn && memcmp(pkt, want, wn) == 0);

    uint8_t req[16], rwant[16];
    const uint8_t rp[4] = { TM210_EP_CMD_SETTING, 0, 0, 0 };
    size_t rn = tm210_ep_encode(req, TM210_EP_CMD_REQUEST, TM210_EP_ID_HOST, TM210_EP_ID_BROADCAST, rp, 4);
    CHECK(rn == from_hex("aa55080c08000015000000e0a9", rwant) && memcmp(req, rwant, rn) == 0);

    /* Noise, a corrupted copy, then the good packet. */
    uint8_t stream[3 + 2 * 64];
    size_t sn = 0;
    stream[sn++] = 0x00; stream[sn++] = 0xAA; stream[sn++] = 0x13;
    memcpy(stream + sn, pkt, pn); stream[sn + 10] ^= 0x01; sn += pn;
    memcpy(stream + sn, pkt, pn); sn += pn;
    tm210_ep_rx_t r = { 0 };
    int packets = 0, crc_errors = 0;
    for (size_t i = 0; i < sn; i++) {
        int e = tm210_ep_feed(&r, stream[i]);
        if (e == TM210_EP_PACKET) {
            packets++;
            uint8_t cmd; uint16_t from; const uint8_t *pl; uint32_t plen;
            tm210_ep_header(r.pkt, &cmd, &from, &pl, &plen);
            CHECK(cmd == TM210_EP_CMD_SETTING && from == TM210_EP_ID_HOST);
            CHECK(plen == fn && memcmp(pl, f, fn) == 0);
        } else if (e == TM210_EP_CRC_ERROR) {
            crc_errors++;
        }
    }
    CHECK(packets == 1 && crc_errors == 1);

    /* Status object. */
    uint8_t st[16];
    from_hex("c01f5539 cdccb441 2203 0500", st);
    float temp; uint16_t rate; uint8_t qos;
    tm210_ep_decode_status(st, &temp, &rate, &qos);
    CHECK(fabsf(temp - 22.6f) < 1e-5f && rate == 802 && qos == 5);

    /* Raw: the sensor's own frame (FLU), timestamp first. */
    uint8_t raw[TM210_EP_RAW_LEN] = { 0 };
    const float g[3] = { 0.1f, 0.2f, 0.3f };
    memcpy(&raw[4], g, sizeof g);
    raw[0] = 0x10;
    tm210_ep_raw_t w;
    tm210_ep_decode_raw(raw, &w);
    CHECK(w.ts_us == 0x10 && w.gyr[0] == 0.1f && w.gyr[1] == 0.2f && w.gyr[2] == 0.3f);

    if (s_fail == 0) printf("ok: tm210_ep\n");
    return s_fail != 0;
}
