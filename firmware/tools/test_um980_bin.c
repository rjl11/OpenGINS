/* Host test for the UM98x binary framing, CRC-32 and decoders
 * (core/drivers/um980/um980_bin.c). Exits 0 when all checks pass. */
#include <stdio.h>
#include <string.h>

#include "um980_bin.h"

static int s_fail;

#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

static void wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void wr32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static void wrf(uint8_t *p, float v) { memcpy(p, &v, 4); }
static void wrd(uint8_t *p, double v) { memcpy(p, &v, 8); }

/* A BESTNAVB frame: header, 120-byte body, CRC. Returns its length. */
static size_t make_bestnav(uint8_t *f)
{
    memset(f, 0, 24 + 120 + 4);
    f[0] = 0xAA; f[1] = 0x44; f[2] = 0xB5;
    wr16(f + 4, UM980_MSG_BESTNAV);
    wr16(f + 6, 120);
    wr16(f + 10, 2345);
    wr32(f + 12, 123456700u);
    f[21] = 18;
    uint8_t *p = f + 24;
    wr32(p + 0, UM980_SOL_COMPUTED);
    wr32(p + 4, UM980_TYPE_NARROW_INT);
    wrd(p + 8, 59.123456789);
    wrd(p + 16, 18.987654321);
    wrd(p + 24, 42.5);
    wrf(p + 32, 23.25f);
    wrf(p + 40, 0.011f);
    wrf(p + 44, 0.012f);
    wrf(p + 48, 0.025f);
    wrf(p + 56, 1.5f);
    p[64] = 40; p[65] = 32;
    wr32(p + 72, UM980_SOL_COMPUTED);
    wr32(p + 76, UM980_TYPE_NARROW_INT);
    wrd(p + 88, 1.25);
    wrd(p + 96, 87.5);
    wrd(p + 104, -0.05);
    wrf(p + 112, 0.03f);
    wrf(p + 116, 0.02f);
    wr32(f + 144, um980_bin_crc32(f, 144));
    return 148;
}

static int feed_all(um980_bin_rx_t *r, const uint8_t *b, size_t n, int *last)
{
    int frames = 0;
    for (size_t i = 0; i < n; i++) {
        int e = um980_bin_feed(r, b[i]);
        if (e != UM980_BIN_NONE) { *last = e; if (e == UM980_BIN_FRAME) frames++; }
    }
    return frames;
}

int main(void)
{
    /* Reflected 0xEDB88320 with start value 0 and no final inversion (not
     * the zlib CRC-32, whose check value is 0xCBF43926). */
    CHECK(um980_bin_crc32((const uint8_t *)"123456789", 9) == 0x2DFD2D88u);

    uint8_t f[160];
    size_t n = make_bestnav(f);
    um980_bin_rx_t r;
    um980_bin_rx_reset(&r);
    int last = UM980_BIN_NONE;
    CHECK(feed_all(&r, f, n, &last) == 1 && last == UM980_BIN_FRAME);
    CHECK(um980_bin_msg_id(r.buf) == UM980_MSG_BESTNAV);
    CHECK(um980_bin_msg_len(r.buf) == 120);

    um980_nav_t nav;
    um980_bin_decode_bestnav(r.buf, &nav);
    CHECK(nav.week == 2345 && nav.tow_ms == 123456700u && nav.leap_s == 18);
    CHECK(nav.lat_deg == 59.123456789 && nav.lon_deg == 18.987654321 && nav.hgt_msl_m == 42.5);
    CHECK(nav.undulation_m == 23.25f);
    CHECK(nav.sd_lat_m == 0.011f && nav.sd_lon_m == 0.012f && nav.sd_hgt_m == 0.025f);
    CHECK(nav.n_used == 32 && nav.track_deg == 87.5 && nav.sd_hor_speed_mps == 0.02f);
    CHECK(nav.pos_usable && nav.vel_usable);

    /* One body byte changed: CRC error, no frame. */
    f[24 + 10] ^= 0x01;
    last = UM980_BIN_NONE;
    CHECK(feed_all(&r, f, n, &last) == 0 && last == UM980_BIN_CRC_ERROR);

    /* An ASCII line between frames. */
    const char *line = "$GPGSA,A,3,01,02*00\r\n";
    last = UM980_BIN_NONE;
    feed_all(&r, (const uint8_t *)line, strlen(line), &last);
    CHECK(last == UM980_BIN_LINE && strcmp((const char *)r.buf, "$GPGSA,A,3,01,02*00") == 0);

    /* HWSTATUS: the manual's example values (66807 -> 66.807 °C). */
    {
        uint8_t h[UM980_BIN_HEADER_LEN + 40];
        memset(h, 0, sizeof h);
        uint8_t *b = h + UM980_BIN_HEADER_LEN;
        wr32(b, 66807u);
        wrf(b + 4, 0.914f);
        wrf(b + 8, 1.025f);
        wrf(b + 12, 1.805f);
        float t = -99.0f, v[3];
        CHECK(um980_bin_decode_hwstatus(h, &t, v));
        CHECK(t > 66.806f && t < 66.808f);
        CHECK(v[0] == 0.914f && v[1] == 1.025f && v[2] == 1.805f);
        wr32(b, (uint32_t)-12500); /* -12.5 °C */
        CHECK(um980_bin_decode_hwstatus(h, &t, v) && t == -12.5f);
        wr32(b, 200000u);          /* out of range: not a temperature */
        t = 7.0f;
        CHECK(!um980_bin_decode_hwstatus(h, &t, v) && t == 7.0f);
    }

    if (s_fail == 0) printf("ok: um980_bin\n");
    return s_fail != 0;
}
