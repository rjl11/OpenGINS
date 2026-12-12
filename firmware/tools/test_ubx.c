/*
 * Host test for core/drivers/ublox_f9p/ubx.c (UBX framing, NAV-PVT /
 * NAV-HPPOSLLH decoding, CFG-VALSET / VALGET, the target configuration).
 * Positions are made up.
 *
 *   gcc -O2 -Wall -Wextra -I firmware/core/drivers/ublox_f9p firmware/tools/test_ubx.c firmware/core/drivers/ublox_f9p/ubx.c -lm -o temp/test_ubx && temp/test_ubx
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "ubx.h"

static int s_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)
#define NEAR(a, b, tol) (fabs((double)(a) - (double)(b)) <= (tol))

static void w16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void w32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }

static void make_pvt(uint8_t *p)
{
    memset(p, 0, UBX_NAV_PVT_LEN);
    w32(p + 0, 500418000u);          /* 2026-12-04 19:00:18 GPS = 19:00:00 UTC */
    w16(p + 4, 2026);
    p[6] = 12; p[7] = 4; p[8] = 19; p[9] = 0; p[10] = 0;
    p[11] = 0x07;                    /* date, time, fully resolved */
    w32(p + 16, 0);
    p[20] = UBX_FIX_3D;
    p[21] = 0x01 | 0x02 | (UBX_CARR_FIXED << 6);
    p[23] = 25;
    w32(p + 24, (uint32_t)(int32_t)97654321);    /* lon 9.7654321 */
    w32(p + 28, (uint32_t)(int32_t)-451234567);  /* lat -45.1234567 */
    w32(p + 32, 100123);             /* height 100.123 m */
    w32(p + 36, 70456);              /* hMSL 70.456 m */
    w32(p + 40, 14);                 /* hAcc 14 mm */
    w32(p + 44, 10);
    w32(p + 48, 1000);               /* velN 1 m/s */
    w32(p + 52, (uint32_t)-500);
    w32(p + 56, 20);
    w32(p + 60, 1118);
    w32(p + 64, 33300000);           /* headMot 333 deg */
    w32(p + 68, 50);
    w32(p + 72, 150000);
    w16(p + 76, 123);                /* pDOP 1.23 */
    w16(p + 78, 3u << 1);            /* lastCorrectionAge 2..5 s */
}

static void make_hp(uint8_t *p, uint32_t itow)
{
    memset(p, 0, UBX_NAV_HPPOSLLH_LEN);
    w32(p + 4, itow);
    w32(p + 8, (uint32_t)(int32_t)97654321);
    w32(p + 12, (uint32_t)(int32_t)-451234567);
    w32(p + 16, 100123);
    w32(p + 20, 70456);
    p[24] = 5;                        /* lon + 5e-9 */
    p[25] = (uint8_t)(int8_t)-3;      /* lat - 3e-9 */
    p[26] = 7;                        /* height + 0.7 mm */
    p[27] = (uint8_t)(int8_t)-2;      /* hMSL - 0.2 mm */
    w32(p + 28, 141);                 /* hAcc 14.1 mm */
    w32(p + 32, 100);
}

int main(void)
{
    uint8_t f[UBX_FRAME_MAX];

    /* MON-VER poll, as AOGConfigOMatic sends it. */
    const uint8_t monver_poll[] = { 0xB5, 0x62, 0x0A, 0x04, 0x00, 0x00, 0x0E, 0x34 };
    CHECK(ubx_build(f, sizeof f, UBX_CLS_MON, UBX_MON_VER, NULL, 0) == 8);
    CHECK(memcmp(f, monver_poll, 8) == 0);

    /* NAV-PVT decode. */
    uint8_t pvt[UBX_NAV_PVT_LEN];
    make_pvt(pvt);
    ubx_nav_t n;
    CHECK(!ubx_decode_nav_pvt(pvt, UBX_NAV_PVT_LEN - 1, &n));
    CHECK(ubx_decode_nav_pvt(pvt, sizeof pvt, &n));
    CHECK(n.itow_ms == 500418000u && n.fix_type == UBX_FIX_3D && n.gnss_fix_ok && n.diff_soln);
    CHECK(n.carr_soln == UBX_CARR_FIXED && n.num_sv == 25 && !n.have_hp && !n.invalid_llh);
    CHECK(NEAR(n.lon_deg, 9.7654321, 1e-12) && NEAR(n.lat_deg, -45.1234567, 1e-12));
    CHECK(NEAR(n.height_m, 100.123, 1e-9) && NEAR(n.hmsl_m, 70.456, 1e-9));
    CHECK(NEAR(n.h_acc_m, 0.014, 1e-6) && NEAR(n.v_acc_m, 0.010, 1e-6));
    CHECK(NEAR(n.vel_n_mps, 1.0, 1e-6) && NEAR(n.vel_e_mps, -0.5, 1e-6) && NEAR(n.vel_d_mps, 0.02, 1e-6));
    CHECK(NEAR(n.head_mot_deg, 333.0, 1e-4) && NEAR(n.s_acc_mps, 0.05, 1e-6) && NEAR(n.pdop, 1.23, 1e-5));
    CHECK(n.corr_age_code == 3 && ubx_corr_age_s(3) == 5.0f && ubx_corr_age_s(0) == 0.0f &&
          ubx_corr_age_s(15) == 120.0f);
    /* GPS week 2447, 18 leap seconds. */
    CHECK(n.week_valid && n.week == 2447 && n.leap_s == 18);
    /* Not fully resolved: no week. */
    pvt[11] = 0x03;
    ubx_decode_nav_pvt(pvt, sizeof pvt, &n);
    CHECK(!n.week_valid);
    /* Just after a week rollover in GPS time, still Saturday in UTC. */
    make_pvt(pvt);
    w32(pvt + 0, 5000);               /* GPS Sun 00:00:05 */
    pvt[7] = 5; pvt[8] = 23; pvt[9] = 59; pvt[10] = 47;  /* UTC Sat 2026-12-05 23:59:47 */
    ubx_decode_nav_pvt(pvt, sizeof pvt, &n);
    CHECK(n.week_valid && n.week == 2448 && n.leap_s == 18);

    /* HPPOSLLH merge, only for the same epoch. */
    make_pvt(pvt);
    ubx_decode_nav_pvt(pvt, sizeof pvt, &n);
    uint8_t hp[UBX_NAV_HPPOSLLH_LEN];
    make_hp(hp, 500418100u);
    CHECK(!ubx_merge_hpposllh(hp, sizeof hp, &n) && !n.have_hp);
    make_hp(hp, 500418000u);
    hp[3] = 1;                        /* invalidLlh */
    CHECK(!ubx_merge_hpposllh(hp, sizeof hp, &n));
    hp[3] = 0;
    CHECK(ubx_merge_hpposllh(hp, sizeof hp, &n) && n.have_hp);
    CHECK(NEAR(n.lon_deg, 9.765432105, 1e-12) && NEAR(n.lat_deg, -45.123456703, 1e-12));
    CHECK(NEAR(n.height_m, 100.1237, 1e-9) && NEAR(n.hmsl_m, 70.4558, 1e-9));
    CHECK(NEAR(n.h_acc_m, 0.0141, 1e-6) && NEAR(n.v_acc_m, 0.0100, 1e-6));

    /* Receive: junk, a UBX frame, an NMEA line, a frame with a bad checksum,
     * a frame again. */
    ubx_rx_t rx;
    ubx_rx_init(&rx);
    uint8_t stream[600];
    size_t sn = 0;
    const uint8_t junk[] = { 0x00, 0xB5, 0x00, 0xB5, 0xB5, 0x62 };
    memcpy(stream, junk, 4);          /* a lone B5, then B5 B5 ... */
    sn = 4;
    make_pvt(pvt);
    size_t fl = ubx_build(&stream[sn], sizeof stream - sn, UBX_CLS_NAV, UBX_NAV_PVT, pvt, sizeof pvt);
    CHECK(fl == 100);
    sn += fl;
    const char *nmea = "$GNGSA,A,3,01,02,,,,,,,,,,,1.0,0.7,0.8,1*00\r\n";
    memcpy(&stream[sn], nmea, strlen(nmea));
    sn += strlen(nmea);
    fl = ubx_build(&stream[sn], sizeof stream - sn, UBX_CLS_NAV, UBX_NAV_HPPOSLLH, hp, sizeof hp);
    stream[sn + 10] ^= 0x40;          /* corrupt */
    sn += fl;
    fl = ubx_build(&stream[sn], sizeof stream - sn, UBX_CLS_NAV, UBX_NAV_HPPOSLLH, hp, sizeof hp);
    sn += fl;
    int frames = 0, lines = 0;
    for (size_t i = 0; i < sn; i++) {
        ubx_rx_kind_t k = ubx_rx_feed(&rx, stream[i]);
        if (k == UBX_RX_FRAME) {
            frames++;
            if (frames == 1) CHECK(ubx_cls(&rx) == UBX_CLS_NAV && ubx_id(&rx) == UBX_NAV_PVT && ubx_plen(&rx) == 92);
            if (frames == 2) CHECK(ubx_id(&rx) == UBX_NAV_HPPOSLLH && memcmp(ubx_payload(&rx), hp, sizeof hp) == 0);
        } else if (k == UBX_RX_LINE) {
            lines++;
            CHECK(strncmp((const char *)rx.buf, "$GNGSA,A,3", 10) == 0 && rx.len == strlen(nmea) - 2);
        }
    }
    CHECK(frames == 2 && lines == 1 && rx.ck_errors == 1);

    /* MON-VER decode. */
    uint8_t mv[40 + 4 * 30];
    memset(mv, 0, sizeof mv);
    strcpy((char *)mv, "EXT CORE 1.00 (f10c36)");
    strcpy((char *)mv + 30, "00190000");
    strcpy((char *)mv + 40, "ROM BASE 0x118B2060");
    strcpy((char *)mv + 70, "FWVER=HPG 1.13");
    strcpy((char *)mv + 100, "PROTVER=27.12");
    strcpy((char *)mv + 130, "MOD=ZED-F9P");
    char fw[25], mod[27];
    CHECK(ubx_decode_mon_ver(mv, sizeof mv, fw, sizeof fw, mod, sizeof mod));
    CHECK(strcmp(fw, "HPG 1.13") == 0 && strcmp(mod, "ZED-F9P") == 0);
    CHECK(ubx_decode_mon_ver(mv, 40, fw, sizeof fw, mod, sizeof mod) && fw[0] == 0 && mod[0] == 0);

    /* MON-SYS: tempValue I1 at 18, cpuLoad at 2, msgVer 1. */
    {
        uint8_t ms[UBX_MON_SYS_LEN] = { 0 };
        ms[0] = 1;
        ms[2] = 78;
        ms[18] = (uint8_t)(int8_t)-5;
        float t = 0.0f;
        uint8_t cpu = 0;
        CHECK(ubx_decode_mon_sys(ms, sizeof ms, &t, &cpu) && t == -5.0f && cpu == 78);
        ms[18] = 47;
        CHECK(ubx_decode_mon_sys(ms, sizeof ms, &t, &cpu) && t == 47.0f);
        CHECK(!ubx_decode_mon_sys(ms, sizeof ms - 1, &t, &cpu));
        ms[0] = 2;
        CHECK(!ubx_decode_mon_sys(ms, sizeof ms, &t, &cpu));
    }

    /* Key sizes. */
    CHECK(ubx_key_size(0x10730001) == 1 && ubx_key_size(0x20110021) == 1 &&
          ubx_key_size(0x30210001) == 2 && ubx_key_size(0x40520001) == 4 &&
          ubx_key_size(0x50000000) == 8 && ubx_key_size(0x00000000) == 0);

    /* CFG-VALSET: header, layers, then key / value pairs of their size. */
    const ubx_cfg_item_t it[3] = { { 0x40520001, 460800 }, { 0x10730004, 1 }, { 0x30210001, 100 } };
    size_t vl = ubx_build_valset(f, sizeof f, 0x07, it, 3);
    CHECK(vl == 8u + 4u + (4u + 4u) + (4u + 1u) + (4u + 2u));
    const uint8_t vs_head[] = { 0xB5, 0x62, 0x06, 0x8A, 23, 0, 0x00, 0x07, 0, 0,
                                0x01, 0x00, 0x52, 0x40, 0x00, 0x08, 0x07, 0x00,
                                0x04, 0x00, 0x73, 0x10, 0x01,
                                0x01, 0x00, 0x21, 0x30, 100, 0 };
    CHECK(memcmp(f, vs_head, sizeof vs_head) == 0);
    ubx_rx_init(&rx);
    int ok = 0;
    for (size_t i = 0; i < vl; i++) ok += ubx_rx_feed(&rx, f[i]) == UBX_RX_FRAME;
    CHECK(ok == 1);
    CHECK(ubx_build_valset(f, 20, 0x07, it, 3) == 0);

    /* CFG-VALGET poll. */
    CHECK(ubx_build_valget(f, sizeof f, UBX_LAYER_GET_RAM, it, 3) == 8u + 4u + 12u);
    CHECK(f[2] == 0x06 && f[3] == 0x8B && f[6] == 0 && f[7] == 0 && f[10] == 0x01 && f[13] == 0x40);

    /* CFG-VALGET reply compare: item 0 equal, item 1 differs, item 2 missing,
     * plus a key that isn't asked for. */
    uint8_t rp[4 + 8 + 5 + 5];
    uint8_t *q = rp;
    q[0] = 1; q[1] = 0; q[2] = 0; q[3] = 0; q += 4;
    w32(q, 0x40520001); w32(q + 4, 460800); q += 8;
    w32(q, 0x10730004); q[4] = 0; q += 5;
    w32(q, 0x10740001); q[4] = 1; q += 5;
    uint64_t seen = 0, bad = 0;
    CHECK(ubx_valget_compare(rp, sizeof rp, it, 3, &seen, &bad));
    CHECK(seen == 0x3 && bad == 0x2);
    seen = bad = 0;
    CHECK(!ubx_valget_compare(rp, sizeof rp - 1, it, 3, &seen, &bad));

    /* The target list: 68 keys, the baud rate first, all of size 1, 2 or 4,
     * no key twice, the dynamic model filled in. */
    ubx_cfg_item_t t[UBX_TARGET_COUNT];
    ubx_target_init(t, UBX_DYN_PEDESTRIAN);
    CHECK(t[0].key == UBX_KEY_UART1_BAUDRATE && t[0].value == 460800);
    int dyn = 0;
    for (unsigned i = 0; i < UBX_TARGET_COUNT; i++) {
        unsigned s = ubx_key_size(t[i].key);
        CHECK(s == 1 || s == 2 || s == 4);
        for (unsigned j = i + 1; j < UBX_TARGET_COUNT; j++) CHECK(t[i].key != t[j].key);
        if (t[i].key == UBX_KEY_NAVSPG_DYNMODEL) dyn += t[i].value == UBX_DYN_PEDESTRIAN;
    }
    CHECK(dyn == 1);
    /* The largest VALSET the driver sends (items 1..63) fits its 600-byte buffer. */
    CHECK(ubx_build_valset(f, 600, 0x07, &t[1], 63) != 0);
    CHECK(ubx_build_valset(f, sizeof f, 0x07, t, 65) == 0);

    printf(s_fail ? "test_ubx: %d failure(s)\n" : "test_ubx: all passed\n", s_fail);
    return s_fail != 0;
}
