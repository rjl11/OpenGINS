/*
 * UBX framing, message decoding and the target configuration (ubx.h).
 */
#include "ubx.h"

#include <math.h>
#include <string.h>

#define MODE_IDLE   0
#define MODE_UBX    1
#define MODE_TEXT   2

static uint16_t rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

static uint32_t rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int32_t rd_i32(const uint8_t *p) { return (int32_t)rd_u32(p); }

static void wr_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void wr_u32(uint8_t *p, uint32_t v)
{
    for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i));
}

/* 8-bit Fletcher over class, id, length and payload. */
static void checksum(const uint8_t *p, size_t n, uint8_t *a, uint8_t *b)
{
    uint8_t ca = 0, cb = 0;
    for (size_t i = 0; i < n; i++) {
        ca = (uint8_t)(ca + p[i]);
        cb = (uint8_t)(cb + ca);
    }
    *a = ca;
    *b = cb;
}

/* ---- Receive ----------------------------------------------------------- */

void ubx_rx_init(ubx_rx_t *r)
{
    memset(r, 0, sizeof *r);
}

ubx_rx_kind_t ubx_rx_feed(ubx_rx_t *r, uint8_t c)
{
    for (;;) {
        switch (r->mode) {
        case MODE_IDLE:
            if (c == UBX_SYNC1) {
                r->mode = MODE_UBX;
            } else if (c == '$') {
                r->mode = MODE_TEXT;
            } else {
                return UBX_RX_NONE;
            }
            r->buf[0] = c;
            r->len = 1;
            r->need = 0;
            return UBX_RX_NONE;

        case MODE_UBX:
            if (r->len == 1 && c != UBX_SYNC2) {
                r->mode = MODE_IDLE; /* not a frame: look at c again */
                continue;
            }
            r->buf[r->len++] = c;
            if (r->len == 6) {
                r->need = UBX_OVERHEAD + rd_u16(&r->buf[4]);
                if (r->need > UBX_FRAME_MAX) {
                    r->ck_errors++;
                    r->mode = MODE_IDLE;
                }
                return UBX_RX_NONE;
            }
            if (r->need != 0 && r->len == r->need) {
                uint8_t a, b;
                r->mode = MODE_IDLE;
                checksum(&r->buf[2], r->need - 4u, &a, &b);
                if (a == r->buf[r->need - 2u] && b == r->buf[r->need - 1u]) {
                    r->frames++;
                    return UBX_RX_FRAME;
                }
                r->ck_errors++;
            }
            return UBX_RX_NONE;

        case MODE_TEXT:
        default:
            if (c == '\n') {
                r->buf[r->len] = '\0';
                r->mode = MODE_IDLE;
                r->lines++;
                return UBX_RX_LINE;
            }
            if (c == '\r') {
                return UBX_RX_NONE;
            }
            if (c < 0x20 || c > 0x7E) {
                r->mode = MODE_IDLE; /* not text: look at c again */
                continue;
            }
            if (r->len >= 120u) {   /* NMEA lines are at most 82 characters */
                r->mode = MODE_IDLE;
                return UBX_RX_NONE;
            }
            r->buf[r->len++] = c;
            return UBX_RX_NONE;
        }
    }
}

/* ---- Decoding ---------------------------------------------------------- */

static bool is_leap(unsigned y) { return (y % 4u == 0 && y % 100u != 0) || y % 400u == 0; }

/* Days from 1980-01-06 (the GPS epoch) to y-m-d. */
static long days_since_gps_epoch(unsigned y, unsigned m, unsigned d)
{
    static const unsigned short cum[12] = { 0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334 };
    long days = 0;
    for (unsigned yy = 1980; yy < y; yy++) days += is_leap(yy) ? 366 : 365;
    days += cum[m - 1u] + (m > 2 && is_leap(y) ? 1 : 0) + (long)d - 1;
    return days - 5;
}

static void gps_week(ubx_nav_t *n)
{
    n->week_valid = false;
    if (!n->date_valid || !n->time_valid || !n->fully_resolved || n->year < 1980 ||
        n->month < 1 || n->month > 12 || n->day < 1 || n->day > 31) {
        return;
    }
    long long utc_ms = (long long)days_since_gps_epoch(n->year, n->month, n->day) * 86400000LL +
                       ((long long)n->hour * 3600 + n->min * 60 + n->sec) * 1000LL +
                       (long long)llround(n->nano_ns / 1e6);
    /* GPS time = UTC + leap seconds, and GPS time - iTOW is a whole number of
     * weeks; leap seconds are far less than half a week. */
    long long d = utc_ms - (long long)n->itow_ms;
    long long wk = (d + 302400000LL) / 604800000LL;
    if (d + 302400000LL < 0 || wk > 65535) {
        return;
    }
    long long leap_ms = wk * 604800000LL + n->itow_ms - utc_ms;
    long long leap = (leap_ms + (leap_ms >= 0 ? 500 : -500)) / 1000;
    if (leap < 0 || leap > 60) {
        return;
    }
    n->week = (uint16_t)wk;
    n->leap_s = (int8_t)leap;
    n->week_valid = true;
}

bool ubx_decode_nav_pvt(const uint8_t *p, size_t len, ubx_nav_t *n)
{
    if (len < UBX_NAV_PVT_LEN) {
        return false;
    }
    memset(n, 0, sizeof *n);
    n->itow_ms = rd_u32(p + 0);
    n->year = rd_u16(p + 4);
    n->month = p[6];
    n->day = p[7];
    n->hour = p[8];
    n->min = p[9];
    n->sec = p[10];
    n->date_valid = (p[11] & 0x01u) != 0;
    n->time_valid = (p[11] & 0x02u) != 0;
    n->fully_resolved = (p[11] & 0x04u) != 0;
    n->nano_ns = rd_i32(p + 16);
    n->fix_type = p[20];
    n->gnss_fix_ok = (p[21] & 0x01u) != 0;
    n->diff_soln = (p[21] & 0x02u) != 0;
    n->carr_soln = (uint8_t)(p[21] >> 6);
    n->num_sv = p[23];
    n->lon_deg = rd_i32(p + 24) * 1e-7;
    n->lat_deg = rd_i32(p + 28) * 1e-7;
    n->height_m = rd_i32(p + 32) * 1e-3;
    n->hmsl_m = rd_i32(p + 36) * 1e-3;
    n->h_acc_m = (float)(rd_u32(p + 40) * 1e-3);
    n->v_acc_m = (float)(rd_u32(p + 44) * 1e-3);
    n->vel_n_mps = (float)(rd_i32(p + 48) * 1e-3);
    n->vel_e_mps = (float)(rd_i32(p + 52) * 1e-3);
    n->vel_d_mps = (float)(rd_i32(p + 56) * 1e-3);
    n->gspeed_mps = (float)(rd_i32(p + 60) * 1e-3);
    n->head_mot_deg = (float)(rd_i32(p + 64) * 1e-5);
    n->s_acc_mps = (float)(rd_u32(p + 68) * 1e-3);
    n->head_acc_deg = (float)(rd_u32(p + 72) * 1e-5);
    n->pdop = (float)(rd_u16(p + 76) * 0.01);
    uint16_t f3 = rd_u16(p + 78);
    n->invalid_llh = (f3 & 0x01u) != 0;
    n->corr_age_code = (uint8_t)((f3 >> 1) & 0x0Fu);
    gps_week(n);
    return true;
}

bool ubx_merge_hpposllh(const uint8_t *p, size_t len, ubx_nav_t *n)
{
    if (len < UBX_NAV_HPPOSLLH_LEN || rd_u32(p + 4) != n->itow_ms || (p[3] & 0x01u) != 0) {
        return false;
    }
    n->lon_deg = rd_i32(p + 8) * 1e-7 + (int8_t)p[24] * 1e-9;
    n->lat_deg = rd_i32(p + 12) * 1e-7 + (int8_t)p[25] * 1e-9;
    n->height_m = rd_i32(p + 16) * 1e-3 + (int8_t)p[26] * 1e-4;
    n->hmsl_m = rd_i32(p + 20) * 1e-3 + (int8_t)p[27] * 1e-4;
    n->h_acc_m = (float)(rd_u32(p + 28) * 1e-4);
    n->v_acc_m = (float)(rd_u32(p + 32) * 1e-4);
    n->have_hp = true;
    return true;
}

float ubx_corr_age_s(uint8_t code)
{
    static const float k_upper[12] = { 0, 1, 2, 5, 10, 15, 20, 30, 45, 60, 90, 120 };
    return code < 12 ? k_upper[code] : 120.0f;
}

static void copy_ext(char *dst, size_t size, const char *src, size_t n)
{
    if (size == 0) return;
    size_t k = 0;
    while (k < n && k + 1 < size && src[k] != '\0') {
        dst[k] = src[k];
        k++;
    }
    dst[k] = '\0';
}

bool ubx_decode_mon_ver(const uint8_t *p, size_t len, char *fwver, size_t fwver_size, char *mod,
                        size_t mod_size)
{
    if (len < 40u) {
        return false;
    }
    if (fwver_size) fwver[0] = '\0';
    if (mod_size) mod[0] = '\0';
    /* swVersion[30], hwVersion[10], then extension[30] each. */
    for (size_t o = 40; o + 30u <= len; o += 30u) {
        const char *e = (const char *)p + o;
        if (strncmp(e, "FWVER=", 6) == 0) {
            copy_ext(fwver, fwver_size, e + 6, 24);
        } else if (strncmp(e, "MOD=", 4) == 0) {
            copy_ext(mod, mod_size, e + 4, 26);
        }
    }
    return true;
}

/* ---- Transmit ---------------------------------------------------------- */

size_t ubx_build(uint8_t *out, size_t out_size, uint8_t cls, uint8_t id, const uint8_t *payload,
                 size_t plen)
{
    if (plen > 0xFFFFu || out_size < plen + UBX_OVERHEAD) {
        return 0;
    }
    out[0] = UBX_SYNC1;
    out[1] = UBX_SYNC2;
    out[2] = cls;
    out[3] = id;
    wr_u16(&out[4], (uint16_t)plen);
    if (plen) memmove(&out[6], payload, plen);
    checksum(&out[2], plen + 4u, &out[6 + plen], &out[7 + plen]);
    return plen + UBX_OVERHEAD;
}

unsigned ubx_key_size(uint32_t key)
{
    switch ((key >> 28) & 0x7u) {
    case 1: case 2: return 1;
    case 3:         return 2;
    case 4:         return 4;
    case 5:         return 8;
    default:        return 0;
    }
}

size_t ubx_build_valset(uint8_t *out, size_t out_size, uint8_t layers, const ubx_cfg_item_t *items,
                        size_t n)
{
    /* version 0, layers, 2 reserved, then key / value pairs. Built in place
     * after the 6-byte header. */
    if (n > UBX_CFG_MAX_KEYS || out_size < UBX_OVERHEAD + 4u) {
        return 0;
    }
    uint8_t *p = &out[6];
    size_t room = out_size - UBX_OVERHEAD, k = 4;
    p[0] = 0;
    p[1] = layers;
    p[2] = p[3] = 0;
    for (size_t i = 0; i < n; i++) {
        unsigned sz = ubx_key_size(items[i].key);
        if (sz == 0 || sz > 4 || k + 4u + sz > room) {
            return 0;
        }
        wr_u32(&p[k], items[i].key);
        for (unsigned b = 0; b < sz; b++) p[k + 4u + b] = (uint8_t)(items[i].value >> (8 * b));
        k += 4u + sz;
    }
    return ubx_build(out, out_size, UBX_CLS_CFG, UBX_CFG_VALSET, p, k);
}

size_t ubx_build_valget(uint8_t *out, size_t out_size, uint8_t layer, const ubx_cfg_item_t *items,
                        size_t n)
{
    size_t plen = 4u + 4u * n;
    if (n > UBX_CFG_MAX_KEYS || out_size < plen + UBX_OVERHEAD) {
        return 0;
    }
    uint8_t *p = &out[6];
    p[0] = 0;          /* version: request */
    p[1] = layer;
    wr_u16(&p[2], 0);  /* position */
    for (size_t i = 0; i < n; i++) wr_u32(&p[4 + 4 * i], items[i].key);
    return ubx_build(out, out_size, UBX_CLS_CFG, UBX_CFG_VALGET, p, plen);
}

bool ubx_valget_compare(const uint8_t *p, size_t len, const ubx_cfg_item_t *items, size_t n,
                        uint64_t *seen, uint64_t *bad)
{
    if (len < 4u || n > 64u) {
        return false;
    }
    size_t k = 4;
    while (k < len) {
        if (k + 4u > len) return false;
        uint32_t key = rd_u32(&p[k]);
        unsigned sz = ubx_key_size(key);
        if (sz == 0 || k + 4u + sz > len) return false;
        uint64_t v = 0;
        for (unsigned b = 0; b < sz; b++) v |= (uint64_t)p[k + 4u + b] << (8 * b);
        for (size_t i = 0; i < n; i++) {
            if (items[i].key == key) {
                *seen |= 1ull << i;
                if (v != items[i].value) *bad |= 1ull << i;
            }
        }
        k += 4u + sz;
    }
    return true;
}

/* ---- Target configuration ---------------------------------------------- */

static const ubx_cfg_item_t k_target[UBX_TARGET_COUNT] = {
    /* UART1: 460800, UBX + NMEA + RTCM in, UBX + NMEA out (NMEA only GSA /
     * GSV). Item 0, written last. */
    { UBX_KEY_UART1_BAUDRATE, 460800 },
    { 0x10730001, 1 },  /* CFG-UART1INPROT-UBX                              */
    { 0x10730002, 1 },  /* CFG-UART1INPROT-NMEA                             */
    { 0x10730004, 1 },  /* CFG-UART1INPROT-RTCM3X                           */
    { 0x10740001, 1 },  /* CFG-UART1OUTPROT-UBX                             */
    { 0x10740002, 1 },  /* CFG-UART1OUTPROT-NMEA                            */
    { 0x10740004, 0 },  /* CFG-UART1OUTPROT-RTCM3X                          */
    /* 10 Hz, aligned to GPS time. */
    { 0x30210001, 100 },  /* CFG-RATE-MEAS (ms)                             */
    { 0x30210002, 1 },    /* CFG-RATE-NAV                                   */
    { 0x20210003, 1 },    /* CFG-RATE-TIMEREF: GPS                          */
    /* GPS + GLONASS + Galileo; BeiDou off for 10 Hz RTK (datasheet Table 2). */
    { 0x1031001f, 1 },  /* CFG-SIGNAL-GPS_ENA                               */
    { 0x10310025, 1 },  /* CFG-SIGNAL-GLO_ENA                               */
    { 0x10310021, 1 },  /* CFG-SIGNAL-GAL_ENA                               */
    { 0x10310022, 0 },  /* CFG-SIGNAL-BDS_ENA                               */
    /* Navigation: dynamic model (ubx_target_init), 10 deg mask, RTK fixed. */
    { UBX_KEY_NAVSPG_DYNMODEL, UBX_DYN_AUTOMOTIVE },
    { 0x201100a4, 10 }, /* CFG-NAVSPG-INFIL_MINELEV                         */
    { 0x20140011, 3 },  /* CFG-NAVHPG-DGNSSMODE: RTK fixed                  */
    /* Time pulse: 1 Hz, 100 ms once locked, rising edge, on the GPS second,
     * like the UM98x PPS. */
    { 0x10050007, 1 },        /* CFG-TP-TP1_ENA                             */
    { 0x20050023, 0 },        /* CFG-TP-PULSE_DEF: period                   */
    { 0x20050030, 1 },        /* CFG-TP-PULSE_LENGTH_DEF: length            */
    { 0x40050002, 1000000 },  /* CFG-TP-PERIOD_TP1 (us)                     */
    { 0x40050003, 1000000 },  /* CFG-TP-PERIOD_LOCK_TP1                     */
    { 0x40050004, 0 },        /* CFG-TP-LEN_TP1: no pulse until locked      */
    { 0x40050005, 100000 },   /* CFG-TP-LEN_LOCK_TP1 (us)                   */
    { 0x1005000b, 1 },        /* CFG-TP-POL_TP1: rising edge                */
    { 0x1005000a, 1 },        /* CFG-TP-ALIGN_TO_TOW_TP1                    */
    { 0x2005000c, 1 },        /* CFG-TP-TIMEGRID_TP1: GPS                   */
    { 0x10050009, 1 },        /* CFG-TP-USE_LOCKED_TP1                      */
    /* UART1 (the Pico): NAV-PVT and NAV-HPPOSLLH every epoch, NMEA GSA / GSV
     * every 10th (1 Hz), every other NMEA and PUBX message off. */
    { 0x20910007, 1 },  /* CFG-MSGOUT-UBX_NAV_PVT_UART1                     */
    { 0x20910034, 1 },  /* CFG-MSGOUT-UBX_NAV_HPPOSLLH_UART1                */
    { 0x209100c0, 10 }, /* CFG-MSGOUT-NMEA_ID_GSA_UART1                     */
    { 0x209100c5, 10 }, /* CFG-MSGOUT-NMEA_ID_GSV_UART1                     */
    { 0x209100bb, 0 },  /* GGA */
    { 0x209100ca, 0 },  /* GLL */
    { 0x209100ac, 0 },  /* RMC */
    { 0x209100b1, 0 },  /* VTG */
    { 0x209100a7, 0 },  /* DTM */
    { 0x209100de, 0 },  /* GBS */
    { 0x209100b6, 0 },  /* GNS */
    { 0x209100cf, 0 },  /* GRS */
    { 0x209100d4, 0 },  /* GST */
    { 0x20910401, 0 },  /* RLM */
    { 0x209100e8, 0 },  /* VLW */
    { 0x209100d9, 0 },  /* ZDA */
    { 0x209100ed, 0 },  /* PUBX POLYP */
    { 0x209100f2, 0 },  /* PUBX POLYS */
    { 0x209100f7, 0 },  /* PUBX POLYT */
    { 0x20920007, 0 },  /* CFG-INFMSG-NMEA_UART1                            */
    /* USB (a PC with u-center): the same. */
    { 0x20910009, 1 },  /* CFG-MSGOUT-UBX_NAV_PVT_USB                       */
    { 0x20910036, 1 },  /* CFG-MSGOUT-UBX_NAV_HPPOSLLH_USB                  */
    { 0x209100c2, 10 }, /* GSA */
    { 0x209100c7, 10 }, /* GSV */
    { 0x209100bd, 0 },  /* GGA */
    { 0x209100cc, 0 },  /* GLL */
    { 0x209100ae, 0 },  /* RMC */
    { 0x209100b3, 0 },  /* VTG */
    { 0x209100a9, 0 },  /* DTM */
    { 0x209100e0, 0 },  /* GBS */
    { 0x209100b8, 0 },  /* GNS */
    { 0x209100d1, 0 },  /* GRS */
    { 0x209100d6, 0 },  /* GST */
    { 0x20910403, 0 },  /* RLM */
    { 0x209100ea, 0 },  /* VLW */
    { 0x209100db, 0 },  /* ZDA */
    { 0x209100ef, 0 },  /* PUBX POLYP */
    { 0x209100f4, 0 },  /* PUBX POLYS */
    { 0x209100f9, 0 },  /* PUBX POLYT */
    { 0x20920009, 0 },  /* CFG-INFMSG-NMEA_USB                              */
};

void ubx_target_init(ubx_cfg_item_t out[UBX_TARGET_COUNT], uint8_t dyn_model)
{
    memcpy(out, k_target, sizeof k_target);
    for (unsigned i = 0; i < UBX_TARGET_COUNT; i++) {
        if (out[i].key == UBX_KEY_NAVSPG_DYNMODEL) out[i].value = dyn_model;
    }
}

bool ubx_decode_mon_sys(const uint8_t *p, size_t len, float *temp_c, uint8_t *cpu_load_pct)
{
    if (len < UBX_MON_SYS_LEN || p[0] != 0x01u) {
        return false;
    }
    *cpu_load_pct = p[2];
    *temp_c = (float)(int8_t)p[18];
    return true;
}
