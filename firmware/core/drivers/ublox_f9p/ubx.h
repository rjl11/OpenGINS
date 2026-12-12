/*
 * u-blox UBX protocol for the ZED-F9P: framing, the messages the driver
 * reads and writes, and the target configuration (plans/gnss-ublox-f9p.md).
 * Message layouts are from the HPG 1.13 interface description
 * (docs/ublox/u-blox-F9-HPG-1.13_InterfaceDescription_UBX-21023318.pdf),
 * section 3; key IDs from the HPG 1.51 one, checked against an HPG 1.13
 * receiver on the bench (2026-12-04).
 *
 * No hardware calls: host-tested in firmware/tools/test_ubx.c.
 */
#ifndef UBX_H
#define UBX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Frame: B5 62 class id len(2, LE) payload ck_a ck_b. */
#define UBX_SYNC1           0xB5u
#define UBX_SYNC2           0x62u
#define UBX_OVERHEAD        8u

#define UBX_CLS_NAV         0x01u
#define UBX_CLS_ACK         0x05u
#define UBX_CLS_CFG         0x06u
#define UBX_CLS_MON         0x0Au

#define UBX_NAV_PVT         0x07u   /* 92 bytes                            */
#define UBX_NAV_HPPOSLLH    0x14u   /* 36 bytes                            */
#define UBX_ACK_NAK         0x00u
#define UBX_ACK_ACK         0x01u
#define UBX_CFG_RST         0x04u
#define UBX_CFG_VALSET      0x8Au
#define UBX_CFG_VALGET      0x8Bu
#define UBX_MON_VER         0x04u
#define UBX_MON_SYS         0x39u
#define UBX_MON_SYS_LEN     24u

#define UBX_NAV_PVT_LEN     92u
#define UBX_NAV_HPPOSLLH_LEN 36u

/* CFG-VALSET layers (bit mask) and CFG-VALGET layer (one value). */
#define UBX_LAYER_SET_RAM   0x01u
#define UBX_LAYER_SET_BBR   0x02u
#define UBX_LAYER_SET_FLASH 0x04u
#define UBX_LAYER_GET_RAM   0u

/* At most 64 keys per CFG-VALGET request and 64 items per CFG-VALSET. */
#define UBX_CFG_MAX_KEYS    64u

/* Dynamic model values of CFG-NAVSPG-DYNMODEL. */
#define UBX_DYN_PORTABLE    0u
#define UBX_DYN_STATIONARY  2u
#define UBX_DYN_PEDESTRIAN  3u
#define UBX_DYN_AUTOMOTIVE  4u
#define UBX_DYN_AIRBORNE_1G 6u
#define UBX_DYN_AIRBORNE_2G 7u
#define UBX_DYN_AIRBORNE_4G 8u

#define UBX_KEY_UART1_BAUDRATE 0x40520001u
#define UBX_KEY_NAVSPG_DYNMODEL 0x20110021u

/* NAV-PVT fixType. */
#define UBX_FIX_NONE        0u
#define UBX_FIX_DR          1u
#define UBX_FIX_2D          2u
#define UBX_FIX_3D          3u
#define UBX_FIX_GNSS_DR     4u
#define UBX_FIX_TIME        5u

/* NAV-PVT carrSoln. */
#define UBX_CARR_NONE       0u
#define UBX_CARR_FLOAT      1u
#define UBX_CARR_FIXED      2u

/* ---- Receive ----------------------------------------------------------- */

#define UBX_FRAME_MAX       1024u   /* a MON-VER with all extensions is < 300 */

/* Separates UBX frames from NMEA lines on the one port. Feed one byte at a
 * time; ubx_rx_feed() says what is complete in buf. */
typedef enum {
    UBX_RX_NONE = 0,
    UBX_RX_FRAME,       /* buf: whole frame, checksum good; len = its length */
    UBX_RX_LINE,        /* buf: one '$' line without CR LF, NUL-terminated   */
} ubx_rx_kind_t;

typedef struct {
    uint8_t  buf[UBX_FRAME_MAX];
    uint32_t len;
    uint32_t need;      /* UBX: whole frame length once the header is in    */
    uint8_t  mode;      /* 0 idle, 1 UBX, 2 text                            */
    uint32_t frames;
    uint32_t ck_errors;
    uint32_t lines;
} ubx_rx_t;

void ubx_rx_init(ubx_rx_t *r);
ubx_rx_kind_t ubx_rx_feed(ubx_rx_t *r, uint8_t c);

static inline uint8_t ubx_cls(const ubx_rx_t *r) { return r->buf[2]; }
static inline uint8_t ubx_id(const ubx_rx_t *r) { return r->buf[3]; }
static inline uint16_t ubx_plen(const ubx_rx_t *r) { return (uint16_t)(r->buf[4] | (r->buf[5] << 8)); }
static inline const uint8_t *ubx_payload(const ubx_rx_t *r) { return &r->buf[6]; }

/* ---- Decoded messages -------------------------------------------------- */

/* One NAV-PVT, with the NAV-HPPOSLLH of the same epoch merged in when it
 * came (have_hp). Units SI; angles in degrees. */
typedef struct {
    uint32_t itow_ms;
    uint16_t year;
    uint8_t  month, day, hour, min, sec;
    int32_t  nano_ns;
    bool     date_valid, time_valid, fully_resolved;
    uint8_t  fix_type;      /* UBX_FIX_*                                  */
    bool     gnss_fix_ok;
    bool     diff_soln;     /* differential corrections applied            */
    uint8_t  carr_soln;     /* UBX_CARR_*                                  */
    uint8_t  num_sv;
    double   lat_deg, lon_deg;
    double   height_m;      /* above the ellipsoid                         */
    double   hmsl_m;        /* above mean sea level (receiver's geoid)     */
    float    h_acc_m, v_acc_m;
    float    vel_n_mps, vel_e_mps, vel_d_mps;
    float    gspeed_mps;
    float    head_mot_deg;
    float    s_acc_mps;
    float    head_acc_deg;
    float    pdop;
    bool     invalid_llh;
    uint8_t  corr_age_code; /* flags3 lastCorrectionAge, 0 = none           */

    bool     have_hp;       /* lat/lon/height/hmsl/accuracies from HPPOSLLH */

    /* GPS week and leap seconds, from the UTC date and iTOW (valid with
     * date_valid, time_valid and fully_resolved). */
    bool     week_valid;
    uint16_t week;
    int8_t   leap_s;
} ubx_nav_t;

/* NAV-PVT payload -> n (have_hp false). False if too short. */
bool ubx_decode_nav_pvt(const uint8_t *p, size_t len, ubx_nav_t *n);

/* NAV-HPPOSLLH payload: when its iTOW is n's, replaces the position and the
 * accuracies with the high-precision ones and sets have_hp. */
bool ubx_merge_hpposllh(const uint8_t *p, size_t len, ubx_nav_t *n);

/* Upper bound of the lastCorrectionAge code, in seconds (0 for code 0,
 * 120 and more for code 12 and up). */
float ubx_corr_age_s(uint8_t code);

/* MON-VER: the FWVER= and MOD= extensions, NUL-terminated (empty if
 * missing). */
bool ubx_decode_mon_ver(const uint8_t *p, size_t len, char *fwver, size_t fwver_size,
                        char *mod, size_t mod_size);

/* MON-SYS (HPG 1.50 and later, interface description 1.51 §3.14.13):
 * tempValue (offset 18, °C, ±2 °C) and cpuLoad (offset 2, %). False if the
 * payload is too short or msgVer isn't 1. */
bool ubx_decode_mon_sys(const uint8_t *p, size_t len, float *temp_c, uint8_t *cpu_load_pct);

/* ---- Transmit ---------------------------------------------------------- */

/* Writes a whole frame into out (payload length + 8 bytes). Returns its
 * length, 0 if it doesn't fit. */
size_t ubx_build(uint8_t *out, size_t out_size, uint8_t cls, uint8_t id, const uint8_t *payload,
                 size_t plen);

/* One configuration item. */
typedef struct {
    uint32_t key;
    uint32_t value;   /* sizes 1, 2 and 4 bytes only (no 8-byte keys here)    */
} ubx_cfg_item_t;

/* Value size in bytes from the key's size field (bits 28..30): 1 for the
 * L and U1 types, 2, 4, 8; 0 for an unknown size. */
unsigned ubx_key_size(uint32_t key);

/* CFG-VALSET frame for items [0, n), n <= 64, to the given layers. */
size_t ubx_build_valset(uint8_t *out, size_t out_size, uint8_t layers, const ubx_cfg_item_t *items,
                        size_t n);

/* CFG-VALGET poll of keys [0, n), n <= 64, in the given layer. */
size_t ubx_build_valget(uint8_t *out, size_t out_size, uint8_t layer, const ubx_cfg_item_t *items,
                        size_t n);

/* Walks a CFG-VALGET reply payload and compares it with items [0, n):
 * sets bit i of *seen (n <= 64) for each item present, bit i of *bad for each
 * present with another value. False if the payload is malformed (an unknown
 * key size, or cut short). */
bool ubx_valget_compare(const uint8_t *p, size_t len, const ubx_cfg_item_t *items, size_t n,
                        uint64_t *seen, uint64_t *bad);

/* ---- Target configuration ---------------------------------------------- */

/* The target list (plans/gnss-ublox-f9p.md, "Firmware impact"), the same as
 * firmware/tools/ubx_cfg.py's TARGET. Item 0 is CFG-UART1-BAUDRATE, which is
 * written last and on its own. The dynamic model is filled in by
 * ubx_target_init(). */
#define UBX_TARGET_COUNT    68u
void ubx_target_init(ubx_cfg_item_t out[UBX_TARGET_COUNT], uint8_t dyn_model);

#ifdef __cplusplus
}
#endif

#endif /* UBX_H */
