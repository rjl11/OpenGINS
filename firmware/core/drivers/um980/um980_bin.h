/*
 * Unicore UM980 / UM982 binary protocol: framing of binary frames (AA 44 B5,
 * CRC-32) and ASCII lines on one byte stream, and the decoders of BESTNAVB,
 * UNIHEADINGB, STADOPB and HWSTATUSB (manual R1.16). Plain C, no platform calls; the
 * um980 driver feeds it from the UART and adds the time tags.
 */
#ifndef UM980_BIN_H
#define UM980_BIN_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Binary message IDs. */
#define UM980_MSG_VERSION        37
#define UM980_MSG_HWSTATUS       218
#define UM980_MSG_STADOP         954
#define UM980_MSG_UNIHEADING     972
#define UM980_MSG_BESTNAV        2118

/* Solution status and position/velocity types (manual R1.16, tables 7-175,
 * 7-176). */
#define UM980_SOL_COMPUTED       0
#define UM980_TYPE_NONE          0
#define UM980_TYPE_SINGLE        16
#define UM980_TYPE_PSRDIFF       17
#define UM980_TYPE_SBAS          18
#define UM980_TYPE_L1_FLOAT      32
#define UM980_TYPE_IONOFREE_FLOAT 33
#define UM980_TYPE_NARROW_FLOAT  34
#define UM980_TYPE_L1_INT        48
#define UM980_TYPE_WIDE_INT      49
#define UM980_TYPE_NARROW_INT    50
#define UM980_TYPE_PPP_CONVERGING 68
#define UM980_TYPE_PPP_RTK       71

/* One UNIHEADING epoch (UM982 in dual-antenna mode, manual R1.16 §7.5.101). */
typedef struct {
    uint64_t t_arrival_us;
    uint64_t t_valid_us;   /* Pico time of validity (PPS), else = arrival   */
    bool     t_from_pps;
    uint16_t week;
    uint32_t tow_ms;

    uint32_t sol_status;   /* UM980_SOL_*                                   */
    uint32_t pos_type;     /* UM980_TYPE_*                                  */
    float    length_m;     /* baseline ANT1 -> ANT2                         */
    float    heading_deg;  /* 0..360, clockwise from true north             */
    float    pitch_deg;
    float    sd_heading_deg;
    float    sd_pitch_deg;
    uint8_t  n_tracked;
    uint8_t  n_used;

    bool     fixed;        /* computed, fixed ambiguities, not INS          */
} um980_heading_t;

/* One BESTNAV epoch. */
typedef struct {
    uint64_t t_arrival_us; /* Pico time when the frame was read             */
    uint64_t t_valid_us;   /* Pico time of validity (PPS), else = arrival   */
    bool     t_from_pps;
    uint16_t week;
    uint32_t tow_ms;
    uint8_t  leap_s;

    uint32_t sol_status;   /* UM980_SOL_*                                   */
    uint32_t pos_type;     /* UM980_TYPE_*                                  */
    double   lat_deg;
    double   lon_deg;
    double   hgt_msl_m;
    float    undulation_m; /* ellipsoid height = hgt_msl_m + undulation_m   */
    float    sd_lat_m, sd_lon_m, sd_hgt_m;
    float    diff_age_s;
    uint8_t  n_tracked;
    uint8_t  n_used;

    uint32_t vel_status;
    uint32_t vel_type;
    double   hor_speed_mps;
    double   track_deg;    /* course over ground, from true north           */
    double   vert_speed_mps; /* positive up                                 */
    float    sd_hor_speed_mps, sd_vert_speed_mps;

    bool     pos_usable;   /* a real fix with satellites and sane sigmas    */
    bool     vel_usable;
} um980_nav_t;

#define UM980_FRAME_MAX     1024u
#define UM980_LINE_MAX      512u
#define UM980_BIN_HEADER_LEN 24u

/* um980_bin_feed() results. */
#define UM980_BIN_NONE       0
#define UM980_BIN_FRAME      1   /* a binary frame with a good CRC in buf   */
#define UM980_BIN_LINE       2   /* an ASCII line in buf, '\0'-terminated,
                                    without its "\r\n"; len is its length  */
#define UM980_BIN_CRC_ERROR  3   /* a frame with a bad CRC or length        */

typedef struct {
    uint8_t  buf[UM980_FRAME_MAX];
    uint32_t len;
    uint32_t need;        /* binary: total frame length, 0 = unknown       */
    uint8_t  mode;        /* 0 idle, 1 binary, 2 ASCII                     */
} um980_bin_rx_t;

/* CRC-32 as in the manual's CalculateCRC32(): reflected 0xEDB88320, start
 * value 0, no final inversion. */
uint32_t um980_bin_crc32(const uint8_t *p, size_t n);

/* Back to looking for the start of a frame or line. */
static inline void um980_bin_rx_reset(um980_bin_rx_t *r) { r->mode = 0; }

/* One byte from the receiver; UM980_BIN_* above. */
int um980_bin_feed(um980_bin_rx_t *r, uint8_t c);

/* Header fields of a frame in buf. */
uint16_t um980_bin_msg_id(const uint8_t *frame);
uint16_t um980_bin_msg_len(const uint8_t *frame);

/* Decoders of a whole frame (header first). They fill everything but the
 * time tags (t_arrival_us, t_valid_us, t_from_pps), which stay 0; the body
 * must be at least UM980_BESTNAV_MIN_LEN / UM980_UNIHEADING_MIN_LEN long. */
#define UM980_BESTNAV_MIN_LEN     120u
#define UM980_UNIHEADING_MIN_LEN  44u
#define UM980_STADOP_MIN_LEN      40u
#define UM980_VERSION_MIN_LEN     (4u + 33u + 129u + 66u)
void um980_bin_decode_bestnav(const uint8_t *frame, um980_nav_t *n);
void um980_bin_decode_uniheading(const uint8_t *frame, um980_heading_t *h);
void um980_bin_decode_stadop(const uint8_t *frame, float *pdop, float *hdop);
/* HWSTATUS (§7.5.44, 1 Hz only): the supplies DC09, DC10, DC18 [V] into
 * supply_v, and the "reserved" first field read as the chip temperature in
 * thousandths of a °C (plans/gnss-um98x-config.md). Returns false, leaving
 * *temp_c alone, when that field is outside -40 to 125 °C. */
#define UM980_HWSTATUS_MIN_LEN    16u
bool um980_bin_decode_hwstatus(const uint8_t *frame, float *temp_c, float supply_v[3]);

#ifdef __cplusplus
}
#endif

#endif
