/* UM98x binary protocol (um980_bin.h). Moved out of um980.c. */
#include "um980_bin.h"

#include <math.h>
#include <string.h>

#define CRC_LEN             4u
#define OFS_MSG_ID          4
#define OFS_MSG_LEN         6
#define OFS_WEEK            10
#define OFS_TOW_MS          12
#define OFS_LEAP            21

#define MODE_IDLE           0
#define MODE_BINARY         1
#define MODE_ASCII          2

static uint32_t s_crc_table[256];
static bool s_crc_ready;

static uint16_t rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

static uint32_t rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static float rd_f32(const uint8_t *p)
{
    float f;
    memcpy(&f, p, sizeof f);
    return f;
}

static double rd_f64(const uint8_t *p)
{
    double d;
    memcpy(&d, p, sizeof d);
    return d;
}

static void crc_table_init(void)
{
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) {
            c = (c & 1u) ? (c >> 1) ^ 0xEDB88320u : c >> 1;
        }
        s_crc_table[i] = c;
    }
    s_crc_ready = true;
}

uint32_t um980_bin_crc32(const uint8_t *p, size_t n)
{
    if (!s_crc_ready) {
        crc_table_init();
    }
    uint32_t c = 0;
    while (n--) {
        c = s_crc_table[(c ^ *p++) & 0xFFu] ^ (c >> 8);
    }
    return c;
}

uint16_t um980_bin_msg_id(const uint8_t *frame) { return rd_u16(&frame[OFS_MSG_ID]); }
uint16_t um980_bin_msg_len(const uint8_t *frame) { return rd_u16(&frame[OFS_MSG_LEN]); }

int um980_bin_feed(um980_bin_rx_t *r, uint8_t c)
{
    for (;;) {
        switch (r->mode) {
        case MODE_IDLE:
            if (c == 0xAA) {
                r->mode = MODE_BINARY;
            } else if (c == '$' || c == '#' || c == '<') {
                r->mode = MODE_ASCII;
            } else {
                return UM980_BIN_NONE;
            }
            r->buf[0] = c;
            r->len = 1;
            r->need = 0;
            return UM980_BIN_NONE;

        case MODE_BINARY:
            if ((r->len == 1 && c != 0x44) || (r->len == 2 && c != 0xB5)) {
                r->mode = MODE_IDLE; /* not a frame: look at c again */
                continue;
            }
            r->buf[r->len++] = c;
            if (r->len == OFS_MSG_LEN + 2u) {
                r->need = UM980_BIN_HEADER_LEN + rd_u16(&r->buf[OFS_MSG_LEN]) + CRC_LEN;
                if (r->need > UM980_FRAME_MAX) {
                    r->mode = MODE_IDLE;
                    return UM980_BIN_CRC_ERROR;
                }
                return UM980_BIN_NONE;
            }
            if (r->need != 0 && r->len == r->need) {
                r->mode = MODE_IDLE;
                if (um980_bin_crc32(r->buf, r->need - CRC_LEN) == rd_u32(&r->buf[r->need - CRC_LEN])) {
                    return UM980_BIN_FRAME;
                }
                return UM980_BIN_CRC_ERROR;
            }
            return UM980_BIN_NONE;

        case MODE_ASCII:
        default:
            if (c == '\n') {
                r->buf[r->len] = '\0';
                r->mode = MODE_IDLE;
                return UM980_BIN_LINE;
            }
            if (c == '\r') {
                return UM980_BIN_NONE;
            }
            /* Tab is text: the UM980 on R4.10Build25621 sends UNILOGLIST
             * entries as "<\tBESTNAVB COM1 0.05 " (bench 2026-11-14). */
            if ((c < 0x20 && c != '\t') || c > 0x7E) {
                r->mode = MODE_IDLE; /* not text: look at c again */
                continue;
            }
            if (r->len >= UM980_LINE_MAX - 1u) {
                r->mode = MODE_IDLE;
                return UM980_BIN_NONE;
            }
            r->buf[r->len++] = c;
            return UM980_BIN_NONE;
        }
    }
}

static bool is_fix_type(uint32_t type)
{
    switch (type) {
    case UM980_TYPE_SINGLE:
    case UM980_TYPE_PSRDIFF:
    case UM980_TYPE_SBAS:
    case UM980_TYPE_L1_FLOAT:
    case UM980_TYPE_IONOFREE_FLOAT:
    case UM980_TYPE_NARROW_FLOAT:
    case UM980_TYPE_L1_INT:
    case UM980_TYPE_WIDE_INT:
    case UM980_TYPE_NARROW_INT:
        return true;
    default:
        return type >= UM980_TYPE_PPP_CONVERGING && type <= UM980_TYPE_PPP_RTK;
    }
}

static bool sigma_ok(float s) { return isfinite(s) && s > 0.0f; }

void um980_bin_decode_bestnav(const uint8_t *frame, um980_nav_t *n)
{
    const uint8_t *p = frame + UM980_BIN_HEADER_LEN;

    memset(n, 0, sizeof *n);
    n->week = rd_u16(&frame[OFS_WEEK]);
    n->tow_ms = rd_u32(&frame[OFS_TOW_MS]);
    n->leap_s = frame[OFS_LEAP];

    n->sol_status = rd_u32(p + 0);
    n->pos_type = rd_u32(p + 4);
    n->lat_deg = rd_f64(p + 8);
    n->lon_deg = rd_f64(p + 16);
    n->hgt_msl_m = rd_f64(p + 24);
    n->undulation_m = rd_f32(p + 32);
    n->sd_lat_m = rd_f32(p + 40);
    n->sd_lon_m = rd_f32(p + 44);
    n->sd_hgt_m = rd_f32(p + 48);
    n->diff_age_s = rd_f32(p + 56);
    n->n_tracked = p[64];
    n->n_used = p[65];
    n->vel_status = rd_u32(p + 72);
    n->vel_type = rd_u32(p + 76);
    n->hor_speed_mps = rd_f64(p + 88);
    n->track_deg = rd_f64(p + 96);
    n->vert_speed_mps = rd_f64(p + 104);
    n->sd_vert_speed_mps = rd_f32(p + 112);
    n->sd_hor_speed_mps = rd_f32(p + 116);

    /* An epoch with no satellites is not a measurement, whatever its status
     * says (plans/gnss-um98x-config.md, open questions). */
    n->pos_usable = n->sol_status == UM980_SOL_COMPUTED && is_fix_type(n->pos_type) &&
                    n->n_used > 0 && isfinite(n->lat_deg) && isfinite(n->lon_deg) &&
                    isfinite(n->hgt_msl_m) && isfinite(n->undulation_m) &&
                    sigma_ok(n->sd_lat_m) && sigma_ok(n->sd_lon_m) && sigma_ok(n->sd_hgt_m);
    n->vel_usable = n->vel_status == UM980_SOL_COMPUTED && n->vel_type != UM980_TYPE_NONE &&
                    n->n_used > 0 && isfinite(n->hor_speed_mps) && isfinite(n->track_deg) &&
                    isfinite(n->vert_speed_mps) && sigma_ok(n->sd_hor_speed_mps) &&
                    sigma_ok(n->sd_vert_speed_mps);
}

/* Fixed-ambiguity baseline only. The INS types (52 and up) are left out, so
 * a heading from the receiver's own INS is never used. */
static bool is_fixed_heading_type(uint32_t type)
{
    return type == UM980_TYPE_L1_INT || type == UM980_TYPE_WIDE_INT ||
           type == UM980_TYPE_NARROW_INT;
}

void um980_bin_decode_uniheading(const uint8_t *frame, um980_heading_t *h)
{
    const uint8_t *p = frame + UM980_BIN_HEADER_LEN;

    memset(h, 0, sizeof *h);
    h->week = rd_u16(&frame[OFS_WEEK]);
    h->tow_ms = rd_u32(&frame[OFS_TOW_MS]);

    h->sol_status = rd_u32(p + 0);
    h->pos_type = rd_u32(p + 4);
    h->length_m = rd_f32(p + 8);
    h->heading_deg = rd_f32(p + 12);
    h->pitch_deg = rd_f32(p + 16);
    h->sd_heading_deg = rd_f32(p + 24);
    h->sd_pitch_deg = rd_f32(p + 28);
    h->n_tracked = p[36];
    h->n_used = p[37];

    h->fixed = h->sol_status == UM980_SOL_COMPUTED && is_fixed_heading_type(h->pos_type) &&
               h->n_used > 0 && isfinite(h->length_m) && h->length_m > 0.0f &&
               isfinite(h->heading_deg) && h->heading_deg >= 0.0f && h->heading_deg <= 360.0f &&
               sigma_ok(h->sd_heading_deg);
}

void um980_bin_decode_stadop(const uint8_t *frame, float *pdop, float *hdop)
{
    const uint8_t *p = frame + UM980_BIN_HEADER_LEN;
    *pdop = rd_f32(p + 8);
    *hdop = rd_f32(p + 20);
}

bool um980_bin_decode_hwstatus(const uint8_t *frame, float *temp_c, float supply_v[3])
{
    const uint8_t *p = frame + UM980_BIN_HEADER_LEN;
    int32_t milli_c = (int32_t)rd_u32(p + 0);
    supply_v[0] = rd_f32(p + 4);  /* DC09 */
    supply_v[1] = rd_f32(p + 8);  /* DC10 */
    supply_v[2] = rd_f32(p + 12); /* DC18 */
    if (milli_c < -40000 || milli_c > 125000) {
        return false;
    }
    *temp_c = (float)milli_c / 1000.0f;
    return true;
}
