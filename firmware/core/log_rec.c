#include "log_rec.h"

#include <string.h>

#define EDGE_MAX     48u    /* per SPEED_EDGES record: 8 + 48 * 5 = 248 */
#define EDGE_HOLD_US 50000u /* a batch is sent at the latest this old  */
#define RAW_CHUNK    247u   /* 8-byte time + 247 = 255                 */
#define CFG_CHUNK    250u   /* 5-byte header + 250 = 255               */

static log_sink_t *s_sinks[LOG_SINKS_MAX];
static unsigned s_n_sinks;

/* SPEED_EDGES batch being filled. */
static uint8_t s_edges[8u + EDGE_MAX * 5u];
static unsigned s_edge_n;
static uint64_t s_edge_t0;

/* ---- frames ------------------------------------------------------------- */

/* CRC-16/CCITT-FALSE by table: the same value as flow_link_crc16(), about
 * eight times faster, for some 1000 records a second. */
static uint16_t s_crc_tab[256];

static void crc_init(void)
{
    for (unsigned i = 0; i < 256u; i++) {
        uint16_t c = (uint16_t)(i << 8);
        for (int k = 0; k < 8; k++) {
            c = (c & 0x8000u) ? (uint16_t)((c << 1) ^ 0x1021u) : (uint16_t)(c << 1);
        }
        s_crc_tab[i] = c;
    }
}

static uint16_t crc_update(uint16_t crc, const uint8_t *p, uint32_t n)
{
    while (n--) {
        crc = (uint16_t)((crc << 8) ^ s_crc_tab[(uint8_t)((crc >> 8) ^ *p++)]);
    }
    return crc;
}

uint32_t log_rec_frame(uint8_t *out, unsigned type, const uint8_t *payload, uint32_t len)
{
    if (len > 255u) len = 255u;
    out[0] = LOG_SYNC0;
    out[1] = LOG_SYNC1;
    out[2] = (uint8_t)type;
    out[3] = (uint8_t)len;
    if (len) memcpy(&out[4], payload, len);
    /* CRC over type, len and payload. */
    uint16_t crc = crc_update(0xFFFFu, &out[2], 2u + len);
    out[4u + len] = (uint8_t)crc;
    out[5u + len] = (uint8_t)(crc >> 8);
    return 6u + len;
}

void log_rec_init(void)
{
    crc_init();
    s_edge_n = 0;
}

void log_rec_add_sink(log_sink_t *s)
{
    for (unsigned i = 0; i < s_n_sinks; i++) {
        if (s_sinks[i] == s) return;
    }
    if (s_n_sinks < LOG_SINKS_MAX) s_sinks[s_n_sinks++] = s;
}

void log_rec_sink_reset(log_sink_t *s)
{
    s->drop_bytes = s->drop_recs = s->drop_total = s->drop_recs_total = 0;
}

bool log_rec_wants(unsigned type)
{
    uint32_t bit = LOG_BIT(type);
    for (unsigned i = 0; i < s_n_sinks; i++) {
        if (s_sinks[i]->types & bit) return true;
    }
    return false;
}

static void drop(log_sink_t *s, uint32_t n)
{
    s->drop_bytes += n;
    s->drop_recs++;
    s->drop_total += n;
    s->drop_recs_total++;
}

/* A built frame to one sink, with its DROPPED record first if it lost any. */
static void sink_frame(log_sink_t *s, const uint8_t *f, uint32_t n)
{
    uint32_t room = s->space(s->ctx);
    if (s->drop_recs > 0) {
        /* Records were lost: say so first, once there is room for both. */
        if (room < (6u + 8u) + n) {
            drop(s, n);
            return;
        }
        uint8_t d[8], df[6u + 8u];
        memcpy(&d[0], &s->drop_bytes, 4);
        memcpy(&d[4], &s->drop_recs, 4);
        s->drop_bytes = 0;
        s->drop_recs = 0;
        s->put(s->ctx, df, log_rec_frame(df, LOG_DROPPED, d, 8));
    } else if (room < n) {
        drop(s, n);
        return;
    }
    s->put(s->ctx, f, n);
}

void log_rec_put(unsigned type, const uint8_t *payload, uint32_t len)
{
    uint32_t bit = LOG_BIT(type);
    uint8_t f[LOG_FRAME_MAX];
    uint32_t n = 0;
    for (unsigned i = 0; i < s_n_sinks; i++) {
        log_sink_t *s = s_sinks[i];
        if (!(s->types & bit)) continue;
        if (n == 0) n = log_rec_frame(f, type, payload, len);
        sink_frame(s, f, n);
    }
}

void log_rec_put_to(log_sink_t *s, unsigned type, const uint8_t *payload, uint32_t len)
{
    uint8_t f[LOG_FRAME_MAX];
    sink_frame(s, f, log_rec_frame(f, type, payload, len));
}

/* Little-endian packer (both targets are little-endian, so memcpy). */
typedef struct {
    uint8_t  b[255];
    uint32_t n;
} pk_t;
#define PK(p, v) do { __typeof__(v) _v = (v); memcpy(&(p)->b[(p)->n], &_v, sizeof _v); (p)->n += sizeof _v; } while (0)

void log_rec_start(log_sink_t *s, uint64_t t_us, uint32_t sys_hz)
{
    pk_t p = { .n = 0 };
    PK(&p, (uint8_t)LOG_VERSION);
    PK(&p, t_us);
    PK(&p, sys_hz);
    static const char k_name[] = "OpenGINS";
    memcpy(&p.b[p.n], k_name, sizeof k_name - 1);
    p.n += sizeof k_name - 1;
    log_rec_put_to(s, LOG_START, p.b, p.n);
}

/* ---- records ------------------------------------------------------------ */

void log_rec_text(const char *buf, uint32_t len)
{
    if (!log_rec_wants(LOG_TEXT)) return;
    while (len > 0) {
        uint32_t n = len > 250u ? 250u : len;
        log_rec_put(LOG_TEXT, (const uint8_t *)buf, n);
        buf += n;
        len -= n;
    }
}

void log_rec_imu(const nav_imu_t *n, bool gap)
{
    if (!log_rec_wants(LOG_IMU)) return;
    pk_t p = { .n = 0 };
    PK(&p, n->t_us);
    PK(&p, n->dt_s);
    for (int i = 0; i < 3; i++) PK(&p, n->gyr[i]);
    for (int i = 0; i < 3; i++) PK(&p, n->acc[i]);
    for (int i = 0; i < 3; i++) PK(&p, n->mag[i]);
    PK(&p, (uint8_t)((n->mag_new ? 1u : 0u) | (gap ? 2u : 0u)));
    log_rec_put(LOG_IMU, p.b, p.n);
}

/* GNSS: u64 t_valid, u64 t_arrival, u16 week, u32 tow_ms, u8 pos_type,
 * u8 sol_status, u8 vel_type, u8 flags (1 t_from_pps, 2 pos_usable,
 * 4 vel_usable), f64 lat_deg, f64 lon_deg, f64 hgt_msl_m, f32 undulation_m,
 * f32 sd_lat, sd_lon, sd_hgt [m], f32 diff_age_s, u8 n_tracked, u8 n_used,
 * f32 hor_speed_mps, f32 track_deg, f32 vert_speed_mps (up), f32 sd_hor,
 * f32 sd_vert. Then, from a PPS-tagged epoch at a whole second, TIME. */
void log_rec_gnss(const um980_nav_t *g)
{
    if (log_rec_wants(LOG_GNSS)) {
        pk_t p = { .n = 0 };
        PK(&p, g->t_valid_us);
        PK(&p, g->t_arrival_us);
        PK(&p, g->week);
        PK(&p, g->tow_ms);
        PK(&p, (uint8_t)g->pos_type);
        PK(&p, (uint8_t)g->sol_status);
        PK(&p, (uint8_t)g->vel_type);
        PK(&p, (uint8_t)((g->t_from_pps ? 1u : 0u) | (g->pos_usable ? 2u : 0u) | (g->vel_usable ? 4u : 0u)));
        PK(&p, g->lat_deg);
        PK(&p, g->lon_deg);
        PK(&p, g->hgt_msl_m);
        PK(&p, g->undulation_m);
        PK(&p, g->sd_lat_m);
        PK(&p, g->sd_lon_m);
        PK(&p, g->sd_hgt_m);
        PK(&p, g->diff_age_s);
        PK(&p, g->n_tracked);
        PK(&p, g->n_used);
        PK(&p, (float)g->hor_speed_mps);
        PK(&p, (float)g->track_deg);
        PK(&p, (float)g->vert_speed_mps);
        PK(&p, g->sd_hor_speed_mps);
        PK(&p, g->sd_vert_speed_mps);
        log_rec_put(LOG_GNSS, p.b, p.n);
    }

    /* TIME: the PPS second on both clocks, once a second. Only from a
     * PPS-tagged epoch: an arrival time is late by the output latency. */
    if (g->t_from_pps && g->week != 0 && g->tow_ms % 1000u == 0 && log_rec_wants(LOG_TIME)) {
        pk_t t = { .n = 0 };
        PK(&t, g->t_valid_us);
        PK(&t, g->week);
        PK(&t, g->tow_ms);
        PK(&t, g->leap_s);
        log_rec_put(LOG_TIME, t.b, t.n);
    }
}

/* HEADING: u64 t_valid, u16 week, u32 tow_ms, u8 pos_type, u8 flags
 * (1 fixed, 2 t_from_pps), f32 length_m, heading_deg, pitch_deg,
 * sd_heading_deg, sd_pitch_deg, u8 n_tracked, u8 n_used. */
void log_rec_heading(const um980_heading_t *h)
{
    if (!log_rec_wants(LOG_HEADING)) return;
    pk_t p = { .n = 0 };
    PK(&p, h->t_valid_us);
    PK(&p, h->week);
    PK(&p, h->tow_ms);
    PK(&p, (uint8_t)h->pos_type);
    PK(&p, (uint8_t)((h->fixed ? 1u : 0u) | (h->t_from_pps ? 2u : 0u)));
    PK(&p, h->length_m);
    PK(&p, h->heading_deg);
    PK(&p, h->pitch_deg);
    PK(&p, h->sd_heading_deg);
    PK(&p, h->sd_pitch_deg);
    PK(&p, h->n_tracked);
    PK(&p, h->n_used);
    log_rec_put(LOG_HEADING, p.b, p.n);
}

void log_rec_baro(uint64_t t_us, float pressure_pa, float temperature_c)
{
    if (!log_rec_wants(LOG_BARO)) return;
    pk_t p = { .n = 0 };
    PK(&p, t_us);
    PK(&p, pressure_pa);
    PK(&p, temperature_c);
    log_rec_put(LOG_BARO, p.b, p.n);
}

void log_rec_lidar(uint64_t t_us, float range_m, uint16_t amp, uint8_t status)
{
    if (!log_rec_wants(LOG_LIDAR)) return;
    pk_t p = { .n = 0 };
    PK(&p, t_us);
    PK(&p, range_m);
    PK(&p, amp);
    PK(&p, status);
    log_rec_put(LOG_LIDAR, p.b, p.n);
}

/* NAV: u64 t, u8 mode, u8 att_source, u8 flags (1 rpy, 2 pos, 4 vel,
 * 8 bias, 16 standing still, 32 height), f32 rpy_rad[3], f64 llh[3]
 * (rad, rad, m), f32 vel_ned[3], f32 gyr_bias[3], f32 acc_bias[3],
 * f32 height_m. */
void log_rec_nav(const nav_output_t *o)
{
    if (!log_rec_wants(LOG_NAV)) return;
    pk_t p = { .n = 0 };
    PK(&p, o->t_us);
    PK(&p, (uint8_t)o->mode);
    PK(&p, (uint8_t)o->att_source);
    PK(&p, (uint8_t)((o->rpy_valid ? 1u : 0u) | (o->pos_valid ? 2u : 0u) | (o->vel_valid ? 4u : 0u) |
                     (o->bias_valid ? 8u : 0u) | (o->zaru_active ? 16u : 0u) | (o->height_valid ? 32u : 0u)));
    for (int i = 0; i < 3; i++) PK(&p, o->rpy_rad[i]);
    for (int i = 0; i < 3; i++) PK(&p, o->llh[i]);
    for (int i = 0; i < 3; i++) PK(&p, o->vel_ned[i]);
    for (int i = 0; i < 3; i++) PK(&p, o->gyr_bias[i]);
    for (int i = 0; i < 3; i++) PK(&p, o->acc_bias[i]);
    PK(&p, o->height_m);
    log_rec_put(LOG_NAV, p.b, p.n);
}

/* NAV_DEBUG: u64 t, u8 valid, f32 pos_sd_ned[3], f32 vel_sd_ned[3],
 * f32 rpy_sd_rad[3], f32 gnss_pos_res_m, f32 gnss_vel_res_mps,
 * f32 speed_res_mps, f32 body_vel_res_mps[3], u32 n_gnss_seen, n_gnss_used,
 * n_gnss_rejected_noise, n_gnss_no_anchor, n_gnss_large_residual,
 * n_ins_downweighted, n_ahrs_downweighted, n_baro_downweighted,
 * n_auto_zupt, n_fuse_fail, n_overconfident. */
void log_rec_nav_debug(const nav_output_t *o)
{
    if (!log_rec_wants(LOG_NAV_DEBUG)) return;
    const nav_debug_t *g = &o->dbg;
    pk_t p = { .n = 0 };
    PK(&p, o->t_us);
    PK(&p, (uint8_t)(g->valid ? 1u : 0u));
    for (int i = 0; i < 3; i++) PK(&p, g->pos_sd_ned[i]);
    for (int i = 0; i < 3; i++) PK(&p, g->vel_sd_ned[i]);
    for (int i = 0; i < 3; i++) PK(&p, g->rpy_sd_rad[i]);
    PK(&p, g->gnss_pos_res_m);
    PK(&p, g->gnss_vel_res_mps);
    PK(&p, g->speed_res_mps);
    for (int i = 0; i < 3; i++) PK(&p, g->body_vel_res_mps[i]);
    PK(&p, g->n_gnss_seen);
    PK(&p, g->n_gnss_used);
    PK(&p, g->n_gnss_rejected_noise);
    PK(&p, g->n_gnss_no_anchor);
    PK(&p, g->n_gnss_large_residual);
    PK(&p, g->n_ins_downweighted);
    PK(&p, g->n_ahrs_downweighted);
    PK(&p, g->n_baro_downweighted);
    PK(&p, g->n_auto_zupt);
    PK(&p, g->n_fuse_fail);
    PK(&p, g->n_overconfident);
    log_rec_put(LOG_NAV_DEBUG, p.b, p.n);
}

static void edges_flush(void)
{
    if (s_edge_n == 0) return;
    log_rec_put(LOG_SPEED_EDGES, s_edges, 8u + s_edge_n * 5u);
    s_edge_n = 0;
}

void log_rec_speed_edge(uint64_t t_us, uint8_t levels)
{
    if (!log_rec_wants(LOG_SPEED_EDGES)) {
        s_edge_n = 0;
        return;
    }
    if (s_edge_n > 0 && (s_edge_n >= EDGE_MAX || t_us - s_edge_t0 > 0xFFFFFFFFu)) {
        edges_flush();
    }
    if (s_edge_n == 0) {
        s_edge_t0 = t_us;
        memcpy(&s_edges[0], &s_edge_t0, 8);
    }
    uint32_t dt = (uint32_t)(t_us - s_edge_t0);
    uint8_t *q = &s_edges[8u + s_edge_n * 5u];
    memcpy(q, &dt, 4);
    q[4] = levels;
    s_edge_n++;
}

void log_rec_poll(uint64_t now)
{
    if (s_edge_n > 0 && now - s_edge_t0 > EDGE_HOLD_US) {
        edges_flush();
    }
}

void log_rec_flow_event(const flow_event_t *e)
{
    if (!log_rec_wants(LOG_FLOW_EVENT)) return;
    pk_t p = { .n = 0 };
    PK(&p, e->t_us);
    PK(&p, e->seq);
    PK(&p, e->kind);
    PK(&p, e->level);
    log_rec_put(LOG_FLOW_EVENT, p.b, p.n);
}

void log_rec_flow_frame(const flow_frame_t *f)
{
    if (!log_rec_wants(LOG_FLOW_FRAME)) return;
    pk_t p = { .n = 0 };
    PK(&p, f->t_arrival_us);
    PK(&p, f->type);
    uint32_t len = f->len <= sizeof p.b - p.n ? f->len : (uint32_t)(sizeof p.b - p.n);
    memcpy(&p.b[p.n], f->payload, len);
    p.n += len;
    log_rec_put(LOG_FLOW_FRAME, p.b, p.n);
}

void log_rec_raw(unsigned type, uint64_t t_us, const uint8_t *data, uint32_t n)
{
    if (n == 0 || !log_rec_wants(type)) return;
    uint8_t b[8u + RAW_CHUNK];
    memcpy(b, &t_us, 8);
    while (n > 0) {
        uint32_t k = n > RAW_CHUNK ? RAW_CHUNK : n;
        memcpy(&b[8], data, k);
        log_rec_put(type, b, 8u + k);
        data += k;
        n -= k;
    }
}

void log_rec_rtcm_in(uint64_t t_us, unsigned src, const uint8_t *frame, uint32_t len)
{
    if (len == 0 || !log_rec_wants(LOG_RTCM_IN)) return;
    uint8_t b[255];
    memcpy(b, &t_us, 8);
    b[8] = (uint8_t)src;
    while (len > 0) {
        uint32_t k = len > 246u ? 246u : len;
        memcpy(&b[9], frame, k);
        log_rec_put(LOG_RTCM_IN, b, 9u + k);
        frame += k;
        len -= k;
    }
}

void log_rec_config(log_sink_t *s, unsigned kind, const uint8_t *data, uint32_t total)
{
    if (s == NULL ? !log_rec_wants(LOG_CONFIG) : !(s->types & LOG_BIT(LOG_CONFIG))) return;
    if (total > 0xFFFFu) total = 0xFFFFu;
    uint8_t b[5u + CFG_CHUNK];
    uint32_t off = 0;
    do {
        uint32_t k = total - off > CFG_CHUNK ? CFG_CHUNK : total - off;
        b[0] = (uint8_t)kind;
        b[1] = (uint8_t)off;
        b[2] = (uint8_t)(off >> 8);
        b[3] = (uint8_t)total;
        b[4] = (uint8_t)(total >> 8);
        if (k) memcpy(&b[5], data + off, k);
        if (s == NULL) log_rec_put(LOG_CONFIG, b, 5u + k);
        else log_rec_put_to(s, LOG_CONFIG, b, 5u + k);
        off += k;
    } while (off < total);
}
