/*
 * The GNSS receiver on UART1, UM98x or ZED-F9P (gnss_rx.h).
 */
#include "gnss_rx.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "port.h"
#include "port_pps.h"

/* A receiver temperature older than this is not reported (HWSTATUS 1 Hz,
 * MON-SYS polled every 10 s). */
#define TEMP_MAX_AGE_US 30000000u

static um980_t s_um;
static f9p_t s_f9p;
static gnss_rx_kind_t s_kind;
static bool s_f9p_turn;        /* while searching: the F9P driver has the port */
static bool s_f9p_started;
static bool s_dual_set;
static gnss_rx_config_t s_cfg;
static uint64_t s_rtcm_last_us; /* last RTCM frame queued for the F9P */
static uart_dma_t *s_port;

void gnss_rx_init(uart_dma_t *port, const gnss_rx_config_t *cfg)
{
    s_port = port;
    s_cfg = *cfg;
    s_dual_set = cfg->dual_antenna;
    s_kind = GNSS_RX_SEARCH;
    s_f9p_turn = false;
    s_f9p_started = false;

    /* One PPS handler for both drivers. */
    uint32_t (*pps)(uint64_t *) = port_pps_init(cfg->pps_pin) ? port_pps_read : NULL;
    const um980_config_t uc = {
        .pps_read = pps, .dual_antenna = cfg->dual_antenna, .verbose = true,
        .nmea_line = cfg->nmea_line,
    };
    um980_init(&s_um, port, &uc);
    /* The F9P driver is set up now but polled only on its turn. */
    const f9p_config_t fc = {
        .pps_read = pps,
        .dyn_model = cfg->f9p_dyn_model, .verbose = true, .nmea_line = cfg->nmea_line,
    };
    f9p_init(&s_f9p, port, &fc);
}

/* While searching, a driver that has scanned every baud rate without an
 * answer hands the port to the other. */
static void search_step(void)
{
    if (!s_f9p_turn) {
        if (um980_model(&s_um) != 0) {
            s_kind = GNSS_RX_UM98X;
            printf("[gnss] Unicore receiver found\n");
        } else if (um980_last_error(&s_um) == UM980_E_NO_RECEIVER) {
            s_um.last_error = UM980_OK;
            s_f9p_turn = true;
            if (s_f9p_started) f9p_reconfigure(&s_f9p);
            s_f9p_started = true;
            printf("[gnss] no Unicore receiver, trying u-blox\n");
        }
    } else {
        if (f9p_identified(&s_f9p) && f9p_last_error(&s_f9p) == F9P_OK && strstr(s_f9p.mod, "F9P") != NULL) {
            s_kind = GNSS_RX_F9P;
            printf("[gnss] u-blox receiver found\n");
        } else if (f9p_last_error(&s_f9p) == F9P_E_NO_RECEIVER ||
                   f9p_last_error(&s_f9p) == F9P_E_UNSUPPORTED) {
            s_f9p.last_error = F9P_OK;
            s_f9p_turn = false;
            um980_reconfigure(&s_um);
            printf("[gnss] no u-blox receiver, trying Unicore\n");
        }
    }
}

static void from_f9p(const f9p_nav_t *e, um980_nav_t *n)
{
    const ubx_nav_t *u = &e->nav;
    memset(n, 0, sizeof *n);
    n->t_arrival_us = e->t_arrival_us;
    n->t_valid_us = e->t_valid_us;
    n->t_from_pps = e->t_from_pps;
    n->week = u->week;
    n->tow_ms = u->itow_ms;
    n->leap_s = (uint8_t)u->leap_s;

    bool fix = u->fix_type == UBX_FIX_3D || u->fix_type == UBX_FIX_GNSS_DR;
    if (!fix || !u->gnss_fix_ok) {
        n->pos_type = UM980_TYPE_NONE;
    } else if (u->carr_soln == UBX_CARR_FIXED) {
        n->pos_type = UM980_TYPE_NARROW_INT;
    } else if (u->carr_soln == UBX_CARR_FLOAT) {
        n->pos_type = UM980_TYPE_NARROW_FLOAT;
    } else if (u->diff_soln) {
        n->pos_type = UM980_TYPE_PSRDIFF;
    } else {
        n->pos_type = UM980_TYPE_SINGLE;
    }
    n->sol_status = e->pos_usable ? UM980_SOL_COMPUTED : 1u;
    n->lat_deg = u->lat_deg;
    n->lon_deg = u->lon_deg;
    n->hgt_msl_m = u->hmsl_m;
    n->undulation_m = (float)(u->height_m - u->hmsl_m);
    n->sd_lat_m = u->h_acc_m;
    n->sd_lon_m = u->h_acc_m;
    n->sd_hgt_m = u->v_acc_m;
    if (u->diff_soln && s_rtcm_last_us != 0) {
        n->diff_age_s = (float)((double)(port_time_us() - s_rtcm_last_us) * 1e-6);
    }
    n->n_tracked = u->num_sv;
    n->n_used = u->num_sv;

    n->vel_status = e->vel_usable ? UM980_SOL_COMPUTED : 1u;
    n->vel_type = e->vel_usable ? n->pos_type : UM980_TYPE_NONE;
    double vn = u->vel_n_mps, ve = u->vel_e_mps;
    n->hor_speed_mps = sqrt(vn * vn + ve * ve);
    double trk = atan2(ve, vn) * (180.0 / M_PI);
    n->track_deg = trk < 0.0 ? trk + 360.0 : trk;
    n->vert_speed_mps = -u->vel_d_mps;
    n->sd_hor_speed_mps = u->s_acc_mps;
    n->sd_vert_speed_mps = u->s_acc_mps;

    /* Without the GPS week the epoch can't be placed in time. */
    n->pos_usable = e->pos_usable && u->week_valid;
    n->vel_usable = e->vel_usable && u->week_valid;
}

bool gnss_rx_poll(um980_nav_t *out)
{
    if (s_kind == GNSS_RX_SEARCH) {
        search_step();
    }
    if (s_kind == GNSS_RX_F9P || (s_kind == GNSS_RX_SEARCH && s_f9p_turn)) {
        f9p_nav_t e;
        if (!f9p_poll(&s_f9p, &e)) return false;
        from_f9p(&e, out);
        return true;
    }
    return um980_poll(&s_um, out);
}

bool gnss_rx_take_heading(um980_heading_t *out)
{
    return s_kind == GNSS_RX_UM98X && um980_take_heading(&s_um, out);
}

size_t gnss_rx_tx_free(void) { return s_port != NULL ? uart_dma_tx_free(s_port) : 0; }

bool gnss_rx_send_rtcm(const uint8_t *frame, size_t len)
{
    switch (s_kind) {
    case GNSS_RX_UM98X:
        return um980_send_rtcm(&s_um, frame, len);
    case GNSS_RX_F9P:
        if (f9p_send_rtcm(&s_f9p, frame, len)) {
            s_rtcm_last_us = port_time_us();
            return true;
        }
        return false;
    default:
        return false;
    }
}

void gnss_rx_set_obs(unsigned hz)
{
    um980_set_obs(&s_um, hz);
    f9p_set_obs(&s_f9p, hz);
}

void gnss_rx_reconfigure(void)
{
    if (s_kind == GNSS_RX_F9P) {
        f9p_reconfigure(&s_f9p);
    } else {
        um980_reconfigure(&s_um);
    }
}

gnss_rx_kind_t gnss_rx_kind(void) { return s_kind; }

const char *gnss_rx_model(void)
{
    if (s_kind == GNSS_RX_F9P) return s_f9p.mod[0] ? s_f9p.mod : "u-blox";
    switch (um980_model(&s_um)) {
    case 0:                    return NULL;
    case UM980_PRODUCT_UM980:  return "UM980";
    case UM980_PRODUCT_UM982:  return "UM982";
    default:                   return "other";
    }
}

const char *gnss_rx_firmware(char *buf, size_t size)
{
    if (s_kind == GNSS_RX_F9P) {
        snprintf(buf, size, "%s", s_f9p.fwver);
    } else if (um980_model(&s_um) != 0) {
        snprintf(buf, size, "build %lu", (unsigned long)s_um.build);
    } else {
        return NULL;
    }
    return buf;
}

unsigned gnss_rx_port(void) { return s_kind == GNSS_RX_UM98X ? um980_port(&s_um) : 0u; }

const char *gnss_rx_state_name(void)
{
    if (s_kind == GNSS_RX_F9P) return f9p_state_name(f9p_state(&s_f9p));
    if (s_kind == GNSS_RX_SEARCH) return "detect";
    return um980_state_name(um980_state(&s_um));
}

const char *gnss_rx_error(void)
{
    if (s_kind == GNSS_RX_F9P) {
        return f9p_last_error(&s_f9p) == F9P_OK ? NULL : f9p_strerror(f9p_last_error(&s_f9p));
    }
    if (s_kind == GNSS_RX_SEARCH) return NULL;
    return um980_last_error(&s_um) == UM980_OK ? NULL : um980_strerror(um980_last_error(&s_um));
}

bool gnss_rx_dual(void) { return s_kind == GNSS_RX_UM98X && um980_dual(&s_um); }

bool gnss_rx_dual_refused(void)
{
    if (s_kind == GNSS_RX_F9P) return s_dual_set;
    return um980_dual_refused(&s_um);
}

void gnss_rx_stats(gnss_rx_stats_t *s)
{
    memset(s, 0, sizeof *s);
    if (s_kind == GNSS_RX_F9P) {
        const f9p_stats_t *f = f9p_stats(&s_f9p);
        s->nav_rate_hz = f->nav_rate_hz;
        s->crc_errors = f->ck_errors;
        s->pps_edges = f->pps_edges;
        s->nmea_lines = f->nmea_lines;
        s->nmea_bad = f->nmea_bad;
        s->rtcm_frames = f->rtcm_frames;
        s->rtcm_dropped = f->rtcm_dropped;
        s->dop_valid = s_f9p.last_pdop > 0.0f;
        s->hdop = s_f9p.last_pdop;
        s->temp_valid = f->temp_valid && port_time_us() - f->temp_t_us < TEMP_MAX_AGE_US;
        s->temp_c = f->temp_c;
        s->cpu_valid = s->temp_valid;
        s->cpu_load_pct = f->cpu_load_pct;
        return;
    }
    const um980_stats_t *u = um980_stats(&s_um);
    s->nav_rate_hz = u->nav_rate_hz;
    s->crc_errors = u->crc_errors;
    s->pps_edges = u->pps_edges;
    s->nmea_lines = u->nmea_lines;
    s->nmea_bad = u->nmea_bad;
    s->rtcm_frames = u->rtcm_frames;
    s->rtcm_dropped = u->rtcm_dropped;
    s->dop_valid = u->dop_valid;
    s->hdop = u->hdop;
    s->temp_valid = u->temp_valid && port_time_us() - u->temp_t_us < TEMP_MAX_AGE_US;
    s->temp_c = u->temp_c;
    s->supply_valid = s->temp_valid;
    memcpy(s->supply_v, u->supply_v, sizeof s->supply_v);
}

const um980_t *gnss_rx_um(void) { return &s_um; }
const f9p_t *gnss_rx_f9p(void) { return &s_f9p; }
