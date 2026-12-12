/*
 * ZED-F9P driver: receive, PPS time-tagging, the boot state machine and RTCM
 * in (ublox_f9p.h). Follows plans/gnss-ublox-f9p.md.
 */
#include "ublox_f9p.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "port.h"

/* Timing. */
#define MONVER_WAIT_US      500000u
#define DETECT_RETRY_US     5000000u
#define CFG_TIMEOUT_US      2000000u
#define VALSET_TIMEOUT_US   3000000u   /* a flash write takes longer        */
#define CFG_RETRIES         3u
#define BAUD_SETTLE_US      50000u
#define RUN_SILENCE_US      5000000u
#define SYS_FIRST_US        2000000u   /* first MON-SYS poll in RUN         */
#define SYS_PERIOD_US       10000000u
#define SYS_MAX_UNANSWERED  3u
#define MAX_PROVISIONS      2u
/* NAV-HPPOSLLH follows its NAV-PVT within a few ms; past this the epoch goes
 * out without it. */
#define HP_WAIT_US          30000u

/* A PPS edge older than this is not used to time-tag an epoch. */
#define PPS_MAX_AGE_US      1500000
/* The time from an epoch's validity to its arrival must be in this range. */
#define NAV_MAX_LATENCY_US  500000

/* 460800 is our target; 38400 the factory default. */
static const unsigned k_bauds[] = { 460800, 38400, 115200, 230400, 921600, 9600 };
#define N_BAUDS (sizeof k_bauds / sizeof k_bauds[0])

/* Chunks of the target list (item 0 is the baud rate, written last). */
#define CHECK_CHUNKS        2u    /* [0, 64), [64, 68)                    */
#define PROV_CHUNKS         3u    /* [1, 64), [64, 68), [0, 1)            */

/* The pulse marks a whole GPS second (CFG-TP-TIMEGRID GPS, aligned to TOW);
 * iTOW says how far after it the epoch is valid. */
static void time_tag(const f9p_t *g, uint64_t t_arrival_us, uint32_t tow_ms, uint64_t *t_valid_us, bool *from_pps)
{
    uint64_t t_pps;

    *t_valid_us = t_arrival_us;
    *from_pps = false;
    if (g->cfg.pps_read == NULL || g->cfg.pps_read(&t_pps) == 0) {
        return;
    }
    int64_t since_pps_us = (int64_t)t_arrival_us - (int64_t)t_pps;
    if (since_pps_us < 0 || since_pps_us > PPS_MAX_AGE_US) {
        return;
    }
    int64_t est_ms = (int64_t)tow_ms - since_pps_us / 1000;
    int64_t q = est_ms + 500;
    int64_t pps_tow_ms = q - (((q % 1000) + 1000) % 1000);
    int64_t t_valid = (int64_t)t_pps + ((int64_t)tow_ms - pps_tow_ms) * 1000;
    int64_t latency = (int64_t)t_arrival_us - t_valid;
    if (latency < 0 || latency > NAV_MAX_LATENCY_US) {
        return;
    }
    *t_valid_us = (uint64_t)t_valid;
    *from_pps = true;
}

/* ---- Helpers ----------------------------------------------------------- */

static void set_state(f9p_t *g, f9p_state_t s, uint64_t now)
{
    if (g->cfg.verbose && s != g->state) {
        printf("[f9p] %s -> %s\n", f9p_state_name(g->state), f9p_state_name(s));
    }
    g->state = s;
    g->step = 0;
    g->retries = 0;
    g->deadline_us = now;
    g->obs_hz_sent = 0xFF; /* set again in RUN */
}

static bool send_frame(f9p_t *g, size_t len)
{
    return len != 0 && uart_dma_write(g->port, g->tx, len);
}

static void fail(f9p_t *g, int err)
{
    g->last_error = err;
    if (g->cfg.verbose) {
        printf("[f9p] %s: %s\n", f9p_state_name(g->state), f9p_strerror(err));
    }
}

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/* The receiver's own $xxGSA / $xxGSV: on to nmea_line when the checksum is
 * good (as in the um980 driver). */
static void nmea_pass(f9p_t *g, const char *l, size_t n)
{
    if (n < 10 || l[0] != '$' || l[3] != 'G' || l[4] != 'S' || (l[5] != 'A' && l[5] != 'V') ||
        l[6] != ',') {
        return;
    }
    const char *star = memchr(l, '*', n);
    if (star == NULL || (size_t)(star - l) + 3u != n) {
        g->stats.nmea_bad++;
        return;
    }
    uint8_t ck = 0;
    for (const char *p = l + 1; p < star; p++) ck ^= (uint8_t)*p;
    int hi = hexval(star[1]), lo = hexval(star[2]);
    if (hi < 0 || lo < 0 || (uint8_t)(hi << 4 | lo) != ck) {
        g->stats.nmea_bad++;
        return;
    }
    g->stats.nmea_lines++;
    if (g->cfg.nmea_line != NULL) g->cfg.nmea_line(l, n);
}

static void finish_epoch(f9p_t *g, f9p_nav_t *e)
{
    const ubx_nav_t *n = &e->nav;
    bool fix = n->gnss_fix_ok && !n->invalid_llh &&
               (n->fix_type == UBX_FIX_3D || n->fix_type == UBX_FIX_GNSS_DR);
    e->pos_usable = fix && n->num_sv > 0 && isfinite(n->lat_deg) && isfinite(n->lon_deg) &&
                    n->h_acc_m > 0.0f && n->v_acc_m > 0.0f;
    e->vel_usable = fix && n->num_sv > 0 && n->s_acc_mps > 0.0f;
    time_tag(g, e->t_arrival_us, n->itow_ms, &e->t_valid_us, &e->t_from_pps);
    if (n->have_hp) g->stats.hp_epochs++;
    g->last_pdop = n->pdop;
    g->ready = *e;
    g->ready_valid = true;
}

static void handle_frame(f9p_t *g, uint64_t t_rx)
{
    uint8_t cls = ubx_cls(&g->rx), id = ubx_id(&g->rx);
    const uint8_t *p = ubx_payload(&g->rx);
    size_t len = ubx_plen(&g->rx);

    g->last_rx_us = t_rx;

    if (cls == UBX_CLS_NAV && id == UBX_NAV_PVT) {
        g->stats.nav_epochs++;
        g->rate_count++;
        if (g->state != F9P_ST_RUN) return;
        if (g->pend_valid) {          /* the last one never got its HPPOSLLH */
            g->pend_valid = false;
            finish_epoch(g, &g->pend);
        }
        if (ubx_decode_nav_pvt(p, len, &g->pend.nav)) {
            g->pend.t_arrival_us = t_rx;
            g->pend_valid = true;
        }
    } else if (cls == UBX_CLS_NAV && id == UBX_NAV_HPPOSLLH) {
        if (g->pend_valid && ubx_merge_hpposllh(p, len, &g->pend.nav)) {
            g->pend_valid = false;
            finish_epoch(g, &g->pend);
        }
    } else if (cls == UBX_CLS_ACK && len >= 2 && p[0] == g->want_cls && p[1] == g->want_id) {
        g->ack = id == UBX_ACK_ACK ? 1 : -1;
        if (id == UBX_ACK_NAK) g->stats.naks++;
    } else if (cls == UBX_CLS_CFG && id == UBX_CFG_VALGET && g->state == F9P_ST_CHECK) {
        unsigned c = g->step / 2u;
        size_t first = c == 0 ? 0 : UBX_CFG_MAX_KEYS;
        size_t n = c == 0 ? UBX_CFG_MAX_KEYS : UBX_TARGET_COUNT - UBX_CFG_MAX_KEYS;
        if (len >= 4 && p[1] == UBX_LAYER_GET_RAM &&
            ubx_valget_compare(p, len, &g->target[first], n, &g->seen, &g->bad)) {
            g->got_reply = true;
        }
    } else if (cls == UBX_CLS_MON && id == UBX_MON_SYS) {
        if (ubx_decode_mon_sys(p, len, &g->stats.temp_c, &g->stats.cpu_load_pct)) {
            g->stats.temp_valid = true;
            g->stats.temp_t_us = t_rx;
            g->sys_unanswered = 0;
        }
    } else if (cls == UBX_CLS_MON && id == UBX_MON_VER && g->state == F9P_ST_DETECT) {
        if (ubx_decode_mon_ver(p, len, g->fwver, sizeof g->fwver, g->mod, sizeof g->mod)) {
            g->identified = true;
        }
    }
}

/* ---- State machine ----------------------------------------------------- */

static void start_check(f9p_t *g, uint64_t now)
{
    g->any_bad = false;
    set_state(g, F9P_ST_CHECK, now);
}

static void enter_run(f9p_t *g, uint64_t now)
{
    g->pend_valid = false;
    g->ready_valid = false;
    g->last_rx_us = now;
    rtcm_msm_init(&g->msm);
    g->sys_next_us = now + SYS_FIRST_US;
    g->sys_unanswered = 0;
    set_state(g, F9P_ST_RUN, now);
}

static void step_detect(f9p_t *g, uint64_t now)
{
    switch (g->step) {
    case 0:
        if (!uart_dma_tx_idle(g->port)) return;
        g->baud = k_bauds[g->baud_idx];
        uart_dma_set_baud(g->port, g->baud);
        ubx_rx_init(&g->rx);
        g->identified = false;
        if (send_frame(g, ubx_build(g->tx, sizeof g->tx, UBX_CLS_MON, UBX_MON_VER, NULL, 0))) {
            g->deadline_us = now + MONVER_WAIT_US;
            g->step = 1;
        }
        return;
    case 1:
        if (g->identified) {
            if (strstr(g->mod, "F9P") == NULL) {
                fail(g, F9P_E_UNSUPPORTED);
                g->identified = false;
                g->deadline_us = now + DETECT_RETRY_US;
                g->step = 2;
                return;
            }
            if (g->cfg.verbose) {
                printf("[f9p] %s, %s at %u baud\n", g->mod, g->fwver, g->baud);
            }
            g->last_error = F9P_OK;
            g->provision_attempts = 0;
            g->proving = false;
            g->degraded = false;
            start_check(g, now);
            return;
        }
        if (now >= g->deadline_us) {
            if (++g->baud_idx >= N_BAUDS) {
                g->baud_idx = 0;
                fail(g, F9P_E_NO_RECEIVER);
                g->deadline_us = now + DETECT_RETRY_US;
                g->step = 2;
            } else {
                g->step = 0;
            }
        }
        return;
    default:
        if (now >= g->deadline_us) g->step = 0;
        return;
    }
}

static void chunk_range(unsigned c, bool provision, size_t *first, size_t *n)
{
    if (!provision) {
        *first = c == 0 ? 0 : UBX_CFG_MAX_KEYS;
        *n = c == 0 ? UBX_CFG_MAX_KEYS : UBX_TARGET_COUNT - UBX_CFG_MAX_KEYS;
    } else if (c == 0) {
        *first = 1;
        *n = UBX_CFG_MAX_KEYS - 1u;
    } else if (c == 1) {
        *first = UBX_CFG_MAX_KEYS;
        *n = UBX_TARGET_COUNT - UBX_CFG_MAX_KEYS;
    } else {
        *first = 0;
        *n = 1;
    }
}

/* A CFG message failed or went unanswered. */
static void cfg_retry(f9p_t *g, uint64_t now)
{
    if (++g->retries < CFG_RETRIES) {
        g->step &= ~1u; /* send the chunk again */
        return;
    }
    fail(g, F9P_E_COMMAND);
    if (g->state == F9P_ST_CHECK && g->ack == 0 && !g->got_reply) {
        /* Nothing answers: the receiver is gone or changed baud. */
        g->baud_idx = 0;
        set_state(g, F9P_ST_DETECT, now);
    } else {
        g->degraded = true;
        enter_run(g, now);
    }
}

static void step_check(f9p_t *g, uint64_t now)
{
    unsigned c = g->step / 2u;
    size_t first, n;

    if (c >= CHECK_CHUNKS) {
        if (!g->any_bad) {
            if (g->proving) g->stats.provisions++;
            g->proving = false;
            if (g->cfg.verbose) printf("[f9p] configuration as targeted\n");
            enter_run(g, now);
        } else if (g->provision_attempts >= MAX_PROVISIONS) {
            fail(g, F9P_E_NOT_SAVED);
            g->degraded = true;
            enter_run(g, now);
        } else {
            set_state(g, F9P_ST_PROVISION, now);
        }
        return;
    }
    chunk_range(c, false, &first, &n);

    if ((g->step & 1u) == 0) {
        g->ack = 0;
        g->got_reply = false;
        g->seen = g->bad = 0;
        g->want_cls = UBX_CLS_CFG;
        g->want_id = UBX_CFG_VALGET;
        if (send_frame(g, ubx_build_valget(g->tx, sizeof g->tx, UBX_LAYER_GET_RAM, &g->target[first], n))) {
            g->deadline_us = now + CFG_TIMEOUT_US;
            g->step++;
        }
        return;
    }
    /* The ACK can come before the data of a large reply: wait for both. */
    if (g->ack < 0) {
        cfg_retry(g, now);
    } else if (g->ack > 0 && g->got_reply) {
        uint64_t all = n >= 64 ? ~0ull : (1ull << n) - 1u;
        if (g->bad != 0 || (g->seen & all) != all) {
            g->any_bad = true;
            if (g->cfg.verbose) {
                for (size_t i = 0; i < n; i++) {
                    if ((g->bad >> i & 1u) || !(g->seen >> i & 1u)) {
                        printf("[f9p] key %08lx differs\n", (unsigned long)g->target[first + i].key);
                    }
                }
            }
        }
        g->retries = 0;
        g->step++;
    } else if (now >= g->deadline_us) {
        cfg_retry(g, now);
    }
}

static void step_provision(f9p_t *g, uint64_t now)
{
    unsigned c = g->step / 2u;
    size_t first, n;

    if (g->step == 0 && g->retries == 0) {
        g->provision_attempts++;
        if (g->cfg.verbose) printf("[f9p] writing the configuration to RAM, BBR and flash\n");
    }
    if (c >= PROV_CHUNKS) {
        g->proving = true;
        start_check(g, now);
        return;
    }
    chunk_range(c, true, &first, &n);
    bool baud_change = first == 0 && g->baud != F9P_TARGET_BAUD;

    if ((g->step & 1u) == 0) {
        if (!uart_dma_tx_idle(g->port)) return;
        g->ack = 0;
        g->want_cls = UBX_CLS_CFG;
        g->want_id = UBX_CFG_VALSET;
        if (send_frame(g, ubx_build_valset(g->tx, sizeof g->tx,
                                           UBX_LAYER_SET_RAM | UBX_LAYER_SET_BBR | UBX_LAYER_SET_FLASH,
                                           &g->target[first], n))) {
            g->deadline_us = now + (baud_change ? BAUD_SETTLE_US : VALSET_TIMEOUT_US);
            g->step++;
        }
        return;
    }
    if (baud_change) {
        /* The receiver switches as soon as it has the message; its ACK may
         * come at either rate. Follow it once the frame is out. */
        if (uart_dma_tx_idle(g->port) && now >= g->deadline_us) {
            g->baud = F9P_TARGET_BAUD;
            uart_dma_set_baud(g->port, g->baud);
            ubx_rx_init(&g->rx);
            for (unsigned i = 0; i < N_BAUDS; i++) {
                if (k_bauds[i] == g->baud) g->baud_idx = i;
            }
            g->retries = 0;
            g->step++;
        }
        return;
    }
    if (g->ack > 0) {
        g->retries = 0;
        g->step++;
    } else if (g->ack < 0 || now >= g->deadline_us) {
        cfg_retry(g, now);
    }
}

/* CFG-MSGOUT-UBX_RXM_RAWX_UART1 / _SFRBX_UART1 (interface description
 * HPG 1.51): output every N navigation epochs, 0 = off. */
#define KEY_MSGOUT_RAWX_UART1  0x209102a5u
#define KEY_MSGOUT_SFRBX_UART1 0x20910232u

void f9p_set_obs(f9p_t *g, unsigned hz)
{
    g->obs_hz_want = (hz == 1u || hz == 2u || hz == 5u || hz == 10u) ? (uint8_t)hz : 0u;
}

static void obs_step(f9p_t *g)
{
    if (g->obs_hz_sent == g->obs_hz_want || !uart_dma_tx_idle(g->port)) return;
    /* The navigation rate is 10 Hz (CFG-RATE-MEAS 100 ms in the target). */
    uint32_t every = g->obs_hz_want ? 10u / g->obs_hz_want : 0u;
    ubx_cfg_item_t items[2] = { { KEY_MSGOUT_RAWX_UART1, every }, { KEY_MSGOUT_SFRBX_UART1, g->obs_hz_want ? 1u : 0u } };
    if (send_frame(g, ubx_build_valset(g->tx, sizeof g->tx, UBX_LAYER_SET_RAM, items, 2))) {
        g->obs_hz_sent = g->obs_hz_want;
        if (g->cfg.verbose) printf("[f9p] raw observations %s\n", g->obs_hz_want ? "on" : "off");
    }
}

/* MON-SYS for the receiver temperature: a poll every 10 s rather than a
 * configured output, so the target list (and every provisioned board) stays
 * as it is. HPG 1.13 has no MON-SYS: polling stops after 3 polls without a
 * reply until the next detection. */
static void sys_step(f9p_t *g, uint64_t now)
{
    if (g->sys_unanswered >= SYS_MAX_UNANSWERED || now < g->sys_next_us) return;
    if (send_frame(g, ubx_build(g->tx, sizeof g->tx, UBX_CLS_MON, UBX_MON_SYS, NULL, 0))) {
        g->sys_unanswered++;
        g->sys_next_us = now + SYS_PERIOD_US;
    }
}

static void step_run(f9p_t *g, uint64_t now)
{
    obs_step(g);
    sys_step(g, now);
    if (now - g->last_rx_us > RUN_SILENCE_US) {
        if (g->cfg.verbose) printf("[f9p] silent for 5 s, detecting again\n");
        g->baud_idx = 0;
        set_state(g, F9P_ST_DETECT, now);
        return;
    }
    if (g->pend_valid && now - g->pend.t_arrival_us > HP_WAIT_US) {
        g->pend_valid = false;
        finish_epoch(g, &g->pend);
    }
}

/* ---- RTCM -------------------------------------------------------------- */

typedef struct {
    f9p_t *g;
    bool   ok;
} rtcm_ctx_t;

static void rtcm_out(void *ctx, const uint8_t *frame, size_t len)
{
    rtcm_ctx_t *c = ctx;
    if (uart_dma_write(c->g->port, frame, len)) {
        c->g->stats.rtcm_frames++;
    } else {
        c->g->stats.rtcm_dropped++;
        c->ok = false;
    }
}

bool f9p_send_rtcm(f9p_t *g, const uint8_t *frame, size_t len)
{
    if (g->state != F9P_ST_RUN) {
        g->stats.rtcm_dropped++;
        return false;
    }
    rtcm_ctx_t c = { g, true };
    rtcm_msm_push(&g->msm, frame, len, port_time_us(), rtcm_out, &c);
    return c.ok;
}

/* ---- Public ------------------------------------------------------------ */

void f9p_init(f9p_t *g, uart_dma_t *port, const f9p_config_t *cfg)
{
    memset(g, 0, sizeof *g);
    g->cfg = *cfg;
    g->port = port;
    ubx_rx_init(&g->rx);
    ubx_target_init(g->target, cfg->dyn_model);
    rtcm_msm_init(&g->msm);
    g->state = F9P_ST_DETECT;
    g->rate_win_end_us = port_time_us() + 1000000u;
}

void f9p_reconfigure(f9p_t *g)
{
    g->baud_idx = 0;
    set_state(g, F9P_ST_DETECT, port_time_us());
}

bool f9p_poll(f9p_t *g, f9p_nav_t *out)
{
    if (g->ready_valid) {
        *out = g->ready;
        g->ready_valid = false;
        return true;
    }

    uart_dma_poll(g->port);
    if (uart_dma_rx_empty(g->port)) {
        uart_dma_rx_snapshot(g->port);
    }

    int c;
    while ((c = uart_dma_getc(g->port)) >= 0) {
        switch (ubx_rx_feed(&g->rx, (uint8_t)c)) {
        case UBX_RX_FRAME:
            handle_frame(g, uart_dma_rx_time(g->port));
            break;
        case UBX_RX_LINE:
            nmea_pass(g, (const char *)g->rx.buf, g->rx.len);
            break;
        default:
            break;
        }
        if (g->ready_valid) {
            *out = g->ready;
            g->ready_valid = false;
            return true;
        }
    }
    g->stats.frames = g->rx.frames;
    g->stats.ck_errors = g->rx.ck_errors;

    uint64_t now = port_time_us();
    if (now >= g->rate_win_end_us) {
        g->stats.nav_rate_hz = g->rate_count;
        g->rate_count = 0;
        g->rate_win_end_us = now + 1000000u;
    }
    uint64_t t_pps;
    g->stats.pps_edges = g->cfg.pps_read != NULL ? g->cfg.pps_read(&t_pps) : 0;

    if (g->state == F9P_ST_RUN) {
        rtcm_ctx_t rc = { g, true };
        rtcm_msm_flush(&g->msm, now, RTCM_MSM_FLUSH_US, rtcm_out, &rc);
    }

    switch (g->state) {
    case F9P_ST_DETECT:    step_detect(g, now);    break;
    case F9P_ST_CHECK:     step_check(g, now);     break;
    case F9P_ST_PROVISION: step_provision(g, now); break;
    case F9P_ST_RUN:       step_run(g, now);       break;
    }
    if (g->ready_valid) {   /* step_run gave up waiting for HPPOSLLH */
        *out = g->ready;
        g->ready_valid = false;
        return true;
    }
    return false;
}

const char *f9p_state_name(f9p_state_t s)
{
    switch (s) {
    case F9P_ST_DETECT:    return "detect";
    case F9P_ST_CHECK:     return "check";
    case F9P_ST_PROVISION: return "provision";
    case F9P_ST_RUN:       return "run";
    default:               return "?";
    }
}

const char *f9p_strerror(int err)
{
    switch (err) {
    case F9P_OK:              return "ok";
    case F9P_E_NO_RECEIVER:   return "no u-blox receiver answered at any baud rate";
    case F9P_E_UNSUPPORTED:   return "MON-VER does not say ZED-F9P";
    case F9P_E_COMMAND:       return "a CFG message was refused or not answered";
    case F9P_E_NOT_SAVED:     return "configuration still differs after writing it";
    default:                  return "unknown error";
    }
}
