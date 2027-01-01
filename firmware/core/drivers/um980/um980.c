/*
 * UM980 / UM982 driver: receive framer, binary log decoding and PPS
 * time-tagging. Message layouts are from the Unicore N4 commands manual
 * (docs/), sections 7.5.1 (header), 7.5.2 (VERSION), 7.5.21 (BESTNAV),
 * 7.5.98 (STADOP) and 7.5.101 (UNIHEADING) (R1.16).
 */
#include "um980.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "port.h"

/* A PPS edge older than this is not used to time-tag an epoch. */
#define PPS_MAX_AGE_US      1500000
/* The time from an epoch's validity to its arrival must be in this range. */
#define NAV_MAX_LATENCY_US  500000

/* ---- Helpers ----------------------------------------------------------- */

static uint32_t rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* The PPS edge marks a whole GPS second. The frame's time of week says how
 * far after that second the epoch is valid. */
static void time_tag(const um980_t *g, uint64_t t_arrival_us, uint32_t tow_ms, uint64_t *t_valid_us, bool *from_pps)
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
    /* tow - (arrival - pps) is the PPS second minus the output latency, so
     * rounding to the nearest second gives the PPS second for a latency
     * below 500 ms. */
    int64_t est_ms = (int64_t)tow_ms - since_pps_us / 1000;
    int64_t q = est_ms + 500;
    int64_t pps_tow_ms = q - (((q % 1000) + 1000) % 1000); /* floor to a second */
    int64_t t_valid = (int64_t)t_pps + ((int64_t)tow_ms - pps_tow_ms) * 1000;
    int64_t latency = (int64_t)t_arrival_us - t_valid;
    if (latency < 0 || latency > NAV_MAX_LATENCY_US) {
        return;
    }
    *t_valid_us = (uint64_t)t_valid;
    *from_pps = true;
}

/* ---- Frames ------------------------------------------------------------ */

static void decode_bestnav(um980_t *g, um980_nav_t *n)
{
    um980_bin_decode_bestnav(g->rx.buf, n);
    n->t_arrival_us = uart_dma_rx_time(g->port);
    time_tag(g, n->t_arrival_us, n->tow_ms, &n->t_valid_us, &n->t_from_pps);
}

static void decode_uniheading(um980_t *g, um980_heading_t *h)
{
    um980_bin_decode_uniheading(g->rx.buf, h);
    h->t_arrival_us = uart_dma_rx_time(g->port);
    time_tag(g, h->t_arrival_us, h->tow_ms, &h->t_valid_us, &h->t_from_pps);
}

/* Returns true when *out was filled with a BESTNAV epoch. */
static bool handle_frame(um980_t *g, um980_nav_t *out)
{
    uint16_t id = um980_bin_msg_id(g->rx.buf);
    uint16_t len = um980_bin_msg_len(g->rx.buf);
    const uint8_t *p = &g->rx.buf[UM980_BIN_HEADER_LEN];

    g->stats.frames++;

    switch (id) {
    case UM980_MSG_VERSION:
        if (len >= UM980_VERSION_MIN_LEN) {
            char sw[33], psn[66];
            memcpy(sw, p + 4, sizeof sw);
            sw[sizeof sw - 1] = '\0';
            memcpy(psn, p + 4 + 33 + 129, sizeof psn);
            psn[sizeof psn - 1] = '\0';
            um980_cfg_on_version(g, rd_u32(p), sw, psn);
        }
        break;

    case UM980_MSG_STADOP:
        if (len >= UM980_STADOP_MIN_LEN) {
            um980_bin_decode_stadop(g->rx.buf, &g->stats.pdop, &g->stats.hdop);
            g->stats.dop_valid = true;
        }
        break;

    case UM980_MSG_HWSTATUS:
        if (len >= UM980_HWSTATUS_MIN_LEN &&
            um980_bin_decode_hwstatus(g->rx.buf, &g->stats.temp_c, g->stats.supply_v)) {
            g->stats.temp_valid = true;
            g->stats.temp_t_us = uart_dma_rx_time(g->port);
        }
        break;

    case UM980_MSG_UNIHEADING:
        if (len >= UM980_UNIHEADING_MIN_LEN) {
            g->stats.hdg_epochs++;
            if (g->state == UM980_ST_RUN && g->dual) {
                decode_uniheading(g, &g->hdg);
                g->hdg_new = true;
            }
        }
        break;

    case UM980_MSG_BESTNAV:
        if (len >= UM980_BESTNAV_MIN_LEN) {
            g->stats.nav_epochs++;
            g->rate_count++;
            if (g->state == UM980_ST_RUN) {
                decode_bestnav(g, out);
                return true;
            }
        }
        break;

    default:
        break;
    }
    return false;
}

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/* The receiver's own $xxGSA / $xxGSV (plans/gnss-um98x-config.md, "Target
 * configuration"): on to the nmea_line callback when the checksum is good. */
static void nmea_pass(um980_t *g, const char *l, size_t n)
{
    if (n < 10 || l[0] != '$' || l[3] != 'G' || l[4] != 'S' || (l[5] != 'A' && l[5] != 'V') || l[6] != ',') {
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

/* Returns true when *out was filled with a BESTNAV epoch. */
static bool feed(um980_t *g, uint8_t c, um980_nav_t *out)
{
    switch (um980_bin_feed(&g->rx, c)) {
    case UM980_BIN_FRAME:
        return handle_frame(g, out);
    case UM980_BIN_CRC_ERROR:
        g->stats.crc_errors++;
        return false;
    case UM980_BIN_LINE:
        g->stats.lines++;
        nmea_pass(g, (const char *)g->rx.buf, g->rx.len);
        um980_cfg_on_line(g, (const char *)g->rx.buf, uart_dma_rx_time(g->port));
        return false;
    default:
        return false;
    }
}

/* ---- Public ------------------------------------------------------------ */

void um980_init(um980_t *g, uart_dma_t *port, const um980_config_t *cfg)
{
    memset(g, 0, sizeof *g);
    g->cfg = *cfg;
    g->port = port;
    um980_cfg_init(g, port_time_us());
}

bool um980_send_line(um980_t *g, const char *line)
{
    char b[128];
    int n = snprintf(b, sizeof b, "%s\r\n", line);
    if (n <= 0 || (size_t)n >= sizeof b) {
        return false;
    }
    return uart_dma_write(g->port, b, (size_t)n);
}

bool um980_send_rtcm(um980_t *g, const uint8_t *frame, size_t len)
{
    if (g->state != UM980_ST_RUN || !uart_dma_write(g->port, frame, len)) {
        g->stats.rtcm_dropped++;
        return false;
    }
    g->stats.rtcm_frames++;
    return true;
}

bool um980_take_heading(um980_t *g, um980_heading_t *out)
{
    if (!g->hdg_new) {
        return false;
    }
    *out = g->hdg;
    g->hdg_new = false;
    return true;
}

bool um980_poll(um980_t *g, um980_nav_t *out)
{
    uart_dma_poll(g->port);
    if (uart_dma_rx_empty(g->port)) {
        uart_dma_rx_snapshot(g->port);
    }

    int c;
    while ((c = uart_dma_getc(g->port)) >= 0) {
        if (feed(g, (uint8_t)c, out)) {
            return true;
        }
    }

    uint64_t now = port_time_us();
    if (now >= g->rate_win_end_us) {
        g->stats.nav_rate_hz = g->rate_count;
        g->rate_count = 0;
        g->rate_win_end_us = now + 1000000u;
    }
    uint64_t t_pps;
    g->stats.pps_edges = g->cfg.pps_read != NULL ? g->cfg.pps_read(&t_pps) : 0;

    um980_cfg_step(g, now);
    return false;
}

const char *um980_state_name(um980_state_t s)
{
    switch (s) {
    case UM980_ST_DETECT:     return "detect";
    case UM980_ST_PORT:       return "port";
    case UM980_ST_CHECK:      return "check";
    case UM980_ST_PROVISION:  return "provision";
    case UM980_ST_PROVE_RATE: return "prove-rate";
    case UM980_ST_RUN:        return "run";
    default:                  return "?";
    }
}

const char *um980_strerror(int err)
{
    switch (err) {
    case UM980_OK:            return "ok";
    case UM980_E_NO_RECEIVER: return "no receiver answered at any baud rate";
    case UM980_E_UNSUPPORTED: return "unsupported receiver or firmware";
    case UM980_E_COMMAND:     return "command rejected or not answered";
    case UM980_E_NO_REBOOT:   return "no answer after a restart";
    case UM980_E_SIGNALGROUP: return "CONFIG does not show the target signal group";
    case UM980_E_NOT_SAVED:   return "configuration check failed after SAVECONFIG and RESET";
    case UM980_E_RATE:        return "BESTNAVB is not at 20 Hz";
    case UM980_E_PORT:        return "could not tell which receiver port this is";
    default:                  return "unknown error";
    }
}
