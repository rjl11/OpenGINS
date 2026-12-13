#include "svc_link.h"

#include <stdio.h>
#include <string.h>

#include "bt_nus.h"
#include "flow_link.h"
#include "front_link.h"
#include "gnss_rx.h"
#include "link_blob.h"
#include "link_main.h"
#include "link_msg.h"
#include "ntrip.h"
#include "pico/time.h"
#include "rtcm_frame.h"
#include "settings.h"
#include "web/web.h"

#define STATUS_MAX_AGE_US 3000000u
#define FIX_PERIOD_US     500000u

_Static_assert(sizeof(ntrip_client_snap_t) <= LINK_MSG_MAX, "NTRIP snapshot over a link message");
_Static_assert(sizeof(bt_status_t) <= LINK_MSG_MAX, "Bluetooth status over a link message");

/* RTCM in. */
static eth_rtcm_out_fn s_out[LINK_RTCM_SOURCES];
static rtcm_frame_t s_fr[LINK_RTCM_SOURCES];

/* The settings, sent whole. */
static settings_t s_set, s_set_tx;
static bool s_set_have, s_set_due;
static link_blob_tx_t s_set_blob;

/* NTRIP. */
static ntrip_client_snap_t s_ntrip;
static uint64_t s_ntrip_at;
static bool s_ntrip_have;
static ntrip_fix_t s_fix;
static bool s_fix_due;
static uint64_t s_fix_sent_at;

/* Bluetooth. */
static bool s_bt_wanted, s_bt_start_due;
static bt_status_t s_bt;
static uint64_t s_bt_at;
static bool s_bt_have;
static eth_status_t s_eth;
static uint64_t s_eth_at;
static bool s_eth_have;
static link_ntp_status_t s_ntp;
static uint64_t s_ntp_at;
static bool s_ntp_have;

static bool fresh(bool have, uint64_t at)
{
    return have && time_us_64() - at < STATUS_MAX_AGE_US;
}

/* ---- from the coprocessor ------------------------------------------------ */

static void on_frame(void *ctx, const uint8_t *f, size_t len)
{
    unsigned src = (unsigned)(uintptr_t)ctx;
    if (s_out[src]) {
        s_out[src](f, len);
    }
}

void svc_link_on_msg(const link_msg_t *m)
{
    switch (m->type) {
    case LINK_MSG_RTCM_IN:
        if (m->len >= 2 && m->data[0] < LINK_RTCM_SOURCES) {
            unsigned src = m->data[0];
            rtcm_frame_push(&s_fr[src], m->data + 1, m->len - 1u, on_frame, (void *)(uintptr_t)src);
        }
        break;
    case LINK_MSG_NTRIP_STATUS:
        if (m->len == sizeof s_ntrip) {
            memcpy(&s_ntrip, m->data, sizeof s_ntrip);
            s_ntrip.net[sizeof s_ntrip.net - 1u] = 0;
            s_ntrip.host[sizeof s_ntrip.host - 1u] = 0;
            s_ntrip.mount[sizeof s_ntrip.mount - 1u] = 0;
            s_ntrip.message[sizeof s_ntrip.message - 1u] = 0;
            s_ntrip.first_line[sizeof s_ntrip.first_line - 1u] = 0;
            s_ntrip_at = m->rx_us;
            s_ntrip_have = true;
        }
        break;
    case LINK_MSG_UDP_RX: {
        link_udp_rx_t h;
        if (m->len > sizeof h) {
            memcpy(&h, m->data, sizeof h);
            front_link_rx(h.via == LINK_VIA_ETH ? FRONT_VIA_ETH : FRONT_VIA_WIFI, h.ip, h.port,
                          m->data + sizeof h, m->len - sizeof h, h.valid ? h.t_main_us : m->rx_us);
        }
        break;
    }
    case LINK_MSG_UDP_STAMP: {
        link_udp_stamp_t h;
        if (m->len == sizeof h) {
            memcpy(&h, m->data, sizeof h);
            if (h.valid) {
                front_link_sync_sent(h.seq, h.t_main_us);
            }
        }
        break;
    }
    case LINK_MSG_CONSOLE:
    case LINK_MSG_CONSOLE_NEW:
    case LINK_MSG_CONSOLE_STATUS:
        console_link_on_msg(m);
        break;
    case LINK_MSG_ETH_STATUS:
        if (m->len == sizeof s_eth) {
            memcpy(&s_eth, m->data, sizeof s_eth);
            s_eth_at = m->rx_us;
            s_eth_have = true;
        }
        break;
    case LINK_MSG_NTP_STATUS:
        if (m->len == sizeof s_ntp) {
            memcpy(&s_ntp, m->data, sizeof s_ntp);
            s_ntp_at = m->rx_us;
            s_ntp_have = true;
        }
        break;
    case LINK_MSG_BT_STATUS:
        if (m->len == sizeof s_bt) {
            memcpy(&s_bt, m->data, sizeof s_bt);
            s_bt.name[sizeof s_bt.name - 1u] = 0;
            s_bt_at = m->rx_us;
            s_bt_have = true;
        }
        break;
    default:
        break;
    }
}

void svc_link_on_peer_new(void)
{
    for (unsigned i = 0; i < LINK_RTCM_SOURCES; i++) {
        rtcm_frame_init(&s_fr[i]);
    }
    link_blob_tx_cancel(&s_set_blob);
    s_set_due = s_set_have;
    s_bt_start_due = s_bt_wanted;
    s_ntrip_have = false;
    s_bt_have = false;
    console_link_on_peer_new();
}

/* ---- to the coprocessor -------------------------------------------------- */

static size_t rtcm_room(void)
{
    size_t room = gnss_rx_tx_free();
    for (unsigned i = 0; i < LINK_RTCM_SOURCES; i++) {
        room = room > s_fr[i].n ? room - s_fr[i].n : 0;
    }
    return room;
}

void svc_link_poll(link_t *l, uint64_t now)
{
    link_set_rx_room(l, LINK_ST_RTCM, (uint32_t)rtcm_room());
    console_link_poll(l);
    if (!link_ready(l)) {
        return;
    }
    if (link_blob_tx_poll(&s_set_blob, l) && s_set_due) {
        s_set_tx = s_set;
        link_blob_tx_start(&s_set_blob, LINK_MSG_SETTINGS_ALL, LINK_ST_CONTROL, 0, &s_set_tx,
                           (uint16_t)sizeof s_set_tx);
        s_set_due = false;
        link_blob_tx_poll(&s_set_blob, l);
    }
    if (s_bt_start_due && link_send(l, LINK_ST_CONTROL, LINK_MSG_BT_START, NULL, 0)) {
        s_bt_start_due = false;
    }
    if (s_fix_due && now - s_fix_sent_at >= FIX_PERIOD_US &&
        link_send_dgram(l, LINK_MSG_FIX, &s_fix, sizeof s_fix)) {
        s_fix_due = false;
        s_fix_sent_at = now;
    }
}

static bool nmea_out(uint8_t dest, uint8_t flags, uint16_t port, const char *buf, size_t len)
{
    uint8_t msg[LINK_MSG_MAX];
    link_nmea_hdr_t h = { dest, flags, port };
    if (len > sizeof msg - sizeof h) {
        return false;
    }
    link_t *l = link_main_link();
    if (!link_ready(l)) {
        return false;
    }
    memcpy(msg, &h, sizeof h);
    memcpy(msg + sizeof h, buf, len);
    return link_send_dgram(l, LINK_MSG_NMEA_OUT, msg, (uint16_t)(sizeof h + len));
}

void svc_link_gnss_epoch(uint16_t week, uint32_t tow_ms, uint64_t t_valid_us, bool from_pps, bool solution,
                         int leap_s)
{
    link_t *l = link_main_link();
    if (!link_ready(l) || !link_proto_match(l)) {
        return;
    }
    link_gnss_epoch_t e = {
        .t_valid_main_us = t_valid_us,
        .tow_ms = tow_ms,
        .week = week,
        .leap_s = (int8_t)(leap_s < -1 || leap_s > 127 ? -1 : leap_s),
        .flags = (uint8_t)((from_pps ? LINK_EPOCH_FROM_PPS : 0u) | (solution ? LINK_EPOCH_SOLUTION : 0u)),
    };
    link_send_dgram(l, LINK_MSG_GNSS_EPOCH, &e, sizeof e);
}

bool svc_link_ntp_status(link_ntp_status_t *s, uint64_t now)
{
    if (!s_ntp_have || now - s_ntp_at > 3000000u) {
        return false;
    }
    *s = s_ntp;
    return true;
}

bool svc_link_udp_up(void)
{
    web_info_t wi;
    web_get_info(&wi);
    return wi.state == WEB_WIFI_UP || wi.state == WEB_WIFI_AP;
}

bool svc_link_udp_send(uint16_t port, const char *buf, size_t len)
{
    /* The coprocessor sends it on Wi-Fi and on the W5500, whichever is up. */
    return (svc_link_udp_up() || eth_up()) && nmea_out(LINK_NMEA_UDP, 0, port, buf, len);
}

/* ---- the front unit's via ------------------------------------------------ */

/* t_sent stays the caller's now; a time request's real send time follows
 * as LINK_MSG_UDP_STAMP. */
static front_tx_t front_send_on(uint8_t net, const uint8_t ip[4], uint16_t port, const void *data,
                                size_t len)
{
    uint8_t msg[LINK_MSG_MAX];
    link_udp_tx_t h;
    memset(&h, 0, sizeof h);
    if (len > sizeof msg - sizeof h) {
        return FRONT_TX_FAILED;
    }
    if (ip) {
        memcpy(h.ip, ip, 4);
    }
    h.port = port;
    uint8_t type;
    uint32_t seq;
    int plen = flow_link_check(data, len, &type);
    if (plen >= 0 && type == FLOW_MSG_TIME_REQ &&
        flow_link_decode_time_req((const uint8_t *)data + FLOW_LINK_HEADER_LEN, (size_t)plen, &seq) == 0) {
        h.flags = LINK_UDP_STAMP;
        h.seq = seq;
    }
    h.flags |= net;
    memcpy(msg, &h, sizeof h);
    memcpy(msg + sizeof h, data, len);
    link_t *l = link_main_link();
    if (!link_ready(l)) {
        return FRONT_TX_FAILED;
    }
    return link_send_dgram(l, LINK_MSG_UDP_TX, msg, (uint16_t)(sizeof h + len)) ? FRONT_TX_SENT
                                                                                : FRONT_TX_BUSY;
}

static front_tx_t front_send_wifi(const uint8_t ip[4], uint16_t port, const void *data, size_t len,
                                  uint64_t *t_sent)
{
    (void)t_sent;
    return front_send_on(0, ip, port, data, len);
}

static front_tx_t front_send_eth(const uint8_t ip[4], uint16_t port, const void *data, size_t len,
                                 uint64_t *t_sent)
{
    (void)t_sent;
    return front_send_on(LINK_UDP_ETH, ip, port, data, len);
}

/* The front unit over the coprocessor's Wi-Fi and its W5500: the same two
 * vias as on a one-board unit. */
void svc_link_front_init(void)
{
    front_link_set_via(FRONT_VIA_WIFI, front_send_wifi, svc_link_udp_up);
    front_link_set_via(FRONT_VIA_ETH, front_send_eth, eth_up);
}

void svc_link_set_rtcm_out(unsigned src, eth_rtcm_out_fn out)
{
    if (src < LINK_RTCM_SOURCES) {
        s_out[src] = out;
        rtcm_frame_init(&s_fr[src]);
    }
}

bool svc_link_eth_status(eth_status_t *s, uint64_t now)
{
    if (!s_eth_have || now - s_eth_at > 3000000u) {
        return false;
    }
    *s = s_eth;
    return true;
}

/* ---- ntrip.h ------------------------------------------------------------- */

void ntrip_client_init(eth_rtcm_out_fn out)
{
    s_out[LINK_RTCM_NTRIP] = out;
    rtcm_frame_init(&s_fr[LINK_RTCM_NTRIP]);
}

void ntrip_client_apply(const settings_t *s, uint64_t now)
{
    (void)now;
    s_set = *s;
    s_set_have = true;
    s_set_due = true;
}

bool ntrip_client_poll(uint64_t now)
{
    (void)now;
    return false;
}

void ntrip_client_note_fix(const um980_nav_t *n, int quality, float hdop)
{
    if (ntrip_fix_from_nav(n, quality, hdop, &s_fix)) {
        s_fix_due = true;
    }
}

void ntrip_client_print(uint64_t now)
{
    (void)now;
    if (fresh(s_ntrip_have, s_ntrip_at)) {
        ntrip_snap_print(&s_ntrip);
    }
}

void ntrip_client_json(jw_t *w, uint64_t now)
{
    (void)now;
    ntrip_snap_json(w, fresh(s_ntrip_have, s_ntrip_at) ? &s_ntrip : NULL);
}

/* ---- bt_nus.h ------------------------------------------------------------ */

bool bt_init(eth_rtcm_out_fn rtcm_out)
{
    s_out[LINK_RTCM_BT] = rtcm_out;
    rtcm_frame_init(&s_fr[LINK_RTCM_BT]);
    s_bt_wanted = true;
    s_bt_start_due = true;
    return true; /* started on the coprocessor; bt_get_status() says how */
}

bool bt_poll(uint64_t now)
{
    (void)now;
    return false;
}

bool bt_subscribed(void)
{
    return fresh(s_bt_have, s_bt_at) && s_bt.subscribed;
}

bool bt_send(const char *line, size_t len)
{
    return bt_subscribed() && nmea_out(LINK_NMEA_BT, 0, 0, line, len);
}

bool bt_send_low(const char *line, size_t len, bool skip)
{
    return bt_subscribed() && !skip &&
           nmea_out(LINK_NMEA_BT_LOW, skip ? LINK_NMEA_SKIP : 0, 0, line, len);
}

void bt_get_status(bt_status_t *st, uint64_t now)
{
    (void)now;
    if (fresh(s_bt_have, s_bt_at)) {
        *st = s_bt;
    } else {
        memset(st, 0, sizeof *st);
        snprintf(st->name, sizeof st->name, "%s", s_bt_have ? "(silent)" : "(no status)");
        st->rtcm_age_ms = -1;
    }
}
