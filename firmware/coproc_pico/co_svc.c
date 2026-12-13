#include "co_svc.h"

#include <stdio.h>
#include <string.h>

#include "bt_nus.h"
#include "co_front.h"
#include "co_ntp.h"
#include "co_web.h"
#include "app_config.h"
#include "eth.h"
#include "link_blob.h"
#include "link_msg.h"
#include "lwip/ip_addr.h"
#include "lwip/pbuf.h"
#include "lwip/udp.h"
#include "ntrip.h"
#include "pico/cyw43_arch.h"
#include "radio.h"
#include "settings.h"
#include "web/web.h"

#define STATUS_PERIOD_US 1000000u
#define RTCM_CHUNK       (LINK_MSG_MAX - 1u)

_Static_assert(sizeof(ntrip_client_snap_t) <= LINK_MSG_MAX, "NTRIP snapshot over a link message");
_Static_assert(sizeof(bt_status_t) <= LINK_MSG_MAX, "Bluetooth status over a link message");

static link_t *s_l;
static co_svc_status_t s_st;
static settings_t s_set;
static uint8_t s_set_buf[sizeof(settings_t)];
static link_blob_rx_t s_set_rx;
static bool s_set_new;
static bool s_bt_start;
static uint64_t s_status_at;
static struct udp_pcb *s_udp;

/* ---- RTCM to the main unit ----------------------------------------------- */

/* One frame as consecutive messages, all or nothing. */
static eth_rtcm_result_t rtcm_send(uint8_t src, const uint8_t *f, size_t len)
{
    size_t pieces = (len + RTCM_CHUNK - 1u) / RTCM_CHUNK;
    if (!link_ready(s_l) || link_send_room(s_l, LINK_ST_RTCM) < len + pieces) {
        s_st.rtcm_refused++;
        return ETH_RTCM_REFUSED;
    }
    uint8_t msg[LINK_MSG_MAX];
    msg[0] = src;
    for (size_t at = 0; at < len; at += RTCM_CHUNK) {
        size_t n = len - at < RTCM_CHUNK ? len - at : RTCM_CHUNK;
        memcpy(msg + 1, f + at, n);
        if (!link_send(s_l, LINK_ST_RTCM, LINK_MSG_RTCM_IN, msg, (uint16_t)(n + 1u))) {
            s_st.rtcm_refused++; /* not expected after the room check */
            return ETH_RTCM_REFUSED;
        }
        s_st.rtcm_msgs++;
    }
    /* Queued for COM1; whether it is the selected source is the main
     * unit's call (its rtcm_src counts). */
    return ETH_RTCM_FORWARDED;
}

static eth_rtcm_result_t rtcm_from_ntrip(const uint8_t *f, size_t len)
{
    return rtcm_send(LINK_RTCM_NTRIP, f, len);
}

static eth_rtcm_result_t rtcm_from_bt(const uint8_t *f, size_t len)
{
    return rtcm_send(LINK_RTCM_BT, f, len);
}

/* The W5500's RTCM socket (AgOpenWeb's NTRIP client, UDP 2233). */
static eth_rtcm_result_t rtcm_from_eth(const uint8_t *f, size_t len)
{
    return rtcm_send(LINK_RTCM_ETH, f, len);
}

/* The client's room for body bytes. link_send_room() is exact for full
 * messages; RTCM frames of 6 bytes (the least) cost 11 bytes each in a
 * link frame (source byte and message header), so 6/11 of it is safe
 * whatever the frames' sizes. */
static size_t ntrip_room(void)
{
    if (!link_ready(s_l)) return 0;
    uint32_t r = link_send_room(s_l, LINK_ST_RTCM);
    r = r / 11u * 6u;
    return r > 8u ? r - 8u : 0;
}

/* ---- NMEA from the main unit --------------------------------------------- */

/* The receiver's GSV groups whole or not at all, as main.c's bt_pass_line()
 * does on a one-board unit: a part dropped here drops the rest. */
static void bt_low(const char *b, size_t n, bool skip)
{
    static bool s_gsv_skip;
    static char s_gsv_talker[2];
    bool gsv = n > 12 && memcmp(&b[3], "GSV,", 4) == 0;
    if (!gsv) {
        bt_send_low(b, n, skip);
        return;
    }
    const char *num = memchr(&b[7], ',', n - 7);
    bool first = num != NULL && num[1] == '1' && num[2] == ',';
    if (first || memcmp(s_gsv_talker, &b[1], 2) != 0) {
        memcpy(s_gsv_talker, &b[1], 2);
        s_gsv_skip = !bt_send_low(b, n, skip);
    } else if (!bt_send_low(b, n, skip || s_gsv_skip)) {
        s_gsv_skip = true;
    }
}

static void udp_broadcast(uint16_t port, const uint8_t *d, size_t n)
{
    /* The W5500 too, on its own sockets: $PAOGI on its socket, the NMEA
     * stream on the port the main unit chose. */
    if (eth_up() && port != 0) {
        if (port == APP_ETH_PAOGI_PORT) {
            eth_send_paogi((const char *)d, n);
        } else {
            eth_send_nmea((const char *)d, n, port);
        }
    }
    web_info_t wi;
    web_get_info(&wi);
    struct netif *nif = wi.state == WEB_WIFI_UP ? &cyw43_state.netif[CYW43_ITF_STA]
                      : wi.state == WEB_WIFI_AP ? &cyw43_state.netif[CYW43_ITF_AP]
                      : NULL;
    if (nif == NULL || port == 0) {
        return;
    }
    cyw43_arch_lwip_begin();
    if (s_udp == NULL) {
        s_udp = udp_new();
        if (s_udp) {
            ip_set_option(s_udp, SOF_BROADCAST);
        }
    }
    struct pbuf *p = s_udp ? pbuf_alloc(PBUF_TRANSPORT, (u16_t)n, PBUF_RAM) : NULL;
    bool ok = false;
    if (p) {
        memcpy(p->payload, d, n);
        /* The subnet broadcast, as eth.c sends on the W5500. */
        ip_addr_t to;
        ip_addr_set_ip4_u32(&to, ip4_addr_get_u32(netif_ip4_addr(nif)) | ~ip4_addr_get_u32(netif_ip4_netmask(nif)));
        ok = udp_sendto_if(s_udp, p, &to, port, nif) == ERR_OK;
        pbuf_free(p);
    }
    cyw43_arch_lwip_end();
    if (ok) {
        s_st.nmea_udp++;
    } else {
        s_st.udp_errors++;
    }
}

static void on_nmea(const link_msg_t *m)
{
    link_nmea_hdr_t h;
    if (m->len <= sizeof h) {
        return;
    }
    memcpy(&h, m->data, sizeof h);
    const char *b = (const char *)m->data + sizeof h;
    size_t n = m->len - sizeof h;
    switch (h.dest) {
    case LINK_NMEA_BT:
        if (s_st.bt_on) {
            bt_send(b, n);
            s_st.nmea_bt++;
        }
        break;
    case LINK_NMEA_BT_LOW:
        if (s_st.bt_on) {
            bt_low(b, n, (h.flags & LINK_NMEA_SKIP) != 0);
            s_st.nmea_bt++;
        }
        break;
    case LINK_NMEA_UDP:
        udp_broadcast(h.port, (const uint8_t *)b, n);
        break;
    default:
        break;
    }
}

/* ---- messages ------------------------------------------------------------ */

void co_svc_init(link_t *l)
{
    s_l = l;
    link_blob_rx_init(&s_set_rx, s_set_buf, sizeof s_set_buf);
    eth_init(rtcm_from_eth); /* the W5500 starts once the settings say fitted */
}

void co_svc_on_msg(const link_msg_t *m)
{
    switch (m->type) {
    case LINK_MSG_SETTINGS_ALL:
        if (link_blob_rx_piece(&s_set_rx, m->data, m->len) == 1) {
            if (s_set_rx.total == sizeof s_set) {
                memcpy(&s_set, s_set_buf, sizeof s_set);
                s_set_new = true;
            } else {
                printf("[co] settings of %u bytes, %u expected: main unit on another build?\n",
                       (unsigned)s_set_rx.total, (unsigned)sizeof s_set);
            }
        }
        break;
    case LINK_MSG_FIX:
        if (m->len == sizeof(ntrip_fix_t) && s_st.ntrip_on) {
            ntrip_fix_t f;
            memcpy(&f, m->data, sizeof f);
            ntrip_client_set_fix(&f);
        }
        break;
    case LINK_MSG_BT_START:
        s_bt_start = true;
        break;
    case LINK_MSG_NMEA_OUT:
        on_nmea(m);
        break;
    default:
        break;
    }
}

void co_svc_on_peer_new(void)
{
    link_blob_rx_init(&s_set_rx, s_set_buf, sizeof s_set_buf);
}

void co_svc_poll(link_t *l, uint64_t now)
{
    if (s_set_new) {
        s_set_new = false;
        s_st.settings = true;
        co_web_status_t ws;
        co_web_get_status(&ws);
        if (!s_st.ntrip_on && ws.web_ok) { /* the client needs lwIP */
            ntrip_client_init(rtcm_from_ntrip);
            ntrip_client_set_room(ntrip_room);
            s_st.ntrip_on = true;
        }
        if (s_st.ntrip_on) {
            ntrip_client_apply(&s_set, now);
        }
        co_front_apply(&s_set); /* the network console */
        eth_apply_settings(&s_set); /* the W5500: fitted, addresses */
        co_ntp_enable(s_set.ntp_server != 0);
    }
    if (s_bt_start && !s_st.bt_on) {
        s_bt_start = false;
        uint64_t t = time_us_64();
        s_st.bt_on = radio_init() && bt_init(rtcm_from_bt);
        printf("[co] Bluetooth LE (NUS) %s in %lu ms\n", s_st.bt_on ? "started" : "failed",
               (unsigned long)((time_us_64() - t) / 1000u));
    }
    if (s_st.ntrip_on) {
        ntrip_client_poll(now);
    }
    if (s_st.bt_on) {
        bt_poll(now);
    }
    eth_poll(now);
    if (now - s_status_at >= STATUS_PERIOD_US && link_ready(l)) {
        s_status_at = now;
        ntrip_client_snap_t sn;
        ntrip_client_snap(&sn, now);
        link_send_dgram(l, LINK_MSG_NTRIP_STATUS, &sn, sizeof sn);
        eth_status_t es;
        eth_get_status(&es, now);
        link_send_dgram(l, LINK_MSG_ETH_STATUS, &es, sizeof es);
        if (s_st.bt_on) {
            bt_status_t b;
            bt_get_status(&b, now);
            link_send_dgram(l, LINK_MSG_BT_STATUS, &b, sizeof b);
        }
    }
}

void co_svc_get_status(co_svc_status_t *s) { *s = s_st; }
