/*
 * eth.h on the main unit of the split (APP_ROLE=main, plans/coprocessor-
 * split.md): the W5500 is on the network coprocessor (its app/eth.c, on
 * SPI1), and the main unit's GP16-21 carry the link. Here eth.h only
 * reports the coprocessor's W5500 (LINK_MSG_ETH_STATUS, svc_link.c) and
 * takes its RTCM (LINK_RTCM_ETH); $PAOGI and the NMEA stream go out on it
 * through svc_link_udp_send(), the front unit through FRONT_VIA_ETH
 * (svc_link.c). No W5500 driver in this image.
 */
#include "eth.h"

#include <string.h>

#include "pico/time.h"
#include "svc_link.h"

void eth_set_ntp(ntp_server_t *srv) { (void)srv; } /* the coprocessor's (co_ntp.c) */

void eth_init(eth_rtcm_out_fn rtcm_out) { svc_link_set_rtcm_out(LINK_RTCM_ETH, rtcm_out); }

void eth_apply_settings(const settings_t *s) { (void)s; } /* go whole to the coprocessor */

bool eth_poll(uint64_t now)
{
    (void)now;
    return false;
}

bool eth_up(void)
{
    eth_status_t st;
    return svc_link_eth_status(&st, time_us_64()) && st.state == ETH_UP;
}

struct w5500 *eth_w5500(void) { return NULL; }

uint32_t eth_setup_gen(void) { return 0; }

/* Sent once, through the coprocessor, to both its networks (svc_link.c). */
void eth_send_paogi(const char *line, size_t len)
{
    (void)line;
    (void)len;
}

void eth_send_nmea(const char *buf, size_t len, uint16_t port)
{
    (void)buf;
    (void)len;
    (void)port;
}

void eth_get_status(eth_status_t *st, uint64_t now)
{
    if (!svc_link_eth_status(st, now)) {
        memset(st, 0, sizeof *st);
        st->state = ETH_OFF;
        st->rtcm_age_ms = -1;
    }
}

const char *eth_state_name(eth_state_t s)
{
    switch (s) {
    case ETH_OFF:       return "off";
    case ETH_NOT_FOUND: return "not_found";
    case ETH_NO_LINK:   return "no_link";
    case ETH_UP:        return "up";
    default:            return "?";
    }
}
