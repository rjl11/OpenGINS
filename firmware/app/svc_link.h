/*
 * The main unit's end of the coprocessor's network services
 * (plans/coprocessor-split.md, Phase 2; APP_ROLE=main only). svc_link.c
 * implements ntrip.h's client calls and bt_nus.h over the link, so main.c
 * keeps calling them as on a one-board unit:
 *
 * - RTCM from the coprocessor's NTRIP client and Bluetooth arrives on the
 *   RTCM stream (LINK_MSG_RTCM_IN), is framed here per source and offered
 *   to the callbacks given to ntrip_client_init() / bt_init(). The stream's
 *   credit is COM1's TX room, so the coprocessor (and through TCP the
 *   caster) is held back as COM1 fills.
 * - The settings go whole (LINK_MSG_SETTINGS_ALL) at ntrip_client_apply()
 *   and at every new session; the GGA fix as LINK_MSG_FIX.
 * - NMEA to Bluetooth and to UDP (the $PAOGI and NMEA broadcasts) go as
 *   LINK_MSG_NMEA_OUT datagrams.
 * - The NTRIP and Bluetooth status come back once a second.
 * - Phase 3: the front unit's UDP (core/front_link.h's Wi-Fi via): its
 *   datagrams arrive stamped in this board's time by the coprocessor (the
 *   sync line's fit), and a time request's send time comes back after it
 *   went out (front_link_sync_sent()). The network console's bytes:
 *   console_link.c.
 *
 * web_link.c owns the link and passes the messages and events on.
 */
#ifndef SVC_LINK_H
#define SVC_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "link.h"
#include "link_msg.h"
#include "eth.h"

/* Once, after front_link_init(): the coprocessor as the front unit's via. */
void svc_link_front_init(void);

void svc_link_on_msg(const link_msg_t *m);
void svc_link_on_peer_new(void);
void svc_link_poll(link_t *l, uint64_t now);

/* An RTCM source on the coprocessor (LINK_RTCM_*): its reframed frames go
 * to out (rtcm_src's input for that source). */
void svc_link_set_rtcm_out(unsigned src, eth_rtcm_out_fn out);

/* The coprocessor's W5500 (LINK_MSG_ETH_STATUS), if one came in the last
 * 3 s. */
bool svc_link_eth_status(eth_status_t *s, uint64_t now);

/* One nav epoch for the coprocessor's NTP server (gnss_time_epoch()'s
 * inputs; co_ntp.h). */
void svc_link_gnss_epoch(uint16_t week, uint32_t tow_ms, uint64_t t_valid_us, bool from_pps, bool solution,
                         int leap_s);

/* The coprocessor's NTP status (LINK_MSG_NTP_STATUS), if one came in the
 * last 3 s. */
bool svc_link_ntp_status(link_ntp_status_t *s, uint64_t now);

/* The coprocessor has a network (station or AP) for the UDP broadcasts. */
bool svc_link_udp_up(void);

/* One datagram to the subnet broadcast, port; false if not queued. */
bool svc_link_udp_send(uint16_t port, const char *buf, size_t len);

/* console_link.c: net_console.h over the link. */
void console_link_on_msg(const link_msg_t *m);
void console_link_on_peer_new(void);
void console_link_poll(link_t *l);

#endif
