/*
 * The coprocessor's network services, Phase 2 (plans/coprocessor-split.md):
 * the NTRIP client (app/ntrip.c on this board's lwIP), Bluetooth LE to SW
 * Maps (app/bt/bt_nus.c) and the UDP broadcasts of $PAOGI and NMEA, for the
 * main unit's app/svc_link.c.
 *
 * - The main unit's whole settings_t (LINK_MSG_SETTINGS_ALL) configure the
 *   client; its fix (LINK_MSG_FIX) is the GGA.
 * - RTCM from the caster and from the phone goes to the main unit on the
 *   RTCM stream (LINK_MSG_RTCM_IN), only as far as its credit (COM1's room)
 *   reaches: the client reads no more from TCP than that.
 * - NMEA from the main unit to Bluetooth or a UDP broadcast.
 * - The client's snapshot and the Bluetooth status once a second.
 */
#ifndef CO_SVC_H
#define CO_SVC_H

#include <stdbool.h>
#include <stdint.h>

#include "link.h"

void co_svc_init(link_t *l);
void co_svc_on_msg(const link_msg_t *m);
void co_svc_on_peer_new(void);
void co_svc_poll(link_t *l, uint64_t now_us);

typedef struct {
    bool     settings;          /* the main unit's settings arrived */
    bool     ntrip_on;
    bool     bt_on;
    uint32_t rtcm_msgs;
    uint32_t rtcm_refused;      /* frames dropped: no credit         */
    uint32_t nmea_bt, nmea_udp;
    uint32_t udp_errors;
} co_svc_status_t;

void co_svc_get_status(co_svc_status_t *s);

#endif
