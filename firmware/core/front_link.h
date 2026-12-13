/*
 * The front camera unit's UDP link on core 0 (plans/front-camera-unit.md,
 * "Link"), independent of the network it comes over: the W5500 (eth.c) or
 * the Pico 2 W's Wi-Fi (front_wifi.c). Each network is a "via" that hands
 * its datagrams on UDP APP_ETH_FRONT_PORT to front_link_rx() and sends for
 * this module through its send function.
 *
 *  - Adoption: the first sender of a unit -> Pico message (flow, camera
 *    velocity, IMU batch, time reply) on any via is the unit. Another
 *    sender is ignored while it still sends; once the unit has been silent
 *    for FRONT_LINK_GONE_US the next one is taken (a restarted unit, or one
 *    that got a new address from DHCP). Pico -> unit messages (another
 *    Pico's beacon) never adopt.
 *  - Discovery: while there is no unit, FLOW_MSG_UNIT_CFG goes once a
 *    second to the subnet broadcast of every via that is up. The unit
 *    (flow --udp auto) listens on the same port and takes the sender as
 *    its Pico, so neither side needs to know the other's address: it works
 *    on a DHCP network, on the Pico's AP and on the static Ethernet subnet.
 *  - Once adopted: the clock sync requests (core/clock_sync.h) and the unit
 *    settings, unicast to the unit on its via.
 *
 * Plain C, no SDK calls: host-tested in firmware/tools/test_front_link.c.
 */
#ifndef FRONT_LINK_H
#define FRONT_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "flow_link.h"

#define FRONT_LINK_GONE_US      5000000u /* no datagram this long: the unit is gone */
#define FRONT_LINK_CFG_PERIOD_US 1000000u /* unit settings, and the beacon        */

typedef enum { FRONT_VIA_NONE = 0, FRONT_VIA_ETH, FRONT_VIA_WIFI, FRONT_VIA_COUNT } front_via_t;

typedef enum {
    FRONT_TX_SENT,    /* handed to the network                          */
    FRONT_TX_BUSY,    /* the previous datagram is still going out: retry */
    FRONT_TX_FAILED,  /* nothing went out                               */
} front_tx_t;

/* Sends one datagram on the via: to ip:port, or with ip NULL to the subnet
 * broadcast on port. *t_sent gets the send time for the clock sync (as
 * near the wire as the via can tell). */
typedef front_tx_t (*front_send_fn)(const uint8_t ip[4], uint16_t port, const void *data, size_t len,
                                    uint64_t *t_sent);
/* True while the via can send (link up, an address). */
typedef bool (*front_up_fn)(void);
/* Takes one checked flow_link message from the unit (field_io_link_frame()). */
typedef bool (*front_flow_in_fn)(uint8_t type, const uint8_t *payload, size_t len, uint64_t t_arrival_us);

typedef struct {
    front_via_t via;            /* the unit's, FRONT_VIA_NONE before the first */
    uint8_t  ip[4];
    uint16_t port;
    uint32_t datagrams;         /* from the unit                             */
    uint32_t rejected;          /* not a flow_link frame, or not usable      */
    uint32_t other;             /* from a second sender, ignored             */
    int32_t  age_ms;            /* since the unit's last datagram, -1 = none */
    uint32_t adoptions;         /* units taken (first one, restarts, moves)  */

    bool     sync_valid;
    double   sync_offset_us;    /* Pico - unit clock                         */
    float    sync_drift_ppm;
    uint32_t sync_rtt_min_us;
    float    sync_resid_us;
    uint32_t sync_used, sync_requests, sync_replies, sync_timeouts, sync_resets;
    uint32_t sync_send_errors;  /* requests the via did not send             */
    uint32_t unit_cfg_sent;     /* FLOW_MSG_UNIT_CFG to the unit             */
    uint32_t beacons;           /* FLOW_MSG_UNIT_CFG broadcasts, no unit yet */
} front_link_status_t;

/* Starts over with no unit; the vias already added are kept. */
void front_link_init(front_flow_in_fn flow_in);

/* A network the unit can come over, at any time; send NULL removes it. */
void front_link_set_via(front_via_t via, front_send_fn send, front_up_fn up);

/* The unit settings to send (settings_unit_cfg()); seq is filled here. */
void front_link_set_unit_cfg(const flow_msg_unit_cfg_t *cfg);

/* One datagram that came to APP_ETH_FRONT_PORT on via, with its arrival. */
void front_link_rx(front_via_t via, const uint8_t ip[4], uint16_t port, const uint8_t *buf, size_t n,
                   uint64_t t_rx);

/* Requests, settings and beacons when due; true if it sent something. */
bool front_link_poll(uint64_t now);

/* True while a time reply is due: the via should read its datagrams on every
 * pass, so the reply's arrival time is close. */
bool front_link_sync_pending(uint64_t now);

/* The time request seq left at t_sent (Pico time), known only after the
 * via's send returned (the network coprocessor's stamp). */
void front_link_sync_sent(uint32_t seq, uint64_t t_sent);

/* The unit's low 32 bits of time on the Pico clock (flow_nav_clock_fn). */
bool front_link_clock(void *ctx, uint32_t unit_us, uint64_t now, uint64_t *pico_us);

void front_link_get_status(front_link_status_t *st, uint64_t now);

const char *front_via_name(front_via_t via);

#endif
