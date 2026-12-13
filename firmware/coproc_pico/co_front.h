/*
 * The coprocessor's Phase 3 services (plans/coprocessor-split.md): the
 * front camera unit's UDP port and the network console, for the main
 * unit's svc_link.c / console_link.c.
 *
 * - UDP APP_ETH_FRONT_PORT: every datagram is stamped in the lwIP receive
 *   callback, converted to main-unit time through the sync line's fit
 *   (link_co_to_main()) and sent on as LINK_MSG_UDP_RX. Datagrams from the
 *   main unit (LINK_MSG_UDP_TX) leave from that port; for a time request
 *   the send time goes back (LINK_MSG_UDP_STAMP), so the front unit's clock
 *   sync measures the radio path, not the link.
 * - The network console: app/net_console.c's TCP server here, its bytes on
 *   the CONSOLE stream in both directions, each paced by the other end's
 *   room; a new client as LINK_MSG_CONSOLE_NEW, the status once a second.
 */
#ifndef CO_FRONT_H
#define CO_FRONT_H

#include <stdbool.h>
#include <stdint.h>

#include "link.h"
#include "settings.h"

typedef struct {
    uint32_t udp_rx, udp_rx_dropped, udp_rx_unstamped;
    uint32_t udp_tx, udp_tx_errors, stamps;
    uint32_t console_out, console_in;
    uint32_t eth_rx, eth_tx;        /* of those, over the W5500 */
} co_front_status_t;

/* After co_web_init(); lwip: lwIP runs. */
void co_front_init(bool lwip);
void co_front_apply(const settings_t *s);
void co_front_on_msg(const link_msg_t *m);
void co_front_on_peer_new(void);
void co_front_poll(link_t *l, uint64_t now_us);
void co_front_get_status(co_front_status_t *s);

#endif
