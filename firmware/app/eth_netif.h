/*
 * The W5500 as an lwIP network interface: raw Ethernet frames on socket 0
 * in MACRAW mode, lwIP NO_SYS polled from the core 0 main loop
 * (plans/pico-variants-and-options.md, "The web page over the W5500").
 *
 * Built with cmake -DETH_STACK=lwip (the default on a plain Pico 2). eth.c
 * still owns the chip (init, retry, PHY link); it opens MACRAW instead of
 * its UDP sockets and calls these functions. The pattern follows WIZnet's
 * lwIP port for the W5500-EVB-Pico2 (WIZnet-PICO-LWIP-C,
 * port/lwip/w5x00_lwip.c), written here on our register driver.
 *
 * Core 0 only, not thread safe; never together with the CYW43's lwIP in
 * one build (yet).
 */
#ifndef ETH_NETIF_H
#define ETH_NETIF_H

#include <stdbool.h>
#include <stdint.h>

#include "w5500.h"

struct netif;

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t rx_frames;
    uint32_t tx_frames;
    uint32_t rx_dropped;  /* no pbuf, a bad frame from the chip, or a read error */
    uint32_t tx_errors;   /* the chip took no frame */
} eth_netif_stats_t;

/* lwIP up, once (lwip_init()). */
void eth_netif_init(void);

/* The netif on chip w (MACRAW already open) with these addresses. Again with
 * new addresses or after the chip was started over. */
void eth_netif_start(w5500_t *w, const uint8_t mac[6], const uint8_t ip[4], const uint8_t mask[4],
                     const uint8_t gw[4]);

/* The netif down (chip off or gone); frames are no longer sent to it. */
void eth_netif_stop(void);

/* PHY link state into lwIP (ARP and the link callbacks). */
void eth_netif_set_link(bool up);

/* Drains received frames into lwIP (up to a few per call) and runs lwIP's
 * timers. True if anything was done. */
bool eth_netif_poll(void);

void eth_netif_get_stats(eth_netif_stats_t *st);

/* The netif once eth.c has started it (for mDNS in web.c), else NULL. */
struct netif *eth_netif_get(void);

#ifdef __cplusplus
}
#endif

#endif /* ETH_NETIF_H */
