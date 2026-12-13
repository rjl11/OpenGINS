/*
 * The NTRIP client's transport over the W5500's own TCP/IP stack, for a
 * Pico 2 W whose W5500 runs its hardware sockets (ETH_STACK=sockets,
 * plans/ntrip-client.md, Phase 3). ntrip_net_lwip.c hands its calls here
 * while the client runs on Ethernet; the calls mirror ntrip_net.h.
 *
 * One socket (eth.h, ETH_NTRIP_SOCK): first UDP for the caster's A record
 * from the DNS server in the settings (core/dns_query.h; skipped for a
 * dotted address), then TCP to the caster. Received bytes are read out of
 * the chip only as the client takes them (a 1 KB staging buffer), so a
 * caster that sends faster than COM1 takes is slowed by the chip's TCP
 * window, as with lwIP. Core 0 only.
 */
#ifndef NTRIP_NET_W5500_H
#define NTRIP_NET_W5500_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "app_config.h"
#include "ntrip_net.h"

/* Built where the W5500 is driven by its own sockets and the CYW43's lwIP
 * carries the Wi-Fi: a Pico 2 W with ETH_STACK=sockets. */
#ifndef NTRIP_NET_HAS_W5500 /* the network coprocessor sets 0 */
#define NTRIP_NET_HAS_W5500 (APP_BOARD_HAS_WIFI && !APP_ETH_LWIP)
#endif

#if NTRIP_NET_HAS_W5500
bool ntrip_w5500_ready(void);
bool ntrip_w5500_open(const char *host, uint16_t port);
void ntrip_w5500_close(void);
bool ntrip_w5500_send(const void *data, size_t len);
ntrip_net_ev_t ntrip_w5500_event(ntrip_net_err_t *why);
size_t ntrip_w5500_peek(const uint8_t **p);
void ntrip_w5500_consume(size_t n);
uint32_t ntrip_w5500_held(void);
void ntrip_w5500_set_dns(const uint8_t ip[4]);
#endif

#endif /* NTRIP_NET_W5500_H */
