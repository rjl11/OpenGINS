/*
 * The NTRIP client's TCP transport (plans/ntrip-client.md, "Transport"):
 * one connection at a time, polled from the core 0 main loop by ntrip.c.
 *
 * ntrip_net_lwip.c: lwIP's raw TCP API, on the CYW43439's Wi-Fi station
 * (a Pico 2 W) or the W5500's lwIP netif (a plain Pico 2). Received bytes
 * stay in lwIP's pbufs until ntrip_net_consume(): only consumed bytes are
 * acknowledged (tcp_recved()), so a caster that sends faster than the
 * receiver's COM1 takes is slowed by TCP, not dropped.
 *
 * On a Pico 2 W the W5500 runs its own sockets (ETH_STACK=sockets), so
 * Ethernet goes through ntrip_net_w5500.c instead: ntrip_net_lwip.c hands
 * every call there while the session is on Ethernet. With auto a new
 * session takes the Wi-Fi station while it is joined, else the W5500; an
 * open one stays on its network until that goes down.
 */
#ifndef NTRIP_NET_H
#define NTRIP_NET_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ntrip_proto.h"

/* Which network, settings_t.ntrip_net. */
#define NTRIP_NET_AUTO     0
#define NTRIP_NET_WIFI     1
#define NTRIP_NET_ETHERNET 2

typedef enum {
    NTRIP_NET_EV_NONE = 0,
    NTRIP_NET_EV_CONNECTED,
    NTRIP_NET_EV_CLOSED,
} ntrip_net_ev_t;

/* Once lwIP runs (after web_init()). */
void ntrip_net_init(void);

/* A network this build can reach the caster on is up with an address
 * (which: NTRIP_NET_*). *name says which, or why none. */
bool ntrip_net_ready(unsigned which, const char **name);

/* Resolve host and connect, on the network ntrip_net_ready() last chose.
 * False if it could not start. */
bool ntrip_net_open(const char *host, uint16_t port);
/* Close (also while resolving or connecting); no event follows. */
void ntrip_net_close(void);
bool ntrip_net_send(const void *data, size_t len);

/* The next event, and for CLOSED why. */
ntrip_net_ev_t ntrip_net_event(ntrip_net_err_t *why);

/* Contiguous received bytes not yet consumed (*p), 0 if none. */
size_t ntrip_net_peek(const uint8_t **p);
/* n of them (at most what ntrip_net_peek() gave) are used: acknowledged. */
void ntrip_net_consume(size_t n);
/* Bytes received and not yet consumed. */
uint32_t ntrip_net_held(void);

/* The DNS server for the W5500's static address (lwIP on a plain Pico 2,
 * the chip's own sockets on a Pico 2 W); the Wi-Fi station takes its own
 * from DHCP. */
void ntrip_net_set_dns(const uint8_t ip[4]);

#endif /* NTRIP_NET_H */
