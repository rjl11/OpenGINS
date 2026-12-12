/*
 * The network console's transport (plans/network-serial-port.md): a TCP
 * server, one client at a time, carrying the same stream as the USB port.
 * usb_log.c decides what goes out (text, log records, NMEA) and reads the
 * commands and RTCM; this module only moves bytes.
 *
 * Listens on settings_t.net_console_port while settings_t.net_console is
 * on:
 *   - lwIP (web builds, once lwIP runs): the Wi-Fi station and AP on a
 *     Pico 2 W, the W5500's lwIP netif on a plain Pico 2;
 *   - the W5500's own socket NET_CONSOLE_W5500_SOCK on a Pico 2 W with
 *     ETH_STACK=sockets, while Ethernet is up.
 * A new connection, on either, replaces the client there was (a phone that
 * left Wi-Fi sends no FIN). Raw TCP, no Telnet negotiation, no
 * authentication (like the web page).
 *
 * Core 0 only; lwIP's callbacks only queue, the main loop does the rest.
 */
#ifndef NET_CONSOLE_H
#define NET_CONSOLE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "settings.h"

#define NET_CONSOLE_W5500_SOCK 7u

typedef struct {
    bool enabled;          /* settings: on, with a port               */
    uint16_t port;
    bool lwip, w5500;      /* listening on lwIP / on the W5500 socket */
    bool connected;
    const char *via;       /* "wifi", "ethernet" or "" (no client)    */
    uint8_t peer[4];
    uint16_t peer_port;
    uint32_t connected_s;  /* this client's time on                   */
    uint32_t clients;      /* accepted since boot                     */
    uint32_t replaced;     /* closed because a newer client came      */
    uint32_t bytes_out, bytes_in; /* since boot                       */
    uint32_t out_per_s;    /* last full second                        */
} net_console_status_t;

/* At boot. lwip: lwIP runs (the web server started). */
void net_console_init(bool lwip);
/* The settings in use, at boot and after every change (live). */
void net_console_apply(const settings_t *s);
/* Every pass of the core 0 loop. Returns true if it did work. */
bool net_console_poll(uint64_t now);

/* A client is connected. */
bool net_console_connected(void);
/* True once for each new client (usb_log.c sends it the start of the
 * stream: the text history, or a START record while logging). */
bool net_console_take_new(void);

/* Bytes net_console_write() takes now without waiting. */
uint32_t net_console_room(void);
/* Queues up to len bytes; returns how many were taken. */
uint32_t net_console_write(const void *data, uint32_t len);
/* Received bytes, up to cap; 0 if none. */
uint32_t net_console_read(void *buf, uint32_t cap);

void net_console_status(net_console_status_t *out, uint64_t now);

#endif /* NET_CONSOLE_H */
