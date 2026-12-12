/*
 * Wired Ethernet to AgOpenWeb / AgOpenGPS over a W5500 (drivers/w5500,
 * plans/ethernet-w5500-agopenweb.md).
 *
 *  - Socket 0: $PAOGI out, one sentence per datagram, to the subnet
 *    broadcast on APP_ETH_PAOGI_PORT (AgOpenWeb's module port 9999). The
 *    sentence is the one main.c also sends on USB (core/paogi.h).
 *  - Socket 1: RTCM in on APP_ETH_RTCM_PORT (2233), unicast and broadcast,
 *    from AgOpenWeb's NTRIP client. The datagrams are pieces of the stream,
 *    so frames are put back together and CRC-checked (core/rtcm_frame.h);
 *    each good frame goes to the rtcm_out callback, which passes it through
 *    the correction-source arbiter (core/rtcm_src.h) to the receiver's COM1.
 *  - Socket 2: the front camera unit on APP_ETH_FRONT_PORT (5800,
 *    plans/front-camera-unit.md), the via FRONT_VIA_ETH of core/front_link.h:
 *    each datagram goes to front_link_rx() with its arrival time, and
 *    front_link sends through this socket (unit settings and the discovery
 *    beacon to the subnet broadcast, clock sync requests to the unit).
 *  - Socket 3: AgOpenGPS / AgOpenWeb module PGNs on UDP 8888 (core/aog_pgn.h):
 *    the scan request is answered to 255.255.255.255:9999, so a scan also
 *    finds the unit on another subnet; the hello to the subnet broadcast.
 *  - Socket 4: NMEA out (settings_t.nmea_eth), one datagram per epoch
 *    (GGA, RMC, GST) to the subnet broadcast on the port in the settings.
 *  - Socket 5: the NTP server on UDP 123 (core/ntp_server.h,
 *    plans/ntp-server.md), once eth_set_ntp() gave it the server. Each
 *    request is timed by the W5500's INTn edge when that is unambiguous
 *    (w5500_udp_recv_int()), else by its read; the reply's transmit time is
 *    taken just before it is written to the chip. With lwIP
 *    (ETH_STACK=lwip) it is a UDP PCB, timed by its frame's read.
 *  - Socket 6 (ETH_STACK=sockets): the NTRIP client's DNS query (UDP), then
 *    its TCP connection to the caster (app/ntrip_net_w5500.c,
 *    plans/ntrip-client.md, Phase 3), driven by that module through
 *    eth_w5500(). With lwIP the client uses an lwIP TCP PCB instead.
 *  - Link up/down from the W5500 PHY; the MAC comes from the RP2350's
 *    unique ID with the locally administered bit set.
 *
 * Fitted or not, and the IPv4 addresses, are web settings applied live
 * (settings.h, eth_*). Not fitted: the pins are left alone. Fitted but no
 * chip answering: retried every few seconds.
 *
 * Core 0 only.
 */
#ifndef ETH_H
#define ETH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ntp_server.h"
#include "settings.h"

typedef enum {
    ETH_OFF = 0,     /* not fitted (web setting)                   */
    ETH_NOT_FOUND,   /* fitted, but the W5500 doesn't answer       */
    ETH_NO_LINK,     /* chip found, no cable / switch              */
    ETH_UP           /* link up, sockets open                      */
} eth_state_t;

/* What became of an RTCM frame handed to rtcm_out. */
typedef enum {
    ETH_RTCM_FORWARDED = 0,  /* queued for the receiver's COM1                  */
    ETH_RTCM_NOT_SELECTED,   /* another correction source is active (rtcm_src.h) */
    ETH_RTCM_REFUSED         /* selected, but the receiver driver refused it     */
} eth_rtcm_result_t;

/* Takes one whole RTCM frame. */
typedef eth_rtcm_result_t (*eth_rtcm_out_fn)(const uint8_t *frame, size_t len);
typedef struct {
    eth_state_t state;
    uint8_t  mac[6];
    uint8_t  ip[4];
    bool     mbps100, full_duplex;
    uint32_t link_ups;          /* link up events since boot              */
    uint32_t spi_hz;

    uint32_t paogi_sent;        /* datagrams queued in the chip           */
    uint32_t paogi_errors;      /* refused: busy, no space, ARP timeout   */
    uint32_t nmea_sent;         /* NMEA datagrams (settings_t.nmea_eth)   */
    uint32_t nmea_errors;

    uint32_t rtcm_datagrams;
    uint32_t rtcm_bytes;
    uint32_t rtcm_frames;       /* good frames                            */
    uint32_t rtcm_crc_errors;
    uint32_t rtcm_forwarded;    /* queued for COM1                        */
    uint32_t rtcm_dropped;      /* not selected: another source is active */
    uint32_t rtcm_refused;      /* selected, refused by the receiver      */
    int32_t  rtcm_age_ms;       /* since the last datagram, -1 = none yet */
    uint8_t  rtcm_src_ip[4];
    unsigned rtcm_last_type;    /* message number of the last good frame  */

    uint32_t front_datagrams;   /* to the front unit's port (core/front_link.h) */

    uint32_t aog_scans;         /* scan requests answered                 */
    uint32_t aog_hellos;        /* hellos answered                        */

    uint32_t rx_queue_full;     /* lwIP: datagrams dropped, a channel's queue full */

    uint32_t ntp_datagrams;     /* to UDP 123                             */
    uint32_t ntp_int_stamps;    /* of those, timed by the INTn edge       */
    uint32_t ntp_send_errors;
} eth_status_t;

/* The NTP server to answer on UDP 123 (core/ntp_server.h); NULL: none. Set
 * before the first eth_poll(). */
void eth_set_ntp(ntp_server_t *srv);

/* Also adds the W5500 as the front unit's via FRONT_VIA_ETH (front_link.h). */
void eth_init(eth_rtcm_out_fn rtcm_out);

/* The settings in use, at boot and after every change. */
void eth_apply_settings(const settings_t *s);

/* Every pass of the core 0 loop. Returns true if it did work. */
bool eth_poll(uint64_t now);

/* Link up and the $PAOGI socket open. */
bool eth_up(void);

/* The W5500 socket the NTRIP client may use (ETH_STACK=sockets). */
#define ETH_NTRIP_SOCK 6u

struct w5500;
/* The chip, for the NTRIP client's socket ETH_NTRIP_SOCK and the network
 * console's (NET_CONSOLE_W5500_SOCK, net_console.h) only, while
 * eth_up() and driven through its own sockets (ETH_STACK=sockets); else
 * NULL. Setting the chip up again (new addresses, a reset) closes that
 * socket. */
struct w5500 *eth_w5500(void);

/* Bumped each time the chip is set up again (reset, new addresses): a
 * connection on ETH_NTRIP_SOCK from an earlier one is gone. */
uint32_t eth_setup_gen(void);

/* One whole $PAOGI line (with CR LF) as one datagram. */
void eth_send_paogi(const char *line, size_t len);

/* One epoch's NMEA sentences (each with CR LF) as one datagram to the
 * subnet broadcast on port (settings_t.nmea_eth_port), from
 * APP_NMEA_ETH_PORT. */
void eth_send_nmea(const char *buf, size_t len, uint16_t port);

void eth_get_status(eth_status_t *st, uint64_t now);

const char *eth_state_name(eth_state_t s);

#endif /* ETH_H */
