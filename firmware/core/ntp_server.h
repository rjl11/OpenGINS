/*
 * The NTP server's packet logic (plans/ntp-server.md, "What it serves"):
 * NTPv4 client/server mode only, the time from core/gnss_time.h.
 *
 * - A request is at least NTP_PKT_LEN bytes with mode 3 (client) and
 *   version 1-4; anything else is dropped (no symmetric or broadcast mode,
 *   no mode 6 / 7 control queries). Extension fields and a MAC are ignored
 *   and the 48-byte reply carries none.
 * - Synced (gnss_time SYNC or HOLDOVER): LI 0, stratum 1, reference ID
 *   "GPS", root dispersion from the model's error bound. Otherwise LI 3,
 *   stratum 16, no reference ID, and the timestamps only if the model has a
 *   time at all (state LOST).
 * - A token bucket caps replies at NTP_RATE_PER_S (burst the same); past it
 *   a request gets the kiss-o'-death "RATE" (stratum 0) at most once per
 *   second overall, else nothing.
 *
 * The transport stamps the arrival as early as it can, calls
 * ntp_server_reply(), and calls ntp_server_stamp_tx() just before the send.
 * Server hold time between the two stamps doesn't matter to the client.
 *
 * Plain C, no SDK calls, core 0 only (not thread safe): host-tested in
 * firmware/tools/test_ntp_server.c.
 */
#ifndef NTP_SERVER_H
#define NTP_SERVER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "gnss_time.h"

#define NTP_PORT           123u
#define NTP_PKT_LEN        48u
#define NTP_RATE_PER_S     50u
#define NTP_POLL_MIN       4     /* 16 s     */
#define NTP_POLL_MAX       10    /* 17 min   */
#define NTP_PRECISION      (-20) /* ~1 us, the time_us_64() tick */
#define NTP_KISS_GAP_US    1000000u

typedef struct {
    const gnss_time_t *time;
    bool     enabled;    /* settings_t.ntp_server; off: every request dropped */
    uint64_t tokens;     /* replies x 1e6                       */
    uint64_t t_bucket;   /* last refill                         */
    bool     have_bucket;
    uint64_t t_kiss;     /* last RATE kiss                      */
    bool     kissed;

    uint32_t requests;   /* datagrams handed in                 */
    uint32_t replies;    /* synced replies                      */
    uint32_t unsynced;   /* replies with LI 3                   */
    uint32_t bad;        /* not a client request: dropped       */
    uint32_t kisses;     /* RATE kisses                         */
    uint32_t capped;     /* over the cap, nothing sent          */
    uint32_t off;        /* dropped while switched off          */
} ntp_server_t;

/* Starts switched on. */
void ntp_server_init(ntp_server_t *s, const gnss_time_t *time);

/* The web setting (settings_t.ntp_server), applied live. */
void ntp_server_enable(ntp_server_t *s, bool on);

/* One datagram that arrived at Pico time t_rx_us; now_us is the time it is
 * handled. True: send out[] (NTP_PKT_LEN bytes) back to its source, after
 * ntp_server_stamp_tx(). */
bool ntp_server_reply(ntp_server_t *s, const uint8_t *req, size_t len, uint64_t t_rx_us, uint64_t now_us,
                      uint8_t out[NTP_PKT_LEN]);

/* The transmit timestamp at Pico time t_tx_us, just before the send. Leaves
 * a kiss or a reply with no time as it is. */
void ntp_server_stamp_tx(const ntp_server_t *s, uint8_t out[NTP_PKT_LEN], uint64_t t_tx_us);

#endif
