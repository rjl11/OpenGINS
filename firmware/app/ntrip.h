/*
 * The NTRIP client on the Pico (plans/ntrip-client.md): core/ntrip_proto.h's
 * session over ntrip_net.h's TCP transport. Its body is framed by
 * core/rtcm_frame.h and each whole frame offered to the caller's output (the
 * correction-source arbiter, source "ntrip", then the receiver's COM1),
 * only as fast as COM1's TX ring has room (backpressure through TCP).
 *
 * Core 0, main loop. Built with the web server (lwIP): APP_NTRIP_BUILT.
 *
 * With the network coprocessor (plans/coprocessor-split.md, Phase 2) the
 * client (ntrip.c) runs on the coprocessor and the main unit links
 * app/svc_link.c, which implements these calls over the link: the settings
 * and the fix go there, RTCM and a status snapshot (ntrip_client_snap_t)
 * come back. ntrip_view.c prints and writes the snapshot on both.
 */
#ifndef NTRIP_H
#define NTRIP_H

#include <stdbool.h>
#include <stdint.h>

#include "eth.h"        /* eth_rtcm_out_fn */
#include "settings.h"
#include "um980_bin.h"  /* um980_nav_t */
#include "web/jsonw.h"

/* The GGA's fix, as kept for the caster (also on the link: LINK_MSG_FIX). */
typedef struct __attribute__((packed)) {
    double  utc_s, lat, lon, hgt;
    float   und, hdop;
    int32_t quality, n_sv;
} ntrip_fix_t;

/* What the status shows of the client, taken at one moment: times are ages,
 * so it can cross to another board (LINK_MSG_NTRIP_STATUS). */
typedef struct __attribute__((packed)) {
    uint8_t  running;       /* ntrip_client_init() done                    */
    uint8_t  state;         /* ntrip_state_t                               */
    uint8_t  last_cat;      /* ntrip_cat_t                                 */
    uint8_t  version;
    uint8_t  chunked;
    uint8_t  raw_tcp;
    uint16_t port;
    uint32_t connects, streams, frames, gga_sent;
    uint64_t bytes;
    int32_t  data_age_ms;   /* -1: none this stream                        */
    int32_t  retry_in_s;    /* in WAIT                                     */
    uint32_t forwarded, not_selected, refused, crc_errors, skipped, held_max, tx_waits;
    char     net[48];
    char     host[64];
    char     mount[48];
    char     message[160];
    char     first_line[64];
} ntrip_client_snap_t;

/* Once, after web_init() succeeded (lwIP runs). */
void ntrip_client_init(eth_rtcm_out_fn out);

/* The web settings (ntrip_*), at boot and on every save. */
void ntrip_client_apply(const settings_t *s, uint64_t now);

/* Main loop. True if it did any work. */
bool ntrip_client_poll(uint64_t now);

/* Each receiver epoch, for the GGA sent to the caster: the fix, its GGA
 * quality (0 = none) and HDOP. */
void ntrip_client_note_fix(const um980_nav_t *n, int quality, float hdop);

/* The USB status line ("NTRIP ..."), only while the client is on. */
void ntrip_client_print(uint64_t now);

/* "ntrip": {...} in /status.json. */
void ntrip_client_json(jw_t *w, uint64_t now);

/* ntrip.c only (where the client runs): the fix as it is kept, the
 * snapshot, and the room for RTCM bytes (by default COM1's TX ring,
 * gnss_rx_tx_free(); the coprocessor's is its link credit). */
void ntrip_client_set_fix(const ntrip_fix_t *f);
void ntrip_client_snap(ntrip_client_snap_t *s, uint64_t now);
void ntrip_client_set_room(size_t (*room)(void));

/* ntrip_view.c, on both boards. */
bool ntrip_fix_from_nav(const um980_nav_t *n, int quality, float hdop, ntrip_fix_t *f);
void ntrip_snap_print(const ntrip_client_snap_t *s);
void ntrip_snap_json(jw_t *w, const ntrip_client_snap_t *s); /* NULL: not running */

#endif /* NTRIP_H */
