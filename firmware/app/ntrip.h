/*
 * The NTRIP client on the Pico (plans/ntrip-client.md): core/ntrip_proto.h's
 * session over ntrip_net.h's TCP transport. Its body is framed by
 * core/rtcm_frame.h and each whole frame offered to the caller's output (the
 * correction-source arbiter, source "ntrip", then the receiver's COM1),
 * only as fast as COM1's TX ring has room (backpressure through TCP).
 *
 * Core 0, main loop. Built with the web server (lwIP): APP_NTRIP_BUILT.
 */
#ifndef NTRIP_H
#define NTRIP_H

#include <stdbool.h>
#include <stdint.h>

#include "eth.h"        /* eth_rtcm_out_fn */
#include "settings.h"
#include "um980_bin.h"  /* um980_nav_t */
#include "web/jsonw.h"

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

#endif /* NTRIP_H */
