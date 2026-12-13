/*
 * The main unit's end of the link to the network coprocessor
 * (plans/coprocessor-split.md): core/link over drivers/link_pio, the sync
 * line, the PPS stamps and the coprocessor's reset.
 *
 * - At init the coprocessor is held in reset for 20 ms, so both ends start
 *   new sessions together; after that it is reset again when no frame came
 *   from it for 5 s (and then at most every 10 s).
 * - 10 times a second the sync line goes high with interrupts off around the
 *   time stamp, and a SYNC datagram carries that time.
 * - link_main_pps() forwards a PPS edge's main-unit stamp (PPS_STAMP).
 *
 * Polled from core 0's main loop; never waits on the coprocessor: a full or
 * silent link only refuses sends.
 */
#ifndef LINK_MAIN_H
#define LINK_MAIN_H

#include <stdbool.h>
#include <stdint.h>

#include "link.h"

typedef struct {
    bool     up;            /* a frame within LINK_PEER_TIMEOUT_US           */
    bool     ready;         /* sessions known both ways                      */
    bool     proto_match;
    uint32_t co_resets;     /* resets by the watchdog                        */
    uint32_t rx_overflows;  /* the PIO receive ring was lapped               */
    uint32_t rts_stops;
    bool     cts_held;
    uint32_t sync_count;
} link_main_status_t;

/* Starts the PIO UART and resets the coprocessor. on_msg / on_event as in
 * link_cfg_t (the session and HELLO are filled in here). Returns false if
 * the PIO or DMA resources are taken. */
bool link_main_init(void (*on_msg)(void *, const link_msg_t *),
                    void (*on_event)(void *, link_event_t), void *ctx);

/* Moves bytes both ways and runs the timers. Returns true if it did work. */
bool link_main_poll(uint64_t now_us);

/* The link, for link_send() / link_send_dgram() / link_set_rx_room(). */
link_t *link_main_link(void);

/* Sends a PPS edge's stamp (port_pps_read()) to the coprocessor. */
void link_main_pps(uint64_t edge_us, uint32_t count);

void link_main_get_status(link_main_status_t *s, uint64_t now_us);

#endif
