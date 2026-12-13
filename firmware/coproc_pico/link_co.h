/*
 * The coprocessor's end of the link on the Pico 2 W
 * (plans/coprocessor-split.md): core/link over UART0 at 4 MBaud, receive by
 * DMA into a ring (drivers/uart_dma), transmit by DMA, CTS in hardware and
 * RTS from the ring's fill level; the sync line's and the PPS's rising
 * edges stamped by a GPIO interrupt, and main-unit time fitted from the
 * SYNC messages (core/link/link_time.c).
 */
#ifndef LINK_CO_H
#define LINK_CO_H

#include <stdbool.h>
#include <stdint.h>

#include "link.h"
#include "link_msg.h"
#include "link_time.h"

typedef struct {
    uint32_t rx_overflows;  /* the ring was lapped                         */
    uint32_t uart_overruns; /* the UART FIFO overran (DMA too slow)        */
    uint32_t rts_stops;
    uint32_t sync_edges, sync_pairs, sync_unpaired;
    uint32_t pps_edges;
    link_time_report_t time;
    bool     time_valid;
} link_co_status_t;

bool link_co_init(void (*on_msg)(void *, const link_msg_t *),
                  void (*on_event)(void *, link_event_t), void *ctx);

/* Moves bytes both ways, runs the timers, the time fit, and sends the
 * TIME_REPORT once a second. Returns true if it did work. */
bool link_co_poll(uint64_t now_us);

link_t *link_co_link(void);

void link_co_get_status(link_co_status_t *s);

/* A time on this board's clock as main-unit time, from the sync line's
 * fit; false while there is no fit (Phase 3: the front unit's stamps). */
bool link_co_to_main(uint64_t co_us, uint64_t *main_us);

/* The PPS input (GP5): edges so far and the last edge's time, stamped in
 * the edge interrupt (the NTP server's, co_ntp.c). */
uint32_t link_co_pps_read(uint64_t *t_us);

#endif
