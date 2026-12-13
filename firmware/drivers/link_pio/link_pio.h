/*
 * The main unit's UART to the network coprocessor (plans/coprocessor-split.md,
 * "Choice: UART at 4 MBaud with RTS/CTS"): two PIO state machines, DMA both
 * ways, hardware-paced CTS and RTS driven from the receive ring's fill level.
 *
 * Receive: one DMA channel with an endless transfer count copies every byte
 * into a ring (as drivers/uart_dma). RTS goes high (stop) when the ring is
 * half full and low again below a quarter, from link_pio_rx_peek().
 * Transmit: one DMA transfer per block from the caller's buffer, which must
 * stay untouched until link_pio_tx_busy() is false. CTS high holds the
 * state machine between bytes, so a silent or missing coprocessor stalls the
 * block, never core 0.
 *
 * Runs on core 0. Not thread safe. No interrupt.
 */
#ifndef LINK_PIO_H
#define LINK_PIO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hardware/pio.h"

typedef struct {
    PIO      pio_tx, pio_rx;
    uint     sm_tx, sm_rx;
    int      dma_rx, dma_tx;
    uint8_t *rx_buf;        /* aligned to its own size                  */
    uint32_t rx_mask;
    uint32_t rx_rd;         /* read index                               */
    uint32_t rx_count;      /* DMA bytes at the last peek               */
    uint32_t rx_unread;     /* bytes between rx_rd and the DMA          */
    uint32_t rx_overflows;  /* the ring was lapped (RTS came too late)  */
    uint32_t rts_stops;     /* times RTS went high                      */
    bool     rts_stopped;
    uint     rts_pin;
    uint     cts_pin;
} link_pio_t;

/* rx_buf: 2^rx_bits bytes, aligned to that size. Returns false if no state
 * machine, program space or DMA channel is free. */
bool link_pio_init(link_pio_t *u, uint tx_pin, uint rx_pin, uint cts_pin, uint rts_pin,
                   uint baud, uint8_t *rx_buf, unsigned rx_bits);

/* The received bytes up to the ring's end: *p and the count (0 if none).
 * Also drives RTS. Consume them with link_pio_rx_consume(). */
size_t link_pio_rx_peek(link_pio_t *u, const uint8_t **p);
void link_pio_rx_consume(link_pio_t *u, size_t n);

/* Starts sending n bytes from p by DMA. Only when link_pio_tx_busy() is false. */
void link_pio_tx_start(link_pio_t *u, const uint8_t *p, size_t n);

/* The DMA is still reading the last block (bytes may still be in the FIFO). */
bool link_pio_tx_busy(const link_pio_t *u);

/* The CTS pin's level: high = the peer can't take bytes (or isn't there). */
bool link_pio_cts_held(const link_pio_t *u);

#endif
