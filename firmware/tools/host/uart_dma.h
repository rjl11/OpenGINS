/* A host uart_dma_t with the Pico driver's fields and accessors, so the
 * driver headers that include uart_dma.h compile in the host tests. Only
 * the inline functions exist; a test that calls the others defines them. */
#ifndef UART_DMA_H
#define UART_DMA_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    void        *uart;
    int          dma_ch;
    uint8_t     *rx_buf;
    uint32_t     rx_mask;
    uint32_t     rx_rd;
    uint32_t     rx_wr;
    uint64_t     rx_snap_us;
    uint32_t     overruns;
    uint32_t     rx_count;
    uint32_t     rx_overflows;
    uint32_t     rx_resets;

    uint8_t     *tx_buf;
    uint32_t     tx_mask;
    uint32_t     tx_head;
    uint32_t     tx_tail;
    uint32_t     tx_dropped;
} uart_dma_t;

void uart_dma_set_baud(uart_dma_t *u, unsigned baud);
void uart_dma_poll(uart_dma_t *u);
uint64_t uart_dma_rx_snapshot(uart_dma_t *u);
void uart_dma_rx_flush(uart_dma_t *u);
bool uart_dma_write(uart_dma_t *u, const void *data, size_t len);
bool uart_dma_tx_idle(const uart_dma_t *u);

/* Bytes a uart_dma_write() can queue now (a write must fit whole). */
static inline size_t uart_dma_tx_free(const uart_dma_t *u)
{
    return u->tx_mask - ((u->tx_head - u->tx_tail) & u->tx_mask);
}

static inline int uart_dma_getc(uart_dma_t *u)
{
    if (u->rx_rd == u->rx_wr) {
        return -1;
    }
    uint8_t c = u->rx_buf[u->rx_rd];
    u->rx_rd = (u->rx_rd + 1u) & u->rx_mask;
    return c;
}

static inline bool uart_dma_rx_empty(const uart_dma_t *u) { return u->rx_rd == u->rx_wr; }
static inline uint64_t uart_dma_rx_time(const uart_dma_t *u) { return u->rx_snap_us; }

#endif
