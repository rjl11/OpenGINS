#include "link_pio.h"

#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "link_pio_uart.pio.h"

/* The endless RX transfer count, a multiple of every ring size. */
#define RX_DMA_COUNT (1u << 24)

bool link_pio_init(link_pio_t *u, uint tx_pin, uint rx_pin, uint cts_pin, uint rts_pin,
                   uint baud, uint8_t *rx_buf, unsigned rx_bits)
{
    *u = (link_pio_t){
        .rx_buf = rx_buf,
        .rx_mask = (1u << rx_bits) - 1u,
        .rts_pin = rts_pin,
        .cts_pin = cts_pin,
        .dma_rx = -1,
        .dma_tx = -1,
    };

    /* RTS low: we can take bytes. */
    gpio_init(rts_pin);
    gpio_put(rts_pin, 0);
    gpio_set_dir(rts_pin, GPIO_OUT);

    uint off_tx, off_rx;
    if (!pio_claim_free_sm_and_add_program_for_gpio_range(&link_uart_tx_program, &u->pio_tx,
                                                          &u->sm_tx, &off_tx, tx_pin, 1, true) ||
        !pio_claim_free_sm_and_add_program_for_gpio_range(&link_uart_rx_program, &u->pio_rx,
                                                          &u->sm_rx, &off_rx, rx_pin, 1, true)) {
        return false;
    }
    u->dma_rx = dma_claim_unused_channel(false);
    u->dma_tx = dma_claim_unused_channel(false);
    if (u->dma_rx < 0 || u->dma_tx < 0) {
        return false;
    }
    link_uart_tx_program_init(u->pio_tx, u->sm_tx, off_tx, tx_pin, cts_pin, baud);
    link_uart_rx_program_init(u->pio_rx, u->sm_rx, off_rx, rx_pin, baud);

    dma_channel_config c = dma_channel_get_default_config((uint)u->dma_rx);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_ring(&c, true, rx_bits);
    channel_config_set_dreq(&c, pio_get_dreq(u->pio_rx, u->sm_rx, false));
    const volatile uint8_t *src = (const volatile uint8_t *)&u->pio_rx->rxf[u->sm_rx] + 3;
    dma_channel_configure((uint)u->dma_rx, &c, rx_buf, src,
                          dma_encode_transfer_count_with_self_trigger(RX_DMA_COUNT), true);

    c = dma_channel_get_default_config((uint)u->dma_tx);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    channel_config_set_dreq(&c, pio_get_dreq(u->pio_tx, u->sm_tx, true));
    dma_channel_configure((uint)u->dma_tx, &c, &u->pio_tx->txf[u->sm_tx], NULL, 0, false);
    return true;
}

size_t link_pio_rx_peek(link_pio_t *u, const uint8_t **p)
{
    uint32_t left = dma_hw->ch[u->dma_rx].transfer_count & DMA_CH0_TRANS_COUNT_COUNT_BITS;
    uint32_t count = (RX_DMA_COUNT - left) & (RX_DMA_COUNT - 1u);
    u->rx_unread += (count - u->rx_count) & (RX_DMA_COUNT - 1u);
    u->rx_count = count;
    if (u->rx_unread > u->rx_mask) { /* lapped: what the ring holds is mixed */
        u->rx_overflows++;
        u->rx_rd = count & u->rx_mask;
        u->rx_unread = 0;
    }

    /* RTS: stop at half full, go on below a quarter. */
    uint32_t size = u->rx_mask + 1u;
    if (!u->rts_stopped && u->rx_unread >= size / 2u) {
        u->rts_stopped = true;
        u->rts_stops++;
        gpio_put(u->rts_pin, 1);
    } else if (u->rts_stopped && u->rx_unread < size / 4u) {
        u->rts_stopped = false;
        gpio_put(u->rts_pin, 0);
    }

    size_t n = u->rx_unread;
    size_t to_end = size - u->rx_rd;
    if (n > to_end) {
        n = to_end;
    }
    *p = u->rx_buf + u->rx_rd;
    return n;
}

void link_pio_rx_consume(link_pio_t *u, size_t n)
{
    u->rx_rd = (u->rx_rd + (uint32_t)n) & u->rx_mask;
    u->rx_unread -= (uint32_t)n;
}

void link_pio_tx_start(link_pio_t *u, const uint8_t *p, size_t n)
{
    dma_channel_transfer_from_buffer_now((uint)u->dma_tx, p, (uint32_t)n);
}

bool link_pio_tx_busy(const link_pio_t *u)
{
    return dma_channel_is_busy((uint)u->dma_tx);
}

bool link_pio_cts_held(const link_pio_t *u)
{
    return gpio_get(u->cts_pin);
}
