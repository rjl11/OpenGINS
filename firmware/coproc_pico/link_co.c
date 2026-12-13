#include "link_co.h"

#include <string.h>

#include "board_pins.h"
#include "fw_version.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/uart.h"
#include "pico/rand.h"
#include "pico/time.h"
#include "uart_dma.h"

#define RX_BITS          14   /* 16 KB: 40 ms at 4 MBaud                  */
#define SYNC_PAIR_MAX_US 50000u /* a SYNC message this long after its edge */
#define REPORT_US        1000000u

static link_t s_link;
static uart_dma_t s_uart;
static uint8_t s_rx_ring[1u << RX_BITS] __attribute__((aligned(1u << RX_BITS)));
static uint8_t s_tx_unused[16];
static int s_tx_dma = -1;
static bool s_tx_out, s_ok, s_rts_stopped;

static void (*s_user_msg)(void *, const link_msg_t *);
static void *s_user_ctx;

/* Edge stamps, written by the interrupt. */
static volatile uint64_t s_sync_us, s_pps_us;
static volatile uint32_t s_sync_n, s_pps_n;
static uint32_t s_sync_paired_n;

static link_time_t s_fit;
static link_co_status_t s_st;
static uint64_t s_next_report_us;

static void __not_in_flash_func(edge_irq)(void)
{
    uint64_t t = time_us_64();
    if (gpio_get_irq_event_mask(PIN_CO_SYNC) & GPIO_IRQ_EDGE_RISE) {
        gpio_acknowledge_irq(PIN_CO_SYNC, GPIO_IRQ_EDGE_RISE);
        s_sync_us = t;
        s_sync_n++;
    }
    if (gpio_get_irq_event_mask(PIN_CO_PPS) & GPIO_IRQ_EDGE_RISE) {
        gpio_acknowledge_irq(PIN_CO_PPS, GPIO_IRQ_EDGE_RISE);
        s_pps_us = t;
        s_pps_n++;
    }
}

static void read_edge(volatile uint64_t *t, volatile uint32_t *n, uint64_t *t_out,
                      uint32_t *n_out)
{
    uint32_t irq = save_and_disable_interrupts();
    *t_out = *t;
    *n_out = *n;
    restore_interrupts(irq);
}

uint32_t link_co_pps_read(uint64_t *t_us)
{
    uint64_t t;
    uint32_t n;
    read_edge(&s_pps_us, &s_pps_n, &t, &n);
    *t_us = t;
    return n;
}

static void on_sync(const link_sync_t *m, uint64_t rx_us)
{
    uint64_t t;
    uint32_t n;
    read_edge(&s_sync_us, &s_sync_n, &t, &n);
    if (n == 0 || n == s_sync_paired_n || rx_us - t > SYNC_PAIR_MAX_US) {
        s_st.sync_unpaired++;
        return;
    }
    s_sync_paired_n = n;
    link_time_add(&s_fit, t, m->main_us);
    s_st.sync_pairs++;
}

static void on_pps(const link_pps_t *m)
{
    uint64_t t;
    uint32_t n;
    double off;
    read_edge(&s_pps_us, &s_pps_n, &t, &n);
    if (n == 0 || !link_time_offset(&s_fit, t, &off)) {
        return;
    }
    double err_us = (double)(int64_t)(t - m->main_us) + off;
    if (err_us > -500000.0 && err_us < 500000.0) { /* the same edge */
        s_st.time.pps_err_ns = (int32_t)(err_us * 1000.0);
        s_st.time.pps_count = m->count;
    }
}

static void on_msg(void *ctx, const link_msg_t *m)
{
    if (m->type == LINK_MSG_SYNC && m->len == sizeof(link_sync_t)) {
        link_sync_t s;
        memcpy(&s, m->data, sizeof s);
        on_sync(&s, m->rx_us);
    } else if (m->type == LINK_MSG_PPS_STAMP && m->len == sizeof(link_pps_t)) {
        link_pps_t p;
        memcpy(&p, m->data, sizeof p);
        on_pps(&p);
    } else if (s_user_msg) {
        s_user_msg(ctx, m);
    }
}

bool link_co_init(void (*on_msg_cb)(void *, const link_msg_t *),
                  void (*on_event)(void *, link_event_t), void *ctx)
{
    s_user_msg = on_msg_cb;
    s_user_ctx = ctx;
    link_time_init(&s_fit);
    uint16_t session = (uint16_t)get_rand_32();
    link_cfg_t cfg = {
        .role = LINK_ROLE_COPROC,
        .board = LINK_BOARD_PICO2_W,
        .proto_version = LINK_PROTO_VERSION,
        .fw = app_fw_version,
        .session = session ? session : 1u,
        .on_msg = on_msg,
        .on_event = on_event,
        .ctx = ctx,
    };
    link_init(&s_link, &cfg);

    /* RTS low: we can take bytes. */
    gpio_init(PIN_CO_LINK_RTS);
    gpio_put(PIN_CO_LINK_RTS, 0);
    gpio_set_dir(PIN_CO_LINK_RTS, GPIO_OUT);

    if (!uart_dma_init(&s_uart, CO_LINK_UART, PIN_CO_LINK_TX, PIN_CO_LINK_RX, CO_LINK_BAUD,
                       s_rx_ring, RX_BITS, s_tx_unused, 4)) {
        return false;
    }
    /* CTS in hardware: the UART holds the next byte while main's RTS is high. */
    gpio_set_function(PIN_CO_LINK_CTS, GPIO_FUNC_UART);
    gpio_pull_up(PIN_CO_LINK_CTS);
    uart_set_hw_flow(CO_LINK_UART, true, false);

    s_tx_dma = dma_claim_unused_channel(false);
    if (s_tx_dma < 0) {
        return false;
    }
    dma_channel_config c = dma_channel_get_default_config((uint)s_tx_dma);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    channel_config_set_dreq(&c, uart_get_dreq(CO_LINK_UART, true));
    dma_channel_configure((uint)s_tx_dma, &c, &uart_get_hw(CO_LINK_UART)->dr, NULL, 0, false);

    const uint pins[2] = { PIN_CO_SYNC, PIN_CO_PPS };
    for (unsigned i = 0; i < 2; i++) {
        gpio_init(pins[i]);
        gpio_set_dir(pins[i], GPIO_IN);
        gpio_pull_down(pins[i]);
        gpio_acknowledge_irq(pins[i], GPIO_IRQ_EDGE_RISE);
    }
    gpio_add_raw_irq_handler_masked((1u << PIN_CO_SYNC) | (1u << PIN_CO_PPS), edge_irq);
    gpio_set_irq_enabled(PIN_CO_SYNC, GPIO_IRQ_EDGE_RISE, true);
    gpio_set_irq_enabled(PIN_CO_PPS, GPIO_IRQ_EDGE_RISE, true);
    irq_set_enabled(IO_IRQ_BANK0, true);
    s_ok = true;
    return true;
}

link_t *link_co_link(void) { return &s_link; }

static void send_report(uint64_t now_us)
{
    link_time_report_t *r = &s_st.time;
    double off;
    r->pairs = s_fit.n;
    r->resid_rms_ns = s_fit.resid_rms_ns;
    r->resid_max_ns = s_fit.resid_max_ns;
    s_st.time_valid = link_time_offset(&s_fit, now_us, &off);
    r->offset_us = s_st.time_valid ? (int64_t)off : 0;
    r->drift_ppb = (int32_t)(s_fit.c1 * 1e9);
    link_send_dgram(&s_link, LINK_MSG_TIME_REPORT, r, sizeof *r);
}

bool link_co_poll(uint64_t now_us)
{
    if (!s_ok) {
        return false;
    }
    bool worked = false;
    uint64_t snap = uart_dma_rx_snapshot(&s_uart);
    uint32_t size = s_uart.rx_mask + 1u;
    uint32_t unread = (s_uart.rx_wr - s_uart.rx_rd) & s_uart.rx_mask;
    /* RTS from the backlog this poll found: stop at half the ring, go on
     * below a quarter. The DMA never stops, so a stall longer than the ring
     * (40 ms) still laps it (rx_overflows); the link sends those frames
     * again. */
    if (!s_rts_stopped && unread >= size / 2u) {
        s_rts_stopped = true;
        s_st.rts_stops++;
        gpio_put(PIN_CO_LINK_RTS, 1);
    } else if (s_rts_stopped && unread < size / 4u) {
        s_rts_stopped = false;
        gpio_put(PIN_CO_LINK_RTS, 0);
    }
    while (unread > 0) {
        uint32_t n = size - s_uart.rx_rd;
        if (n > unread) {
            n = unread;
        }
        link_rx(&s_link, s_uart.rx_buf + s_uart.rx_rd, n, snap);
        s_uart.rx_rd = (s_uart.rx_rd + n) & s_uart.rx_mask;
        unread -= n;
        worked = true;
    }

    if (s_tx_out && !dma_channel_is_busy((uint)s_tx_dma)) {
        link_tx_release(&s_link);
        s_tx_out = false;
    }
    if ((int64_t)(now_us - s_next_report_us) >= 0) {
        send_report(now_us);
        s_next_report_us = now_us + REPORT_US;
    }
    link_poll(&s_link, now_us);
    if (!s_tx_out) {
        size_t n;
        const uint8_t *p = link_tx_take(&s_link, &n);
        if (p) {
            dma_channel_transfer_from_buffer_now((uint)s_tx_dma, p, (uint32_t)n);
            s_tx_out = true;
            worked = true;
        }
    }
    return worked;
}

void link_co_get_status(link_co_status_t *s)
{
    s_st.rx_overflows = s_uart.rx_overflows;
    s_st.uart_overruns = s_uart.overruns;
    read_edge(&s_sync_us, &s_sync_n, &(uint64_t){ 0 }, &s_st.sync_edges);
    read_edge(&s_pps_us, &s_pps_n, &(uint64_t){ 0 }, &s_st.pps_edges);
    *s = s_st;
}

bool link_co_to_main(uint64_t co_us, uint64_t *main_us)
{
    double off;
    if (!link_time_offset(&s_fit, co_us, &off)) {
        return false;
    }
    *main_us = (uint64_t)((int64_t)co_us + (int64_t)(off >= 0 ? off + 0.5 : off - 0.5));
    return true;
}
