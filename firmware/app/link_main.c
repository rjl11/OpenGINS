#include "link_main.h"

#include "board_pins.h"
#include "fw_version.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "link_msg.h"
#include "link_pio.h"
#include "pico/rand.h"
#include "pico/time.h"

#define RX_BITS              13  /* 8 KB: 20 ms at 4 MBaud; RTS stops at half */
#define SYNC_PERIOD_US       100000u
#define SYNC_HIGH_US         10u
#define RESET_PULSE_US       20000u
#define CO_SILENT_US         5000000u
#define CO_RESET_GAP_US      10000000u

static link_t s_link;
static link_pio_t s_uart;
static uint8_t s_rx_ring[1u << RX_BITS] __attribute__((aligned(1u << RX_BITS)));
static bool s_ok;
static bool s_tx_out;

static uint64_t s_sync_next_us;
static uint64_t s_sync_high_us; /* 0 when the line is low */
static uint32_t s_sync_count;

static uint64_t s_reset_until_us; /* 0 when not holding the reset */
static uint64_t s_last_reset_us;
static uint32_t s_co_resets;

static void co_reset_begin(uint64_t now_us)
{
    /* Open drain: drive low, release to an input (the board pulls RUN up). */
    gpio_put(PIN_LINK_CO_RESET, 0);
    gpio_set_dir(PIN_LINK_CO_RESET, GPIO_OUT);
    s_reset_until_us = now_us + RESET_PULSE_US;
    s_last_reset_us = now_us;
}

bool link_main_init(void (*on_msg)(void *, const link_msg_t *),
                    void (*on_event)(void *, link_event_t), void *ctx)
{
    uint16_t session = (uint16_t)get_rand_32();
    link_cfg_t cfg = {
        .role = LINK_ROLE_MAIN,
        .board = LINK_BOARD_PICO2,
        .proto_version = LINK_PROTO_VERSION,
        .fw = app_fw_version,
        .session = session ? session : 1u,
        .on_msg = on_msg,
        .on_event = on_event,
        .ctx = ctx,
    };
    link_init(&s_link, &cfg);

    /* No pull: the default pull-down would work against RUN's weak pull-up
     * and leave it between low and high while the line is released. */
    gpio_disable_pulls(PIN_LINK_CO_RESET);
    gpio_init(PIN_LINK_CO_RESET);
    gpio_set_dir(PIN_LINK_CO_RESET, GPIO_IN);
    gpio_init(PIN_LINK_SYNC);
    gpio_put(PIN_LINK_SYNC, 0);
    gpio_set_dir(PIN_LINK_SYNC, GPIO_OUT);

    s_ok = link_pio_init(&s_uart, PIN_LINK_TX, PIN_LINK_RX, PIN_LINK_CTS, PIN_LINK_RTS,
                         LINK_BAUD, s_rx_ring, RX_BITS);
    co_reset_begin(time_us_64());
    s_co_resets = 0;
    return s_ok;
}

link_t *link_main_link(void) { return &s_link; }

static void sync_poll(uint64_t now_us)
{
    if (s_sync_high_us) {
        if (now_us - s_sync_high_us >= SYNC_HIGH_US) {
            gpio_put(PIN_LINK_SYNC, 0);
            s_sync_high_us = 0;
        }
        return;
    }
    if ((int64_t)(now_us - s_sync_next_us) < 0) {
        return;
    }
    /* The stamp and the edge within a few cycles of each other. */
    uint32_t irq = save_and_disable_interrupts();
    uint64_t t = time_us_64();
    gpio_put(PIN_LINK_SYNC, 1);
    restore_interrupts(irq);
    s_sync_high_us = t;
    s_sync_next_us = t + SYNC_PERIOD_US;
    link_sync_t m = { .main_us = t, .count = ++s_sync_count };
    link_send_dgram(&s_link, LINK_MSG_SYNC, &m, sizeof m);
}

static void watchdog_poll(uint64_t now_us)
{
    if (s_reset_until_us) {
        if ((int64_t)(now_us - s_reset_until_us) >= 0) {
            gpio_set_dir(PIN_LINK_CO_RESET, GPIO_IN);
            s_reset_until_us = 0;
        }
        return;
    }
    uint64_t heard = s_link.ever_rx ? s_link.last_rx_us : s_last_reset_us;
    if (heard < s_last_reset_us) {
        heard = s_last_reset_us;
    }
    if (now_us - heard >= CO_SILENT_US && now_us - s_last_reset_us >= CO_RESET_GAP_US) {
        co_reset_begin(now_us);
        s_co_resets++;
    }
}

bool link_main_poll(uint64_t now_us)
{
    if (!s_ok) {
        return false;
    }
    bool worked = false;
    const uint8_t *p;
    size_t n;
    while ((n = link_pio_rx_peek(&s_uart, &p)) > 0) {
        link_rx(&s_link, p, n, now_us);
        link_pio_rx_consume(&s_uart, n);
        worked = true;
    }

    sync_poll(now_us);
    watchdog_poll(now_us);

    if (s_tx_out && !link_pio_tx_busy(&s_uart)) {
        link_tx_release(&s_link);
        s_tx_out = false;
    }
    link_poll(&s_link, now_us);
    if (!s_tx_out) {
        p = link_tx_take(&s_link, &n);
        if (p) {
            link_pio_tx_start(&s_uart, p, n);
            s_tx_out = true;
            worked = true;
        }
    }
    return worked;
}

void link_main_pps(uint64_t edge_us, uint32_t count)
{
    link_pps_t m = { .main_us = edge_us, .count = count };
    link_send_dgram(&s_link, LINK_MSG_PPS_STAMP, &m, sizeof m);
}

void link_main_get_status(link_main_status_t *s, uint64_t now_us)
{
    s->up = link_peer_up(&s_link, now_us);
    s->ready = link_ready(&s_link);
    s->proto_match = link_proto_match(&s_link);
    s->co_resets = s_co_resets;
    s->rx_overflows = s_uart.rx_overflows;
    s->rts_stops = s_uart.rts_stops;
    s->cts_held = s_ok && link_pio_cts_held(&s_uart);
    s->sync_count = s_sync_count;
}
