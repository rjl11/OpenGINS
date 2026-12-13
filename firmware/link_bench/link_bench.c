/*
 * Phase 0 bench firmware for the main unit's side of the coprocessor link
 * (plans/coprocessor-split.md, "Phases" 0 and "Verification" 1), on a plain
 * Pico 2 wired as docs/wiring-coproc.svg. The coprocessor runs
 * firmware/coproc_pico (a Pico 2 W).
 *
 * Soak traffic: main -> co on TEST_A, free running at the set rate with
 * 50 datagrams/s; co -> main on TEST_B into a simulated 2 KB COM1 TX ring
 * drained at the set rate, so the coprocessor is paced by credits. The
 * receiver's PPS (GP6) is stamped and forwarded for the time-fit check.
 *
 * USB console, one line each:
 *   r <bytes/s>   main -> co reliable rate (default 160000, 0 = off)
 *   d <bytes/s>   the simulated COM1 drain rate (default 5000)
 *   z             zero the counters on both ends
 * Prints a status block once a second.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board_pins.h"
#include "fw_version.h"
#include "link_main.h"
#include "link_msg.h"
#include "link_soak.h"
#include "pico/stdlib.h"
#include "port_pps.h"

#define RING_SIZE 2048u
#define TEST_REPORT_US 1000000u

static link_soak_tx_t s_tx;
static link_soak_rx_t s_rx;
static uint32_t s_ring_fill, s_ring_overflow, s_drain_rate = 5000u;
static uint64_t s_drain_last_us;
static uint32_t s_drain_acc_x1e6;

static link_test_report_t s_peer_test;
static link_time_report_t s_peer_time;
static link_heartbeat_t s_peer_hb;
static bool s_peer_test_valid, s_peer_time_valid;
static uint32_t s_events_new;

static void on_msg(void *ctx, const link_msg_t *m)
{
    (void)ctx;
    switch (m->type) {
    case LINK_MSG_TEST_DATA:
        if (m->reliable && m->stream == LINK_ST_TEST_B) {
            s_ring_fill += m->len;
            if (s_ring_fill > RING_SIZE) {
                s_ring_overflow++;
            }
        }
        link_soak_rx_msg(&s_rx, m);
        break;
    case LINK_MSG_TEST_REPORT:
        if (m->len == sizeof s_peer_test) {
            memcpy(&s_peer_test, m->data, sizeof s_peer_test);
            s_peer_test_valid = true;
        }
        break;
    case LINK_MSG_TIME_REPORT:
        if (m->len == sizeof s_peer_time) {
            memcpy(&s_peer_time, m->data, sizeof s_peer_time);
            s_peer_time_valid = true;
        }
        break;
    case LINK_MSG_HEARTBEAT:
        if (m->len == sizeof s_peer_hb) {
            memcpy(&s_peer_hb, m->data, sizeof s_peer_hb);
        }
        break;
    default:
        break;
    }
}

static void on_event(void *ctx, link_event_t ev)
{
    (void)ctx;
    if (ev == LINK_EV_PEER_NEW) {
        s_events_new++;
        link_soak_tx_reset(&s_tx);
        link_soak_rx_reset(&s_rx);
        s_ring_fill = 0;
        s_peer_test_valid = s_peer_time_valid = false;
    }
}

static void drain_poll(link_t *l, uint64_t now_us)
{
    uint64_t dt = now_us - s_drain_last_us;
    s_drain_last_us = now_us;
    if (dt > 100000u) {
        dt = 100000u;
    }
    s_drain_acc_x1e6 += (uint32_t)(dt * s_drain_rate);
    uint32_t d = s_drain_acc_x1e6 / 1000000u;
    s_drain_acc_x1e6 -= d * 1000000u;
    s_ring_fill = d > s_ring_fill ? 0 : s_ring_fill - d;
    link_set_rx_room(l, LINK_ST_TEST_B, s_ring_fill < RING_SIZE ? RING_SIZE - s_ring_fill : 0);
}

static void console_poll(link_t *l)
{
    static char line[32];
    static unsigned n;
    int c;
    while ((c = getchar_timeout_us(0)) >= 0) {
        if (c != '\r' && c != '\n') {
            if (n < sizeof line - 1u) {
                line[n++] = (char)c;
            }
            continue;
        }
        line[n] = 0;
        n = 0;
        if (line[0] == 'r') {
            s_tx.rel_rate = (uint32_t)strtoul(line + 1, NULL, 10);
            printf("main -> co rate %lu B/s\n", (unsigned long)s_tx.rel_rate);
        } else if (line[0] == 'd') {
            s_drain_rate = (uint32_t)strtoul(line + 1, NULL, 10);
            printf("COM1 drain %lu B/s\n", (unsigned long)s_drain_rate);
        } else if (line[0] == 'z') {
            memset(&s_rx.r, 0, sizeof s_rx.r);
            memset(&l->st, 0, sizeof l->st);
            s_ring_overflow = 0;
            s_tx.rel_blocked = 0;
            s_tx.dg_refused = 0;
            s_tx.rel_sent_bytes = 0;
            static const uint8_t z = 'z';
            link_send_dgram(l, LINK_MSG_TEST_REPORT, &z, 1); /* 1 byte: zero request */
            printf("counters zeroed\n");
        }
    }
}

static void print_status(link_t *l, uint64_t now_us)
{
    static uint32_t last_tx, last_rx, last_txw, last_rxw;
    link_main_status_t ms;
    link_main_get_status(&ms, now_us);
    const link_stats_t *s = &l->st;
    const link_hello_t *h = link_peer_hello(l);

    printf("\n[%7.1f s] link %s%s%s  co %s %s  sessions %lu  co resets %lu  cts %s\n",
           (double)now_us * 1e-6, ms.up ? "UP" : "DOWN", ms.ready ? " ready" : "",
           ms.proto_match ? "" : (h ? " PROTO MISMATCH" : ""), h ? h->fw : "-",
           h ? (h->board == LINK_BOARD_PICO2_W ? "(pico2_w)" : "(other)") : "",
           (unsigned long)s_events_new, (unsigned long)ms.co_resets, ms.cts_held ? "held" : "ok");
    printf("  main->co  %6lu B/s test  %6lu B/s wire  blocked %lu  frames %lu retx %lu rto %lu nak %lu\n",
           (unsigned long)(s_tx.rel_sent_bytes - last_tx),
           (unsigned long)(s->tx_wire_bytes - last_txw), (unsigned long)s_tx.rel_blocked,
           (unsigned long)s->tx_frames, (unsigned long)s->tx_retx_frames,
           (unsigned long)s->tx_rto, (unsigned long)s->tx_nak_retx);
    printf("  co->main  %6lu B/s test  %6lu B/s wire  rel %lu bad %lu  dg %lu lost %lu  ring max %u overflow %lu\n",
           (unsigned long)(s_rx.r.rel_bytes - last_rx),
           (unsigned long)(s->rx_wire_bytes - last_rxw), (unsigned long)s_rx.r.rel_msgs,
           (unsigned long)s_rx.r.rel_bad, (unsigned long)s_rx.r.dg_msgs,
           (unsigned long)s_rx.r.dg_lost, RING_SIZE, (unsigned long)s_ring_overflow);
    printf("  main rx   frames %lu crc %lu cobs %lu hdr %lu dup %lu ooo %lu  pio overflow %lu rts stops %lu\n",
           (unsigned long)s->rx_frames, (unsigned long)s->rx_crc_err, (unsigned long)s->rx_cobs_err,
           (unsigned long)s->rx_hdr_err, (unsigned long)s->rx_dup, (unsigned long)s->rx_ooo,
           (unsigned long)ms.rx_overflows, (unsigned long)ms.rts_stops);
    if (s_peer_test_valid) {
        printf("  co rx     rel %lu (%lu B) bad %lu  dg %lu lost %lu bad %lu  frames %lu crc %lu cobs %lu\n",
               (unsigned long)s_peer_test.rel_msgs, (unsigned long)s_peer_test.rel_bytes,
               (unsigned long)s_peer_test.rel_bad, (unsigned long)s_peer_test.dg_msgs,
               (unsigned long)s_peer_test.dg_lost, (unsigned long)s_peer_test.dg_bad,
               (unsigned long)s_peer_hb.rx_frames, (unsigned long)s_peer_hb.rx_crc_err,
               (unsigned long)s_peer_hb.rx_cobs_err);
    }
    if (s_peer_time_valid) {
        printf("  time fit  %lu pairs  offset %lld us  drift %ld ppb  resid rms %lu ns max %lu ns  "
               "pps #%lu err %ld ns\n",
               (unsigned long)s_peer_time.pairs, (long long)s_peer_time.offset_us,
               (long)s_peer_time.drift_ppb, (unsigned long)s_peer_time.resid_rms_ns,
               (unsigned long)s_peer_time.resid_max_ns, (unsigned long)s_peer_time.pps_count,
               (long)s_peer_time.pps_err_ns);
    }
    last_tx = s_tx.rel_sent_bytes;
    last_rx = s_rx.r.rel_bytes;
    last_txw = s->tx_wire_bytes;
    last_rxw = s->rx_wire_bytes;
}

int main(void)
{
    stdio_init_all();
    if (!link_main_init(on_msg, on_event, NULL)) {
        for (;;) {
            printf("link_bench: no PIO / DMA for the link\n");
            sleep_ms(1000);
        }
    }
    port_pps_init(PIN_UM980_PPS);
    link_t *l = link_main_link();
    link_soak_tx_init(&s_tx, LINK_ST_TEST_A, 160000u, 50u, LINK_MSG_MAX);

    uint64_t next_print = time_us_64() + 2000000u;
    uint64_t next_report = 0;
    uint32_t pps_seen = 0;
    printf("link_bench %s: main unit end of the coprocessor link, %u baud\n", app_fw_version,
           (unsigned)LINK_BAUD);

    for (;;) {
        uint64_t now = time_us_64();
        drain_poll(l, now);
        if (link_ready(l)) {
            link_soak_tx_poll(&s_tx, l, now);
        }
        uint64_t pps_us;
        uint32_t pps = port_pps_read(&pps_us);
        if (pps != pps_seen) {
            pps_seen = pps;
            link_main_pps(pps_us, pps);
        }
        if ((int64_t)(now - next_report) >= 0) {
            link_send_dgram(l, LINK_MSG_TEST_REPORT, &s_rx.r, sizeof s_rx.r);
            next_report = now + TEST_REPORT_US;
        }
        link_main_poll(now);
        console_poll(l);
        if ((int64_t)(now - next_print) >= 0) {
            print_status(l, now);
            next_print += 1000000u;
        }
    }
}
