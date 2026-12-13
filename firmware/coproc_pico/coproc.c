/*
 * The network coprocessor on a Pico 2 W (plans/coprocessor-split.md,
 * "Coprocessor (Pico 2 W)").
 *
 * Phase 1: Wi-Fi and the pages for the main unit (co_web.c; the main unit
 * runs the firmware built with APP_ROLE=main). Phase 0's soak still runs
 * against firmware/link_bench: once test messages arrive from the main unit,
 * co -> main goes on TEST_B (paced by the main unit's credits, as RTCM into
 * COM1 will be) with 100 datagrams/s, main -> co on TEST_A is checked here
 * and the counts go back as TEST_REPORT. Main-unit time is fitted from the
 * sync line and checked against the shared PPS (link_co.c).
 *
 * USB console, one line each:
 *   r <bytes/s>   co -> main soak rate (default 50000)
 *   w <bytes/s>   UDP broadcast load on the network (wifi_load.c, default 0)
 * Prints a status block once a second.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "co_front.h"
#include "co_ota.h"
#include "co_ntp.h"
#include "eth.h"
#include "co_svc.h"
#include "co_web.h"
#include "fw_version.h"
#include "link_co.h"
#include "link_soak.h"
#include "pico/stdlib.h"
#include "ntrip.h"
#include "web/web.h"
#if APP_OTA
#include "ota.h"
#endif
#include "wifi_load.h"

#define REPORT_US 1000000u

static link_soak_tx_t s_tx;
static link_soak_rx_t s_rx;
static uint32_t s_events_new;
static bool s_soak_peer; /* test messages came this session: link_bench */

static void on_msg(void *ctx, const link_msg_t *m)
{
    link_t *l = ctx;
    if (m->type == LINK_MSG_TEST_DATA) {
        s_soak_peer = true;
        link_soak_rx_msg(&s_rx, m);
    } else if (m->type == LINK_MSG_TEST_REPORT && m->len == 1 && m->data[0] == 'z') {
        memset(&s_rx.r, 0, sizeof s_rx.r);
        memset(&l->st, 0, sizeof l->st);
        s_tx.rel_blocked = 0;
        s_tx.rel_sent_bytes = 0;
    } else if (m->type == LINK_MSG_OTA_END) {
        co_ota_on_msg(m); /* frozen: whatever the main unit's message set */
    } else if (link_proto_match(l)) {
        co_web_on_msg(m);
        co_svc_on_msg(m);
        co_front_on_msg(m);
        co_ntp_on_msg(m);
    }
}

#if APP_OTA
static bool main_seen(void)
{
    link_t *l = link_co_link();
    return link_peer_hello(l) != NULL && link_peer_up(l, time_us_64());
}
#endif

static void on_event(void *ctx, link_event_t ev)
{
    (void)ctx;
    if (ev == LINK_EV_PEER_NEW) {
        s_events_new++;
        link_soak_tx_reset(&s_tx);
        link_soak_rx_reset(&s_rx);
        s_soak_peer = false;
        co_web_on_peer_new();
        co_svc_on_peer_new();
        co_front_on_peer_new();
        co_ota_on_peer_new();
    }
}

static void console_poll(void)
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
            printf("co -> main rate %lu B/s\n", (unsigned long)s_tx.rel_rate);
        } else if (line[0] == 'w') {
            uint32_t r = (uint32_t)strtoul(line + 1, NULL, 10);
            wifi_load_set_rate(r);
            printf("Wi-Fi load %lu B/s\n", (unsigned long)r);
        }
    }
}

static void print_status(link_t *l, uint64_t now_us)
{
    static uint32_t last_rx, last_tx;
    link_co_status_t cs;
    link_co_get_status(&cs);
    const link_stats_t *s = &l->st;
    const link_hello_t *h = link_peer_hello(l);
    printf("\n[%7.1f s] link %s%s%s  main %s  sessions %lu\n", (double)now_us * 1e-6,
           link_peer_up(l, now_us) ? "UP" : "DOWN", link_ready(l) ? " ready" : "",
           (h && !link_proto_match(l)) ? " PROTO MISMATCH" : "", h ? h->fw : "-",
           (unsigned long)s_events_new);
    printf("  main->co  %6lu B/s test  rel %lu bad %lu  dg %lu lost %lu  frames %lu crc %lu cobs %lu "
           "dup %lu ooo %lu  ring overflow %lu uart overrun %lu rts stops %lu\n",
           (unsigned long)(s_rx.r.rel_bytes - last_rx), (unsigned long)s_rx.r.rel_msgs,
           (unsigned long)s_rx.r.rel_bad, (unsigned long)s_rx.r.dg_msgs,
           (unsigned long)s_rx.r.dg_lost, (unsigned long)s->rx_frames,
           (unsigned long)s->rx_crc_err, (unsigned long)s->rx_cobs_err, (unsigned long)s->rx_dup,
           (unsigned long)s->rx_ooo, (unsigned long)cs.rx_overflows,
           (unsigned long)cs.uart_overruns, (unsigned long)cs.rts_stops);
    printf("  co->main  %6lu B/s test  blocked %lu  frames %lu retx %lu rto %lu nak %lu\n",
           (unsigned long)(s_tx.rel_sent_bytes - last_tx), (unsigned long)s_tx.rel_blocked,
           (unsigned long)s->tx_frames, (unsigned long)s->tx_retx_frames,
           (unsigned long)s->tx_rto, (unsigned long)s->tx_nak_retx);
    printf("  time      sync edges %lu pairs %lu unpaired %lu  fit %lu  rms %lu ns max %lu ns  "
           "drift %ld ppb  pps edges %lu err %ld ns\n",
           (unsigned long)cs.sync_edges, (unsigned long)cs.sync_pairs,
           (unsigned long)cs.sync_unpaired, (unsigned long)cs.time.pairs,
           (unsigned long)cs.time.resid_rms_ns, (unsigned long)cs.time.resid_max_ns,
           (long)cs.time.drift_ppb, (unsigned long)cs.pps_edges, (long)cs.time.pps_err_ns);
    web_info_t wi;
    web_get_info(&wi);
    co_web_status_t ws;
    co_web_get_status(&ws);
    wifi_load_status_t w;
    wifi_load_get_status(&w);
    co_svc_status_t sv;
    co_svc_get_status(&sv);
    const uint8_t *ip = (const uint8_t *)&wi.ip;
    printf("  wifi      %s %s  ip %u.%u.%u.%u  rssi %ld  joins %lu drops %lu  (settings from %s)\n",
           web_state_name(wi.state), web_ssid(), ip[0], ip[1], ip[2], ip[3], (long)wi.rssi_dbm,
           (unsigned long)wi.joins, (unsigned long)wi.drops, ws.from_flash ? "flash" : "build");
    printf("  web       docs from main %lu (have 0x%x)  doc gets %lu  posts %lu timeouts %lu  "
           "busy %lu  load %lu B/s sent %lu err %lu\n",
           (unsigned long)ws.docs_rx, ws.main_docs, (unsigned long)ws.doc_gets,
           (unsigned long)ws.posts, (unsigned long)ws.post_timeouts, (unsigned long)wi.http_busy,
           (unsigned long)w.rate, (unsigned long)w.sent, (unsigned long)w.send_errors);
    printf("  services  settings %s  ntrip %s  bt %s  rtcm msgs %lu refused %lu  nmea bt %lu udp %lu "
           "(err %lu)\n",
           sv.settings ? "yes" : "no", sv.ntrip_on ? "on" : "off", sv.bt_on ? "on" : "off",
           (unsigned long)sv.rtcm_msgs, (unsigned long)sv.rtcm_refused, (unsigned long)sv.nmea_bt,
           (unsigned long)sv.nmea_udp, (unsigned long)sv.udp_errors);
    co_front_status_t fs;
    co_front_get_status(&fs);
    printf("  front     udp rx %lu (unstamped %lu, dropped %lu) tx %lu (err %lu) stamps %lu  "
           "console out %lu in %lu\n",
           (unsigned long)fs.udp_rx, (unsigned long)fs.udp_rx_unstamped, (unsigned long)fs.udp_rx_dropped,
           (unsigned long)fs.udp_tx, (unsigned long)fs.udp_tx_errors, (unsigned long)fs.stamps,
           (unsigned long)fs.console_out, (unsigned long)fs.console_in);
    eth_status_t es;
    eth_get_status(&es, now_us);
    if (es.state != ETH_OFF) {
        printf("  eth       %s  SPI %lu Hz  paogi %lu nmea %lu  rtcm frames %lu  front %lu (rx %lu tx %lu)  "
               "ntp %lu (INTn %lu)  aog scans %lu\n",
               eth_state_name(es.state), (unsigned long)es.spi_hz, (unsigned long)es.paogi_sent,
               (unsigned long)es.nmea_sent, (unsigned long)es.rtcm_frames, (unsigned long)es.front_datagrams,
               (unsigned long)fs.eth_rx, (unsigned long)fs.eth_tx, (unsigned long)es.ntp_datagrams,
               (unsigned long)es.ntp_int_stamps, (unsigned long)es.aog_scans);
    }
    co_ota_status_t os;
    co_ota_get_status(&os);
    if (os.uploads) {
        printf("  update    main unit's: %s %lu / %lu B, uploads %lu failures %lu\n", os.busy ? "passing on" : "idle",
               (unsigned long)os.forwarded, (unsigned long)os.length, (unsigned long)os.uploads,
               (unsigned long)os.failures);
    }
    if (!link_proto_match(l) && link_peer_hello(l)) {
        printf("  link      PROTOCOL MISMATCH (main %u, here %u): only updates get through\n",
               (unsigned)link_peer_hello(l)->proto_version, (unsigned)LINK_PROTO_VERSION);
    }
    co_ntp_print(now_us);
    ntrip_client_print(time_us_64());
    last_rx = s_rx.r.rel_bytes;
    last_tx = s_tx.rel_sent_bytes;
}

int main(void)
{
    stdio_init_all();
#if APP_OTA
    ota_init(); /* the partition, and whether this boot is on trial (app/ota.h) */
#endif
    /* Wi-Fi first: loading the CYW43's firmware blocks for a few hundred
     * ms. Until the link starts, RTS floats high (pulled up on the main
     * unit), so the main unit holds its bytes. */
    co_web_init();
    bool ok = link_co_init(on_msg, on_event, link_co_link());
    link_t *l = link_co_link();
    co_svc_init(l);
    co_ota_init();
    co_ntp_init(); /* UDP 123 on the Wi-Fi, the PPS on GP5 */
#if APP_OTA
    ota_set_buy_gate(main_seen); /* this image is bought only once the main unit answered */
#endif
    {
        co_web_status_t ws;
        co_web_get_status(&ws);
        co_front_init(ws.web_ok);
    }
    link_soak_tx_init(&s_tx, LINK_ST_TEST_B, 50000u, 100u, 300u);
    printf("coproc %s: Pico 2 W coprocessor, link %s\n", app_fw_version, ok ? "ok" : "FAILED");

    uint64_t next_print = time_us_64() + 2000000u;
    uint64_t next_report = 0;
    for (;;) {
        uint64_t now = time_us_64();
        if (link_ready(l) && s_soak_peer) {
            link_soak_tx_poll(&s_tx, l, now);
        }
        if (s_soak_peer && (int64_t)(now - next_report) >= 0) {
            link_send_dgram(l, LINK_MSG_TEST_REPORT, &s_rx.r, sizeof s_rx.r);
            next_report = now + REPORT_US;
        }
        link_co_poll(now);
        co_web_poll(l, now);
        co_svc_poll(l, now);
        co_front_poll(l, now);
        co_ota_poll(l, now);
        co_ntp_poll(l, now);
#if APP_OTA
        ota_poll(now);
#endif
        web_info_t wi;
        web_get_info(&wi);
        wifi_load_poll(now, wi.state == WEB_WIFI_UP || wi.state == WEB_WIFI_AP);
        console_poll();
        if ((int64_t)(now - next_print) >= 0) {
            print_status(l, now);
            next_print += 1000000u;
        }
    }
}
