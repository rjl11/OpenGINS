#include "co_ntp.h"
#include "eth.h"

#include <stdio.h>
#include <string.h>

#include "gnss_time.h"
#include "link_co.h"
#include "link_msg.h"
#include "ntp_server.h"
#include "pico/time.h"
#include "web/ntp_wifi.h"

static gnss_time_t s_gt;
static ntp_server_t s_srv;
static bool s_wifi;
static uint32_t s_epochs, s_matched, s_unmatched;
static uint64_t s_status_at;

static void pps(void)
{
    uint64_t t = 0;
    uint32_t n = link_co_pps_read(&t);
    gnss_time_pps(&s_gt, n, t);
}

void co_ntp_init(void)
{
    gnss_time_init(&s_gt);
    ntp_server_init(&s_srv, &s_gt);
    s_wifi = ntp_wifi_init(&s_srv);
    eth_set_ntp(&s_srv); /* UDP 123 on the W5500 too, INTn-timed */
    if (!s_wifi) {
        printf("[co] NTP: no UDP 123\n");
    }
}

void co_ntp_enable(bool on) { ntp_server_enable(&s_srv, on); }

void co_ntp_on_msg(const link_msg_t *m)
{
    link_gnss_epoch_t e;
    if (m->type != LINK_MSG_GNSS_EPOCH || m->len != sizeof e) {
        return;
    }
    memcpy(&e, m->data, sizeof e);
    s_epochs++;
    pps();
    bool sol = (e.flags & LINK_EPOCH_SOLUTION) != 0;
    if (!(e.flags & LINK_EPOCH_FROM_PPS)) {
        /* No edge named: only the leap count and the state's checks. */
        gnss_time_epoch(&s_gt, e.week, e.tow_ms, m->rx_us, false, sol, e.leap_s);
        return;
    }
    uint64_t edge;
    if (link_co_pps_read(&edge) == 0) {
        s_unmatched++;
        return;
    }
    uint64_t frac_us = (uint64_t)(e.tow_ms % 1000u) * 1000u;
    uint64_t named_main = e.t_valid_main_us - frac_us;
    uint64_t edge_main;
    bool ok;
    if (link_co_to_main(edge, &edge_main)) {
        int64_t d = (int64_t)(edge_main - named_main);
        ok = d > -(int64_t)CO_NTP_MATCH_US && d < (int64_t)CO_NTP_MATCH_US;
    } else {
        /* No fit yet: the epoch arrives after its validity by the
         * receiver's output and the link, well under a second. */
        uint64_t valid_here = edge + frac_us;
        ok = m->rx_us >= valid_here && m->rx_us - valid_here < CO_NTP_ARRIVE_MAX_US;
    }
    if (!ok) {
        s_unmatched++;
        return;
    }
    s_matched++;
    gnss_time_epoch(&s_gt, e.week, e.tow_ms, edge + frac_us, true, sol, e.leap_s);
}

static void status(link_t *l, uint64_t now)
{
    gnss_time_status_t t;
    gnss_time_status(&s_gt, now, &t);
    link_ntp_status_t s;
    memset(&s, 0, sizeof s);
    s.state = (uint8_t)t.state;
    s.server_on = s_srv.enabled;
    s.have_rate = t.have_rate;
    s.edge_age_ms = t.edge_age_ms;
    s.rate_ppb = (int32_t)(t.rate_ppm * 1000.0f);
    s.edges = t.edges;
    s.run_intervals = t.run_intervals;
    s.run_breaks = t.run_breaks;
    s.anchors = t.anchors;
    s.steps = t.steps;
    s.pps_only_s = t.pps_only_s;
    s.disp_us = t.disp_us;
    s.gps_week = t.gps_week;
    s.epochs = s_epochs;
    s.matched = s_matched;
    s.unmatched = s_unmatched;
    s.requests = s_srv.requests;
    s.replies = s_srv.replies;
    s.unsynced = s_srv.unsynced;
    s.bad = s_srv.bad;
    s.kisses = s_srv.kisses;
    s.capped = s_srv.capped;
    s.off = s_srv.off;
    if (s_wifi) {
        ntp_wifi_stats_t w;
        ntp_wifi_get_stats(&w);
        s.datagrams = w.datagrams;
        s.queue_full = w.queue_full;
        s.send_errors = w.send_errors;
    }
    link_send_dgram(l, LINK_MSG_NTP_STATUS, &s, sizeof s);
}

bool co_ntp_poll(link_t *l, uint64_t now)
{
    pps();
    bool worked = s_wifi && ntp_wifi_poll();
    if (now - s_status_at >= 1000000u && link_ready(l) && link_proto_match(l)) {
        s_status_at = now;
        status(l, now);
    }
    return worked;
}

void co_ntp_print(uint64_t now)
{
    gnss_time_status_t t;
    gnss_time_status(&s_gt, now, &t);
    printf("  ntp       %s  edges %lu  epochs %lu (paired %lu, not %lu)  anchors %lu", gnss_time_state_name(t.state),
           (unsigned long)t.edges, (unsigned long)s_epochs, (unsigned long)s_matched, (unsigned long)s_unmatched,
           (unsigned long)t.anchors);
    if (t.have_rate) printf("  crystal %+.2f ppm", (double)t.rate_ppm);
    if (t.state != GNSS_TIME_NONE) printf("  disp %lu us", (unsigned long)t.disp_us);
    printf("  server %s: requests %lu replies %lu unsynced %lu\n", s_srv.enabled ? "on" : "off",
           (unsigned long)s_srv.requests, (unsigned long)s_srv.replies, (unsigned long)s_srv.unsynced);
}
