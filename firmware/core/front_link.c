#include "front_link.h"

#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "clock_sync.h"

/* Clock sync requests: faster for the first few, so the sync is valid a
 * few seconds after the unit's first frame. */
#define SYNC_PERIOD_US       1000000u
#define SYNC_FAST_PERIOD_US  250000u
#define SYNC_FAST_COUNT      8u

typedef struct {
    front_send_fn send;
    front_up_fn   up;
} via_t;

static via_t            s_via[FRONT_VIA_COUNT];
static front_flow_in_fn s_flow_in;
static front_via_t      s_unit_via;    /* FRONT_VIA_NONE: no unit yet */
static uint8_t          s_unit_ip[4];
static uint16_t         s_unit_port;
static uint64_t         s_last_us;
static clock_sync_t     s_sync;
static uint64_t         s_next_sync, s_next_cfg;
static flow_msg_unit_cfg_t s_ucfg;
static uint32_t         s_ucfg_seq;
static front_link_status_t s_st; /* the counters; the rest filled on read */

const char *front_via_name(front_via_t via)
{
    switch (via) {
    case FRONT_VIA_ETH:  return "ethernet";
    case FRONT_VIA_WIFI: return "wifi";
    default:             return "none";
    }
}

void front_link_init(front_flow_in_fn flow_in)
{
    /* The vias are kept: one may be added before this (front_wifi_init()
     * runs with the web server, early at boot). */
    s_flow_in = flow_in;
    s_unit_via = FRONT_VIA_NONE;
    memset(s_unit_ip, 0, sizeof s_unit_ip);
    s_unit_port = 0;
    s_last_us = 0;
    s_next_sync = s_next_cfg = 0;
    s_ucfg_seq = 0;
    memset(&s_st, 0, sizeof s_st);
    clock_sync_init(&s_sync);
}

void front_link_set_via(front_via_t via, front_send_fn send, front_up_fn up)
{
    if (via <= FRONT_VIA_NONE || via >= FRONT_VIA_COUNT) {
        return;
    }
    s_via[via].send = send;
    s_via[via].up = up;
}

void front_link_set_unit_cfg(const flow_msg_unit_cfg_t *cfg) { s_ucfg = *cfg; }

static bool alive(uint64_t now)
{
    /* Signed: s_last_us may be a little after this pass's now. */
    return s_unit_via != FRONT_VIA_NONE && (int64_t)(now - s_last_us) <= (int64_t)FRONT_LINK_GONE_US;
}

static bool via_up(front_via_t v) { return s_via[v].send != NULL && (s_via[v].up == NULL || s_via[v].up()); }

/* Messages a front unit sends. FLOW_MSG_UNIT_CFG and FLOW_MSG_TIME_REQ come
 * from a Pico (another unit's beacon on the same network): never adopted. */
static bool from_unit(uint8_t type) { return type != FLOW_MSG_UNIT_CFG && type != FLOW_MSG_TIME_REQ; }

void front_link_rx(front_via_t via, const uint8_t ip[4], uint16_t port, const uint8_t *buf, size_t n,
                   uint64_t t_rx)
{
    uint8_t type;
    int len = flow_link_check(buf, n, &type);
    if (len < 0 || !from_unit(type)) {
        s_st.rejected++; /* its sender is not adopted */
        return;
    }
    if (via != s_unit_via || memcmp(ip, s_unit_ip, 4) != 0 || port != s_unit_port) {
        if (alive(t_rx)) {
            /* A second sender while the unit still sends: its frames would
             * be timed by the wrong clock. */
            s_st.other++;
            return;
        }
        /* The first unit, a restarted one (new port), or one with a new
         * address: its clock is a different one. */
        s_unit_via = via;
        memcpy(s_unit_ip, ip, 4);
        s_unit_port = port;
        clock_sync_init(&s_sync);
        s_next_sync = t_rx;
        s_next_cfg = t_rx; /* the settings at once: the unit stops waiting */
        s_st.adoptions++;
        printf("[front] unit at %u.%u.%u.%u:%u on %s\n", ip[0], ip[1], ip[2], ip[3], port, front_via_name(via));
    }
    s_last_us = t_rx;
    s_st.datagrams++;
    const uint8_t *payload = &buf[FLOW_LINK_HEADER_LEN];
    if (type == FLOW_MSG_TIME_RESP) {
        flow_msg_time_resp_t r;
        if (flow_link_decode_time_resp(payload, (size_t)len, &r) == 0) {
            clock_sync_reply(&s_sync, r.seq, r.turnaround_us, r.unit_rx_us, t_rx);
        } else {
            s_st.rejected++;
        }
    } else if (s_flow_in == NULL || !s_flow_in(type, payload, (size_t)len, t_rx)) {
        s_st.rejected++;
    }
}

/* The unit settings: to the unit, or with ip NULL as the beacon. */
static front_tx_t send_cfg(front_via_t v, const uint8_t ip[4], uint16_t port)
{
    uint8_t f[FLOW_LINK_UNIT_CFG_FRAME_LEN];
    s_ucfg.seq = s_ucfg_seq + 1u;
    size_t n = flow_link_encode_unit_cfg(&s_ucfg, f, sizeof f);
    uint64_t t;
    front_tx_t r = s_via[v].send(ip, port, f, n, &t);
    if (r == FRONT_TX_SENT) {
        s_ucfg_seq++;
    }
    return r;
}

static bool cfg_poll(uint64_t now)
{
    if (now < s_next_cfg) {
        return false;
    }
    if (alive(now)) {
        if (!via_up(s_unit_via)) {
            return false;
        }
        front_tx_t r = send_cfg(s_unit_via, s_unit_ip, s_unit_port);
        if (r == FRONT_TX_BUSY) {
            return true; /* next pass */
        }
        if (r == FRONT_TX_SENT) {
            s_st.unit_cfg_sent++;
        }
    } else {
        /* No unit: the beacon, on every via that is up. A busy via skips
         * this second. */
        for (int v = FRONT_VIA_NONE + 1; v < FRONT_VIA_COUNT; v++) {
            if (via_up((front_via_t)v) &&
                send_cfg((front_via_t)v, NULL, (uint16_t)APP_ETH_FRONT_PORT) == FRONT_TX_SENT) {
                s_st.beacons++;
            }
        }
    }
    s_next_cfg = now + FRONT_LINK_CFG_PERIOD_US;
    return true;
}

/* One time request to the unit, when due. */
static bool sync_poll(uint64_t now)
{
    if (!alive(now) || !via_up(s_unit_via) || clock_sync_pending(&s_sync, now) || now < s_next_sync) {
        return false;
    }
    uint8_t f[FLOW_LINK_TIME_REQ_FRAME_LEN];
    const uint32_t seq = s_sync.seq + 1u;
    size_t n = flow_link_encode_time_req(seq, f, sizeof f);
    uint64_t t_sent = now;
    front_tx_t r = s_via[s_unit_via].send(s_unit_ip, s_unit_port, f, n, &t_sent);
    if (r == FRONT_TX_BUSY) {
        return true; /* the previous datagram is still going out: next pass */
    }
    if (r != FRONT_TX_SENT) {
        /* Nothing went out: not a request, so not a lost reply either. */
        s_st.sync_send_errors++;
        s_next_sync = now + SYNC_PERIOD_US;
        return true;
    }
    /* A request that waited for ARP or a radio wake-up gets a long round
     * trip and is left out of the fit. */
    clock_sync_request(&s_sync, t_sent);
    s_next_sync = now + (s_sync.requests <= SYNC_FAST_COUNT ? SYNC_FAST_PERIOD_US : SYNC_PERIOD_US);
    return true;
}

bool front_link_poll(uint64_t now)
{
    if (sync_poll(now)) {
        return true; /* never the settings in the pass of a time request */
    }
    return cfg_poll(now);
}

void front_link_sync_sent(uint32_t seq, uint64_t t_sent) { clock_sync_sent_at(&s_sync, seq, t_sent); }

bool front_link_sync_pending(uint64_t now) { return alive(now) && clock_sync_pending(&s_sync, now); }

bool front_link_clock(void *ctx, uint32_t unit_us, uint64_t now, uint64_t *pico_us)
{
    (void)ctx;
    return clock_sync_to_pico(&s_sync, unit_us, now, pico_us);
}

void front_link_get_status(front_link_status_t *st, uint64_t now)
{
    *st = s_st;
    st->via = s_unit_via;
    memcpy(st->ip, s_unit_ip, 4);
    st->port = s_unit_port;
    st->age_ms = s_unit_via == FRONT_VIA_NONE ? -1
                 : now > s_last_us             ? (int32_t)((now - s_last_us) / 1000u)
                                               : 0;
    st->sync_valid = clock_sync_valid(&s_sync, now);
    st->sync_offset_us = s_sync.have ? clock_sync_offset_us(&s_sync, now) : 0.0;
    st->sync_drift_ppm = s_sync.have ? (float)clock_sync_drift_ppm(&s_sync) : 0.0f;
    st->sync_rtt_min_us = s_sync.rtt_min;
    st->sync_resid_us = s_sync.resid_us;
    st->sync_used = s_sync.used;
    st->sync_requests = s_sync.requests;
    st->sync_replies = s_sync.replies;
    st->sync_timeouts = s_sync.timeouts;
    st->sync_resets = s_sync.resets;
}
