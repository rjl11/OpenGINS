/*
 * Host test for core/front_link.c: the discovery beacon on every via while
 * there is no unit, adoption by the first unit message (never by another
 * Pico's beacon), a second sender ignored, the move to a new address after
 * FRONT_LINK_GONE_US, unicast settings and the clock sync on the unit's via.
 *
 *   gcc -O2 -Wall -Wextra -I firmware/app -I common firmware/tools/test_front_link.c firmware/core/front_link.c firmware/core/clock_sync.c -lm -o temp/test_front_link && temp/test_front_link
 */
#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "front_link.h"

static int s_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

/* What each via sent: the last datagram and counts. */
typedef struct {
    bool     up;
    unsigned n, n_bcast;
    uint8_t  ip[4];
    uint16_t port;
    uint8_t  type;
    uint8_t  last[FLOW_LINK_HEADER_LEN + FLOW_LINK_MAX_PAYLOAD + FLOW_LINK_CRC_LEN];
    size_t   last_len;
    front_tx_t result;
} fake_via_t;
static fake_via_t g_v[FRONT_VIA_COUNT];
static uint64_t   g_now;

static front_tx_t send_v(fake_via_t *v, const uint8_t ip[4], uint16_t port, const void *d, size_t n, uint64_t *t)
{
    *t = g_now;
    if (v->result != FRONT_TX_SENT) return v->result;
    v->n++;
    if (ip == NULL) {
        v->n_bcast++;
        memset(v->ip, 255, 4);
    } else {
        memcpy(v->ip, ip, 4);
    }
    v->port = port;
    memcpy(v->last, d, n);
    v->last_len = n;
    CHECK(flow_link_check(v->last, n, &v->type) >= 0);
    return FRONT_TX_SENT;
}
static front_tx_t send_eth(const uint8_t ip[4], uint16_t port, const void *d, size_t n, uint64_t *t)
{
    return send_v(&g_v[FRONT_VIA_ETH], ip, port, d, n, t);
}
static front_tx_t send_wifi(const uint8_t ip[4], uint16_t port, const void *d, size_t n, uint64_t *t)
{
    return send_v(&g_v[FRONT_VIA_WIFI], ip, port, d, n, t);
}
static bool up_eth(void) { return g_v[FRONT_VIA_ETH].up; }
static bool up_wifi(void) { return g_v[FRONT_VIA_WIFI].up; }

static unsigned g_flow_in;
static bool flow_in(uint8_t type, const uint8_t *p, size_t len, uint64_t t)
{
    (void)p, (void)len, (void)t;
    g_flow_in++;
    return type == FLOW_MSG_CAM_VEL;
}

static size_t cam_vel(uint8_t *out)
{
    flow_msg_cam_vel_t m;
    memset(&m, 0, sizeof m);
    return flow_link_encode_cam_vel(&m, out, 160);
}

static void rx(front_via_t via, uint8_t last_octet, uint16_t port, const uint8_t *b, size_t n)
{
    const uint8_t ip[4] = { 192, 168, 1, last_octet };
    front_link_rx(via, ip, port, b, n, g_now);
}

static void run_for(uint64_t us)
{
    const uint64_t end = g_now + us;
    while (g_now < end) {
        front_link_poll(g_now);
        g_now += 1000;
    }
}

int main(void)
{
    memset(g_v, 0, sizeof g_v);
    for (int i = 0; i < FRONT_VIA_COUNT; i++) g_v[i].result = FRONT_TX_SENT;
    front_link_set_via(FRONT_VIA_WIFI, send_wifi, up_wifi); /* before init, as at boot */
    front_link_init(flow_in);
    front_link_set_via(FRONT_VIA_ETH, send_eth, up_eth);
    flow_msg_unit_cfg_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.height_m = 1.25f;
    front_link_set_unit_cfg(&cfg);
    g_now = 10000000;

    /* Nothing up: no beacon. */
    run_for(3000000);
    CHECK(g_v[FRONT_VIA_ETH].n == 0 && g_v[FRONT_VIA_WIFI].n == 0);

    /* Wi-Fi up (DHCP done): the beacon once a second to its broadcast, a
     * unit settings message on the front port. */
    g_v[FRONT_VIA_WIFI].up = true;
    run_for(3000000);
    CHECK(g_v[FRONT_VIA_WIFI].n_bcast == 3);
    CHECK(g_v[FRONT_VIA_WIFI].type == FLOW_MSG_UNIT_CFG);
    CHECK(g_v[FRONT_VIA_WIFI].port == APP_ETH_FRONT_PORT);
    CHECK(g_v[FRONT_VIA_ETH].n == 0);
    /* Ethernet up too: both. */
    g_v[FRONT_VIA_ETH].up = true;
    run_for(2000000);
    CHECK(g_v[FRONT_VIA_WIFI].n_bcast == 5);
    CHECK(g_v[FRONT_VIA_ETH].n_bcast == 2);
    front_link_status_t st;
    front_link_get_status(&st, g_now);
    CHECK(st.via == FRONT_VIA_NONE && st.beacons == 7 && st.age_ms == -1);

    /* Another Pico's beacon (and time request) on Wi-Fi: not a unit. */
    uint8_t b[160];
    size_t n = flow_link_encode_unit_cfg(&cfg, b, sizeof b);
    rx(FRONT_VIA_WIFI, 77, APP_ETH_FRONT_PORT, b, n);
    n = flow_link_encode_time_req(1, b, sizeof b);
    rx(FRONT_VIA_WIFI, 77, APP_ETH_FRONT_PORT, b, n);
    /* Not a flow_link frame. */
    rx(FRONT_VIA_WIFI, 78, 4000, (const uint8_t *)"hello", 5);
    front_link_get_status(&st, g_now);
    CHECK(st.via == FRONT_VIA_NONE && st.rejected == 3 && g_flow_in == 0);

    /* The unit answers on Wi-Fi from 192.0.2.15:5800: adopted, the
     * settings go to it at once, unicast, then the clock sync. */
    unsigned bc_wifi = g_v[FRONT_VIA_WIFI].n_bcast, bc_eth = g_v[FRONT_VIA_ETH].n_bcast;
    n = cam_vel(b);
    rx(FRONT_VIA_WIFI, 15, 5800, b, n);
    CHECK(g_flow_in == 1);
    front_link_get_status(&st, g_now);
    CHECK(st.via == FRONT_VIA_WIFI && st.ip[3] == 15 && st.port == 5800 && st.adoptions == 1);
    front_link_poll(g_now); /* time request first */
    CHECK(g_v[FRONT_VIA_WIFI].type == FLOW_MSG_TIME_REQ && g_v[FRONT_VIA_WIFI].ip[3] == 15);
    g_now += 1000;
    front_link_poll(g_now); /* then the settings */
    CHECK(g_v[FRONT_VIA_WIFI].type == FLOW_MSG_UNIT_CFG && g_v[FRONT_VIA_WIFI].ip[3] == 15);
    CHECK(g_v[FRONT_VIA_WIFI].port == 5800);
    /* The unit keeps sending for 3 s: no more beacons anywhere. */
    for (int i = 0; i < 300; i++) {
        rx(FRONT_VIA_WIFI, 15, 5800, b, n);
        run_for(10000);
    }
    CHECK(g_v[FRONT_VIA_WIFI].n_bcast == bc_wifi && g_v[FRONT_VIA_ETH].n_bcast == bc_eth);
    front_link_get_status(&st, g_now);
    CHECK(st.unit_cfg_sent >= 3 && st.sync_requests >= 3);
    CHECK(g_v[FRONT_VIA_ETH].n == bc_eth); /* nothing unicast on the other via */

    /* A clock sync reply from the unit is taken. */
    {
        flow_msg_time_resp_t r = { .seq = st.sync_requests, .turnaround_us = 50, .unit_rx_us = 123456789 };
        uint8_t rb[64];
        size_t k = flow_link_encode_time_resp(&r, rb, sizeof rb);
        rx(FRONT_VIA_WIFI, 15, 5800, rb, k);
        front_link_get_status(&st, g_now);
        CHECK(st.sync_replies == 1);
    }

    /* A second unit on Ethernet while the first still sends: ignored. */
    rx(FRONT_VIA_ETH, 16, 5800, b, n);
    front_link_get_status(&st, g_now);
    CHECK(st.via == FRONT_VIA_WIFI && st.other == 1);

    /* The unit gets a new DHCP address: silent at the old one; after
     * FRONT_LINK_GONE_US the beacon starts again and the new address is
     * taken. */
    run_for(FRONT_LINK_GONE_US + 1500000);
    CHECK(g_v[FRONT_VIA_WIFI].n_bcast > bc_wifi);
    front_link_get_status(&st, g_now);
    CHECK(!front_link_sync_pending(g_now));
    rx(FRONT_VIA_WIFI, 42, 5800, b, n);
    front_link_get_status(&st, g_now);
    CHECK(st.via == FRONT_VIA_WIFI && st.ip[3] == 42 && st.adoptions == 2 && st.sync_replies == 0);

    /* A busy via: the settings are tried again on the next pass. */
    run_for(2000000);
    for (int i = 0; i < 200; i++) {
        rx(FRONT_VIA_WIFI, 42, 5800, b, n);
        run_for(10000);
    }
    front_link_get_status(&st, g_now);
    uint32_t sent = st.unit_cfg_sent;
    g_v[FRONT_VIA_WIFI].result = FRONT_TX_BUSY;
    run_for(1500000);
    g_v[FRONT_VIA_WIFI].result = FRONT_TX_SENT;
    rx(FRONT_VIA_WIFI, 42, 5800, b, n);
    run_for(5000);
    front_link_get_status(&st, g_now);
    CHECK(st.unit_cfg_sent == sent + 1);

    /* Wi-Fi drops: nothing is sent on it, Ethernet still beacons once the
     * unit is gone. */
    g_v[FRONT_VIA_WIFI].up = false;
    unsigned nw = g_v[FRONT_VIA_WIFI].n;
    bc_eth = g_v[FRONT_VIA_ETH].n_bcast;
    run_for(FRONT_LINK_GONE_US + 2500000);
    CHECK(g_v[FRONT_VIA_WIFI].n == nw);
    CHECK(g_v[FRONT_VIA_ETH].n_bcast >= bc_eth + 2);

    if (s_fail) {
        printf("%d FAILED\n", s_fail);
        return 1;
    }
    printf("test_front_link: all passed\n");
    return 0;
}
