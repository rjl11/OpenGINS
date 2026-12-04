#include "front_wifi.h"

#include <stdio.h>
#include <string.h>

#include "pico/cyw43_arch.h"
#include "pico/time.h"

#include "lwip/netif.h"
#include "lwip/pbuf.h"
#include "lwip/udp.h"

#include "app_config.h"
#include "front_link.h"

#define DGRAM_MAX  160u /* a flow_link frame is at most 135 bytes */
#define QUEUE_LEN  16u  /* 100 Hz flow plus IMU batches between two passes */
#define PER_POLL   8u

typedef struct {
    uint64_t t_us;
    uint8_t  ip[4];
    uint16_t port;
    uint16_t len;
    uint8_t  data[DGRAM_MAX];
} dgram_t;

static struct udp_pcb *s_pcb;
static dgram_t  s_q[QUEUE_LEN];
static volatile unsigned s_head, s_count; /* under the lwIP lock */
static front_wifi_stats_t s_st;

/* lwIP context (the CYW43 background), the lock held. */
static void recv_cb(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr, u16_t port)
{
    (void)arg;
    (void)pcb;
    const uint64_t t = time_us_64(); /* first: the arrival, before the copy */
    if (s_count >= QUEUE_LEN || p->tot_len > DGRAM_MAX) {
        s_st.queue_full++;
        pbuf_free(p);
        return;
    }
    dgram_t *d = &s_q[(s_head + s_count) % QUEUE_LEN];
    d->t_us = t;
    const uint32_t a = ip4_addr_get_u32(ip_2_ip4(addr)); /* network order */
    memcpy(d->ip, &a, 4);
    d->port = port;
    d->len = pbuf_copy_partial(p, d->data, p->tot_len, 0);
    s_count++;
    s_st.datagrams++;
    pbuf_free(p);
}

/* A netif the unit can be on: up, link up and with an address. */
static bool usable(struct netif *n)
{
    return netif_is_up(n) && netif_is_link_up(n) && !ip4_addr_isany_val(*netif_ip4_addr(n));
}

static bool wifi_up(void)
{
    cyw43_arch_lwip_begin();
    bool up = usable(&cyw43_state.netif[CYW43_ITF_STA]) || usable(&cyw43_state.netif[CYW43_ITF_AP]);
    cyw43_arch_lwip_end();
    return up;
}

static bool send_one(const ip_addr_t *dst, uint16_t port, const void *data, size_t len, struct netif *nif,
                     uint64_t *t_sent)
{
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, (u16_t)len, PBUF_RAM);
    if (p == NULL) {
        return false;
    }
    memcpy(p->payload, data, len);
    /* Just before: the CYW43 driver hands the frame to the chip inside the
     * call. Its own delay to the air is not measured. */
    *t_sent = time_us_64();
    err_t e = nif != NULL ? udp_sendto_if(s_pcb, p, dst, port, nif) : udp_sendto(s_pcb, p, dst, port);
    pbuf_free(p);
    return e == ERR_OK;
}

static front_tx_t wifi_send(const uint8_t ip[4], uint16_t port, const void *data, size_t len, uint64_t *t_sent)
{
    bool ok = false;
    cyw43_arch_lwip_begin();
    if (ip != NULL) {
        ip_addr_t dst;
        IP_ADDR4(&dst, ip[0], ip[1], ip[2], ip[3]);
        ok = send_one(&dst, port, data, len, NULL, t_sent);
    } else {
        /* The beacon: the subnet broadcast of the station and the AP, each
         * on its own netif. */
        static const int k_itf[2] = { CYW43_ITF_STA, CYW43_ITF_AP };
        for (int i = 0; i < 2; i++) {
            struct netif *n = &cyw43_state.netif[k_itf[i]];
            if (!usable(n)) {
                continue;
            }
            ip_addr_t b;
            ip_addr_set_ip4_u32(&b, ip4_addr_get_u32(netif_ip4_addr(n)) | ~ip4_addr_get_u32(netif_ip4_netmask(n)));
            ok |= send_one(&b, port, data, len, n, t_sent);
        }
    }
    cyw43_arch_lwip_end();
    if (!ok) {
        s_st.send_errors++;
    }
    return ok ? FRONT_TX_SENT : FRONT_TX_FAILED;
}

bool front_wifi_init(void)
{
    cyw43_arch_lwip_begin();
    s_pcb = udp_new();
    bool ok = s_pcb != NULL && udp_bind(s_pcb, IP_ANY_TYPE, (u16_t)APP_ETH_FRONT_PORT) == ERR_OK;
    if (ok) {
        ip_set_option(s_pcb, SOF_BROADCAST);
        udp_recv(s_pcb, recv_cb, NULL);
    }
    cyw43_arch_lwip_end();
    if (!ok) {
        printf("[front] no UDP PCB on Wi-Fi: the front unit only on Ethernet\n");
        return false;
    }
    front_link_set_via(FRONT_VIA_WIFI, wifi_send, wifi_up);
    printf("[front] front unit on Wi-Fi port %u (beacon to the subnet broadcast)\n", (unsigned)APP_ETH_FRONT_PORT);
    return true;
}

bool front_wifi_poll(void)
{
    if (s_pcb == NULL) {
        return false;
    }
    bool worked = false;
    for (unsigned i = 0; i < PER_POLL; i++) {
        static dgram_t d; /* a copy, so the lock is not held in front_link_rx() */
        cyw43_arch_lwip_begin();
        const bool have = s_count > 0;
        if (have) {
            d = s_q[s_head];
            s_head = (s_head + 1u) % QUEUE_LEN;
            s_count--;
        }
        cyw43_arch_lwip_end();
        if (!have) {
            break;
        }
        worked = true;
        front_link_rx(FRONT_VIA_WIFI, d.ip, d.port, d.data, d.len, d.t_us);
    }
    return worked;
}

void front_wifi_get_stats(front_wifi_stats_t *st) { *st = s_st; }
