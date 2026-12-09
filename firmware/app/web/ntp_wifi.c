#include "ntp_wifi.h"

#include <stdio.h>
#include <string.h>

#include "pico/cyw43_arch.h"
#include "pico/time.h"

#include "lwip/pbuf.h"
#include "lwip/udp.h"

/* A request with extension fields or a MAC can be longer; only the header
 * is used, so the rest is not copied. */
#define QUEUE_LEN  8u
#define PER_POLL   8u

typedef struct {
    uint64_t  t_us;
    ip_addr_t addr;
    uint16_t  port;
    uint16_t  len;   /* the datagram's length; data holds its first 48 bytes */
    uint8_t   data[NTP_PKT_LEN];
} req_t;

static struct udp_pcb *s_pcb;
static ntp_server_t *s_srv;
static req_t s_q[QUEUE_LEN];
static volatile unsigned s_head, s_count; /* under the lwIP lock */
static ntp_wifi_stats_t s_st;

/* lwIP context (the CYW43 background), the lock held. */
static void recv_cb(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr, u16_t port)
{
    (void)arg;
    (void)pcb;
    const uint64_t t = time_us_64(); /* first: the arrival, before the copy */
    s_st.datagrams++;
    if (s_count >= QUEUE_LEN) {
        s_st.queue_full++;
        pbuf_free(p);
        return;
    }
    req_t *r = &s_q[(s_head + s_count) % QUEUE_LEN];
    r->t_us = t;
    ip_addr_copy(r->addr, *addr);
    r->port = port;
    r->len = p->tot_len;
    pbuf_copy_partial(p, r->data, NTP_PKT_LEN, 0);
    s_count++;
    pbuf_free(p);
}

bool ntp_wifi_init(ntp_server_t *srv)
{
    s_srv = srv;
    cyw43_arch_lwip_begin();
    s_pcb = udp_new();
    bool ok = s_pcb != NULL && udp_bind(s_pcb, IP_ANY_TYPE, (u16_t)NTP_PORT) == ERR_OK;
    if (ok) {
        udp_recv(s_pcb, recv_cb, NULL);
    }
    cyw43_arch_lwip_end();
    if (!ok) {
        printf("[ntp] no UDP PCB on Wi-Fi: no NTP server\n");
        return false;
    }
    printf("[ntp] NTP server on Wi-Fi port %u\n", (unsigned)NTP_PORT);
    return true;
}

bool ntp_wifi_poll(void)
{
    if (s_pcb == NULL) {
        return false;
    }
    bool worked = false;
    for (unsigned i = 0; i < PER_POLL; i++) {
        static req_t r; /* a copy, so the lock is not held while building */
        cyw43_arch_lwip_begin();
        const bool have = s_count > 0;
        if (have) {
            r = s_q[s_head];
            s_head = (s_head + 1u) % QUEUE_LEN;
            s_count--;
        }
        cyw43_arch_lwip_end();
        if (!have) {
            break;
        }
        worked = true;
        uint8_t out[NTP_PKT_LEN];
        if (!ntp_server_reply(s_srv, r.data, r.len, r.t_us, time_us_64(), out)) {
            continue;
        }
        cyw43_arch_lwip_begin();
        struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, NTP_PKT_LEN, PBUF_RAM);
        err_t e = ERR_MEM;
        if (p != NULL) {
            /* Just before the send: the CYW43 driver hands the frame to the
             * chip inside the call. Its own delay to the air is not measured. */
            ntp_server_stamp_tx(s_srv, out, time_us_64());
            memcpy(p->payload, out, NTP_PKT_LEN);
            e = udp_sendto(s_pcb, p, &r.addr, r.port);
            pbuf_free(p);
        }
        cyw43_arch_lwip_end();
        if (e != ERR_OK) {
            s_st.send_errors++;
        }
    }
    return worked;
}

void ntp_wifi_get_stats(ntp_wifi_stats_t *st) { *st = s_st; }
