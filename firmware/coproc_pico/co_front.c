#include "co_front.h"

#include <string.h>

#include "app_config.h"
#include "eth.h"
#include "front_link.h"
#include "link_co.h"
#include "link_msg.h"
#include "lwip/ip_addr.h"
#include "lwip/pbuf.h"
#include "lwip/udp.h"
#include "net_console.h"
#include "pico/cyw43_arch.h"
#include "pico/time.h"

#define RXQ          8u     /* datagrams waiting for the main loop (power of two) */
#define DGRAM_MAX    (LINK_MSG_MAX - sizeof(link_udp_rx_t))
#define STATUS_PERIOD_US 1000000u

typedef struct {
    uint64_t t_us;
    uint8_t  ip[4];
    uint16_t port;
    uint16_t len;
    uint8_t  data[DGRAM_MAX];
} dgram_t;

static co_front_status_t s_st;
static struct udp_pcb *s_pcb;
static dgram_t s_q[RXQ];
static volatile uint32_t s_q_head, s_q_tail; /* head: lwIP context; tail: main loop */
static volatile uint32_t s_q_dropped;
static bool s_lwip;
static bool s_new_due;
static uint64_t s_status_at;
static front_send_fn s_eth_send;  /* eth.c's socket for the front unit */
static uint64_t s_eth_sync_until; /* a time reply may come over the W5500 */

#define ETH_SYNC_WAIT_US 100000u

/* ---- front_link.h for eth.c ----------------------------------------------
 * The front unit's logic is on the main unit (core/front_link.c); here
 * eth.c's calls only move its datagrams over the link, as for Wi-Fi. */

void front_link_set_via(front_via_t via, front_send_fn send, front_up_fn up)
{
    (void)up;
    if (via == FRONT_VIA_ETH) {
        s_eth_send = send;
    }
}

/* Main loop (eth_poll()): straight onto the link, stamped in main time. */
void front_link_rx(front_via_t via, const uint8_t ip[4], uint16_t port, const uint8_t *buf, size_t n,
                   uint64_t t_rx)
{
    (void)via;
    link_t *l = link_co_link();
    if (!link_ready(l) || n > DGRAM_MAX) {
        s_st.udp_rx_dropped++;
        return;
    }
    uint8_t msg[LINK_MSG_MAX];
    link_udp_rx_t h;
    memset(&h, 0, sizeof h);
    uint64_t tm;
    if (link_co_to_main(t_rx, &tm)) {
        h.valid = 1;
        h.t_main_us = tm;
    } else {
        s_st.udp_rx_unstamped++;
    }
    h.via = LINK_VIA_ETH;
    memcpy(h.ip, ip, 4);
    h.port = port;
    memcpy(msg, &h, sizeof h);
    memcpy(msg + sizeof h, buf, n);
    if (link_send_dgram(l, LINK_MSG_UDP_RX, msg, (uint16_t)(sizeof h + n))) {
        s_st.udp_rx++;
        s_st.eth_rx++;
    } else {
        s_st.udp_rx_dropped++;
    }
}

bool front_link_sync_pending(uint64_t now) { return (int64_t)(s_eth_sync_until - now) > 0; }

/* ---- the front unit's UDP ----------------------------------------------- */

/* lwIP context (the CYW43's background work): stamp, copy, queue. */
static void recv_cb(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr, u16_t port)
{
    (void)arg;
    (void)pcb;
    uint64_t t = time_us_64();
    if (s_q_head - s_q_tail >= RXQ || p->tot_len > DGRAM_MAX || !IP_IS_V4(addr)) {
        s_q_dropped++;
        pbuf_free(p);
        return;
    }
    dgram_t *d = &s_q[s_q_head & (RXQ - 1u)];
    d->t_us = t;
    uint32_t a = ip4_addr_get_u32(ip_2_ip4(addr));
    memcpy(d->ip, &a, 4);
    d->port = port;
    d->len = pbuf_copy_partial(p, d->data, p->tot_len, 0);
    pbuf_free(p);
    s_q_head++;
}

static bool usable(struct netif *n)
{
    return n != NULL && netif_is_up(n) && netif_is_link_up(n) && !ip4_addr_isany_val(*netif_ip4_addr(n));
}

/* Lock held. */
static bool send_one(const ip_addr_t *dst, uint16_t port, const uint8_t *d, size_t n, struct netif *nif,
                     uint64_t *t_sent)
{
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, (u16_t)n, PBUF_RAM);
    if (p == NULL) {
        return false;
    }
    memcpy(p->payload, d, n);
    *t_sent = time_us_64(); /* as front_wifi.c: just before the driver takes it */
    err_t e = nif ? udp_sendto_if(s_pcb, p, dst, port, nif) : udp_sendto(s_pcb, p, dst, port);
    pbuf_free(p);
    return e == ERR_OK;
}

static void on_udp_tx(link_t *l, const link_msg_t *m)
{
    link_udp_tx_t h;
    if (m->len <= sizeof h) {
        return;
    }
    memcpy(&h, m->data, sizeof h);
    const uint8_t *d = m->data + sizeof h;
    size_t n = m->len - sizeof h;
    uint64_t t_sent = 0;
    bool ok = false;
    if (h.flags & LINK_UDP_ETH) {
        /* The W5500's front socket; t_sent from its SEND command. */
        if (s_eth_send != NULL && eth_up()) {
            bool any = h.ip[0] | h.ip[1] | h.ip[2] | h.ip[3];
            ok = s_eth_send(any ? h.ip : NULL, h.port, d, n, &t_sent) == FRONT_TX_SENT;
        }
        if (ok) {
            s_st.eth_tx++;
            if (h.flags & LINK_UDP_STAMP) {
                s_eth_sync_until = time_us_64() + ETH_SYNC_WAIT_US;
            }
        }
        goto sent;
    }
    if (s_pcb == NULL) {
        return;
    }
    cyw43_arch_lwip_begin();
    if (h.ip[0] | h.ip[1] | h.ip[2] | h.ip[3]) {
        ip_addr_t dst;
        IP_ADDR4(&dst, h.ip[0], h.ip[1], h.ip[2], h.ip[3]);
        ok = send_one(&dst, h.port, d, n, NULL, &t_sent);
    } else {
        static const int k_itf[2] = { CYW43_ITF_STA, CYW43_ITF_AP };
        for (int i = 0; i < 2; i++) {
            struct netif *nif = &cyw43_state.netif[k_itf[i]];
            if (!usable(nif)) {
                continue;
            }
            ip_addr_t b;
            ip_addr_set_ip4_u32(&b, ip4_addr_get_u32(netif_ip4_addr(nif)) |
                                        ~ip4_addr_get_u32(netif_ip4_netmask(nif)));
            ok |= send_one(&b, h.port, d, n, nif, &t_sent);
        }
    }
    cyw43_arch_lwip_end();
sent:
    if (!ok) {
        s_st.udp_tx_errors++;
        return;
    }
    s_st.udp_tx++;
    if (h.flags & LINK_UDP_STAMP) {
        link_udp_stamp_t st = { .seq = h.seq, .valid = 0, .t_main_us = 0 };
        uint64_t tm;
        if (link_co_to_main(t_sent, &tm)) {
            st.valid = 1;
            st.t_main_us = tm;
        }
        if (link_send_dgram(l, LINK_MSG_UDP_STAMP, &st, sizeof st)) {
            s_st.stamps++;
        }
    }
}

static void udp_rx_poll(link_t *l)
{
    while (s_q_tail != s_q_head) {
        if (!link_ready(l)) {
            s_q_tail = s_q_head; /* nobody to give them to */
            return;
        }
        const dgram_t *d = &s_q[s_q_tail & (RXQ - 1u)];
        uint8_t msg[LINK_MSG_MAX];
        link_udp_rx_t h;
        memset(&h, 0, sizeof h);
        uint64_t tm;
        if (link_co_to_main(d->t_us, &tm)) {
            h.valid = 1;
            h.t_main_us = tm;
        } else {
            s_st.udp_rx_unstamped++;
        }
        memcpy(h.ip, d->ip, 4);
        h.port = d->port;
        memcpy(msg, &h, sizeof h);
        memcpy(msg + sizeof h, d->data, d->len);
        if (!link_send_dgram(l, LINK_MSG_UDP_RX, msg, (uint16_t)(sizeof h + d->len))) {
            return; /* the datagram frame is full: next pass */
        }
        s_st.udp_rx++;
        s_q_tail++;
    }
}

/* ---- the console --------------------------------------------------------- */

static void console_poll(link_t *l, uint64_t now)
{
    net_console_poll(now);
    link_set_rx_room(l, LINK_ST_CONSOLE, net_console_room());
    if (!link_ready(l)) {
        return;
    }
    if (net_console_take_new()) {
        s_new_due = true;
    }
    if (s_new_due && link_send(l, LINK_ST_CONTROL, LINK_MSG_CONSOLE_NEW, NULL, 0)) {
        s_new_due = false;
    }
    /* From the client to the main unit, as far as its ring has room. */
    for (int i = 0; i < 4; i++) {
        uint32_t room = link_send_room(l, LINK_ST_CONSOLE);
        if (room == 0) {
            break;
        }
        uint8_t b[LINK_MSG_MAX];
        uint32_t n = net_console_read(b, room < sizeof b ? room : sizeof b);
        if (n == 0) {
            break;
        }
        if (link_send(l, LINK_ST_CONSOLE, LINK_MSG_CONSOLE, b, (uint16_t)n)) {
            s_st.console_in += n;
        }
    }
}

static void send_status(link_t *l)
{
    net_console_status_t c;
    net_console_status(&c, time_us_64());
    link_console_status_t o;
    memset(&o, 0, sizeof o);
    o.enabled = c.enabled;
    o.lwip = c.lwip;
    o.connected = c.connected;
    o.port = c.port;
    o.peer_port = c.peer_port;
    memcpy(o.peer, c.peer, 4);
    o.connected_s = c.connected_s;
    o.clients = c.clients;
    o.replaced = c.replaced;
    o.bytes_out = c.bytes_out;
    o.bytes_in = c.bytes_in;
    o.out_per_s = c.out_per_s;
    strncpy(o.via, c.via ? c.via : "", sizeof o.via - 1u);
    link_send_dgram(l, LINK_MSG_CONSOLE_STATUS, &o, sizeof o);
}

/* ---- public -------------------------------------------------------------- */

void co_front_init(bool lwip)
{
    s_lwip = lwip;
    net_console_init(lwip);
    if (!lwip) {
        return;
    }
    cyw43_arch_lwip_begin();
    s_pcb = udp_new();
    if (s_pcb) {
        ip_set_option(s_pcb, SOF_BROADCAST);
        if (udp_bind(s_pcb, IP_ADDR_ANY, APP_ETH_FRONT_PORT) == ERR_OK) {
            udp_recv(s_pcb, recv_cb, NULL);
        } else {
            udp_remove(s_pcb);
            s_pcb = NULL;
        }
    }
    cyw43_arch_lwip_end();
}

void co_front_apply(const settings_t *s) { net_console_apply(s); }

void co_front_on_msg(const link_msg_t *m)
{
    if (m->type == LINK_MSG_UDP_TX) {
        on_udp_tx(link_co_link(), m);
    } else if (m->type == LINK_MSG_CONSOLE) {
        uint32_t n = net_console_write(m->data, m->len);
        s_st.console_out += n; /* the credit was its room: n == m->len */
    }
}

void co_front_on_peer_new(void) { s_new_due = false; }

void co_front_poll(link_t *l, uint64_t now)
{
    s_st.udp_rx_dropped = s_q_dropped;
    udp_rx_poll(l);
    if (s_lwip) {
        console_poll(l, now);
    }
    if (now - s_status_at >= STATUS_PERIOD_US && link_ready(l)) {
        s_status_at = now;
        send_status(l);
    }
}

void co_front_get_status(co_front_status_t *s) { *s = s_st; }
