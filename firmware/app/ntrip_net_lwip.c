#include "ntrip_net.h"

#include <string.h>

#include "lwip/dns.h"
#include "lwip/ip_addr.h"
#include "lwip/netif.h"
#include "lwip/pbuf.h"
#include "lwip/tcp.h"

#include "app_config.h"
#include "ntrip_net_w5500.h"

#if APP_BOARD_HAS_WIFI
/* lwIP runs in the CYW43 background context: take its lock from the main
 * loop; the callbacks below run with it held. */
#include "pico/cyw43_arch.h"
#define NET_LOCK()   cyw43_arch_lwip_begin()
#define NET_UNLOCK() cyw43_arch_lwip_end()
#else
/* A plain Pico 2: lwIP is polled from the main loop (eth_netif.c), so the
 * callbacks run in the main loop too. */
#include "eth_netif.h"
#define NET_LOCK()   ((void)0)
#define NET_UNLOCK() ((void)0)
#endif

static struct tcp_pcb *s_pcb;
static struct netif   *s_nif;     /* the network ntrip_net_ready() chose */
static uint16_t s_port;
static uint32_t s_gen;            /* bumped by every open and close: stale DNS answers are ignored */
static bool     s_resolving;
static struct pbuf *s_rx;         /* received, not yet consumed */
static uint16_t s_rx_off;         /* consumed bytes of s_rx's first pbuf */
static uint32_t s_held;
/* Events from the lwIP callbacks, read by the main loop. */
static volatile bool s_ev_connected, s_ev_closed;
static volatile ntrip_net_err_t s_ev_why;

#if NTRIP_NET_HAS_W5500
/* A Pico 2 W with the W5500 on its own sockets: ntrip_net_ready() picks
 * Wi-Fi or the W5500 (ntrip_net_w5500.c), and the calls below go to the
 * one the open session is on. */
static bool s_use_eth;   /* ready() last chose the W5500           */
static bool s_open;      /* a session is open (open() .. close())  */
static bool s_open_eth;  /* ... on the W5500                       */
#define ON_ETH() (s_open && s_open_eth)
#else
#define ON_ETH() false
#endif

static bool usable(struct netif *n)
{
    return n != NULL && netif_is_up(n) && netif_is_link_up(n) && !ip4_addr_isany_val(*netif_ip4_addr(n));
}

void ntrip_net_init(void) {}

bool ntrip_net_ready(unsigned which, const char **name)
{
    struct netif *n = NULL;
#if NTRIP_NET_HAS_W5500
    n = &cyw43_state.netif[CYW43_ITF_STA];
    NET_LOCK();
    const bool wifi = which != NTRIP_NET_ETHERNET && usable(n);
    NET_UNLOCK();
    const bool eth = which != NTRIP_NET_WIFI && ntrip_w5500_ready();
    if (s_open && (s_open_eth ? !eth : !wifi)) {
        /* The open session's network is gone: report no network once, so
         * the client closes the session; with auto the next pass offers
         * the other network, if it is up. */
        ntrip_net_close();
        *name = s_open_eth ? "ethernet" : "wifi";
        s_nif = NULL;
        return false;
    }
    /* Auto takes Wi-Fi for a new session; an open one stays where it is. */
    s_use_eth = s_open ? s_open_eth : (eth && !wifi);
    s_nif = wifi ? n : NULL;
    *name = s_use_eth ? "ethernet" : wifi ? "wifi" : which == NTRIP_NET_ETHERNET ? "ethernet"
          : which == NTRIP_NET_WIFI ? "wifi" : "wifi or ethernet";
    return s_use_eth || wifi;
#else
#if APP_BOARD_HAS_WIFI
    if (which == NTRIP_NET_ETHERNET) {
        *name = "ethernet needs ETH_STACK=sockets on a pico2_w";
        s_nif = NULL;
        return false;
    }
    n = &cyw43_state.netif[CYW43_ITF_STA];
    *name = "wifi";
#else
    if (which == NTRIP_NET_WIFI) {
        *name = "no wifi on a pico2";
        s_nif = NULL;
        return false;
    }
    n = eth_netif_get();
    *name = "ethernet";
#endif
    NET_LOCK();
    bool ok = usable(n);
    NET_UNLOCK();
    s_nif = ok ? n : NULL;
    return ok;
#endif /* NTRIP_NET_HAS_W5500 */
}

static void free_rx(void)
{
    if (s_rx != NULL) pbuf_free(s_rx);
    s_rx = NULL;
    s_rx_off = 0;
    s_held = 0;
}

static void post_closed(ntrip_net_err_t why)
{
    s_ev_why = why;
    s_ev_closed = true;
}

/* Detaches and closes the pcb; lock held. */
static void drop_pcb(void)
{
    if (s_pcb == NULL) return;
    tcp_arg(s_pcb, NULL);
    tcp_recv(s_pcb, NULL);
    tcp_err(s_pcb, NULL);
    tcp_sent(s_pcb, NULL);
    if (tcp_close(s_pcb) != ERR_OK) tcp_abort(s_pcb);
    s_pcb = NULL;
}

/* ---- lwIP callbacks (lock held) ------------------------------------------------ */

static void err_cb(void *arg, err_t err)
{
    (void)arg;
    /* The pcb is already freed. */
    bool connected = s_ev_connected;
    s_pcb = NULL;
    post_closed(err == ERR_RST ? (connected ? NTRIP_NET_RESET : NTRIP_NET_REFUSED) :
                err == ERR_ABRT ? NTRIP_NET_TIMEOUT : err == ERR_CLSD ? NTRIP_NET_CLOSED : NTRIP_NET_ERROR);
}

static err_t recv_cb(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err)
{
    (void)arg;
    (void)pcb;
    if (p == NULL) {
        post_closed(NTRIP_NET_CLOSED); /* the caster closed its side */
        return ERR_OK;
    }
    if (err != ERR_OK) {
        pbuf_free(p);
        return ERR_OK;
    }
    s_held += p->tot_len;
    if (s_rx == NULL) s_rx = p;
    else pbuf_cat(s_rx, p);
    return ERR_OK;
}

static err_t connected_cb(void *arg, struct tcp_pcb *pcb, err_t err)
{
    (void)arg;
    if (err != ERR_OK) {
        post_closed(NTRIP_NET_ERROR);
        return ERR_OK;
    }
    tcp_nagle_disable(pcb);
    s_ev_connected = true;
    return ERR_OK;
}

static void start_connect(const ip_addr_t *ip)
{
    s_pcb = tcp_new_ip_type(IPADDR_TYPE_V4);
    if (s_pcb == NULL) {
        post_closed(NTRIP_NET_ERROR);
        return;
    }
    if (s_nif != NULL) tcp_bind_netif(s_pcb, s_nif);
    tcp_arg(s_pcb, NULL);
    tcp_err(s_pcb, err_cb);
    tcp_recv(s_pcb, recv_cb);
    /* Find a dead path in about 30 s even when the caster is quiet. */
    ip_set_option(s_pcb, SOF_KEEPALIVE);
    s_pcb->keep_idle = 15000;
    s_pcb->keep_intvl = 5000;
    s_pcb->keep_cnt = 3;
    if (tcp_connect(s_pcb, ip, s_port, connected_cb) != ERR_OK) {
        tcp_abort(s_pcb);
        s_pcb = NULL;
        post_closed(NTRIP_NET_ERROR);
    }
}

static void dns_cb(const char *name, const ip_addr_t *ip, void *arg)
{
    (void)name;
    if ((uint32_t)(uintptr_t)arg != s_gen || !s_resolving) return; /* closed or reopened meanwhile */
    s_resolving = false;
    if (ip == NULL) {
        post_closed(NTRIP_NET_DNS);
        return;
    }
    start_connect(ip);
}

/* ---- main loop ------------------------------------------------------------------ */

bool ntrip_net_open(const char *host, uint16_t port)
{
    ntrip_net_close();
#if NTRIP_NET_HAS_W5500
    if (s_use_eth) {
        s_open = s_open_eth = ntrip_w5500_open(host, port);
        return s_open;
    }
#endif
    if (s_nif == NULL) return false;
    NET_LOCK();
    s_gen++;
    s_port = port;
    s_ev_connected = s_ev_closed = false;
    ip_addr_t ip;
    s_resolving = true;
    err_t e = dns_gethostbyname(host, &ip, dns_cb, (void *)(uintptr_t)s_gen);
    bool ok = true;
    if (e == ERR_OK) {
        s_resolving = false;
        start_connect(&ip);
    } else if (e != ERR_INPROGRESS) {
        s_resolving = false;
        ok = false;
    }
    NET_UNLOCK();
#if NTRIP_NET_HAS_W5500
    s_open = ok;
    s_open_eth = false;
#endif
    return ok;
}

void ntrip_net_close(void)
{
#if NTRIP_NET_HAS_W5500
    if (ON_ETH()) ntrip_w5500_close();
    s_open = s_open_eth = false;
#endif
    NET_LOCK();
    s_gen++;
    s_resolving = false;
    drop_pcb();
    free_rx();
    s_ev_connected = s_ev_closed = false;
    NET_UNLOCK();
}

bool ntrip_net_send(const void *data, size_t len)
{
#if NTRIP_NET_HAS_W5500
    if (ON_ETH()) return ntrip_w5500_send(data, len);
#endif
    bool ok = false;
    NET_LOCK();
    if (s_pcb != NULL && len <= tcp_sndbuf(s_pcb) &&
        tcp_write(s_pcb, data, (u16_t)len, TCP_WRITE_FLAG_COPY) == ERR_OK) {
        tcp_output(s_pcb);
        ok = true;
    }
    NET_UNLOCK();
    return ok;
}

ntrip_net_ev_t ntrip_net_event(ntrip_net_err_t *why)
{
#if NTRIP_NET_HAS_W5500
    if (ON_ETH()) return ntrip_w5500_event(why);
#endif
    ntrip_net_ev_t ev = NTRIP_NET_EV_NONE;
    NET_LOCK();
    if (s_ev_closed && s_held == 0) {
        /* Reported once the bytes before it are taken. */
        s_ev_closed = false;
        *why = s_ev_why;
        ev = NTRIP_NET_EV_CLOSED;
    } else if (s_ev_connected && s_pcb != NULL && !s_ev_closed) {
        /* Report the connect once: keep the flag (err_cb reads it), mark it seen. */
        static uint32_t seen_gen;
        if (seen_gen != s_gen) {
            seen_gen = s_gen;
            ev = NTRIP_NET_EV_CONNECTED;
        }
    }
    NET_UNLOCK();
    return ev;
}

size_t ntrip_net_peek(const uint8_t **p)
{
#if NTRIP_NET_HAS_W5500
    if (ON_ETH()) return ntrip_w5500_peek(p);
#endif
    size_t n = 0;
    NET_LOCK();
    if (s_rx != NULL) {
        *p = (const uint8_t *)s_rx->payload + s_rx_off;
        n = s_rx->len - s_rx_off;
    }
    NET_UNLOCK();
    return n;
}

void ntrip_net_consume(size_t n)
{
    if (n == 0) return;
#if NTRIP_NET_HAS_W5500
    if (ON_ETH()) {
        ntrip_w5500_consume(n);
        return;
    }
#endif
    NET_LOCK();
    size_t left = n;
    while (left > 0 && s_rx != NULL) {
        size_t avail = s_rx->len - s_rx_off;
        size_t k = left < avail ? left : avail;
        s_rx_off += (uint16_t)k;
        left -= k;
        if (s_rx_off >= s_rx->len) {
            struct pbuf *next = s_rx->next;
            if (next != NULL) pbuf_ref(next);
            pbuf_free(s_rx); /* frees the head only: next holds its own reference */
            s_rx = next;
            s_rx_off = 0;
        }
    }
    size_t used = n - left;
    s_held -= (uint32_t)used;
    if (s_pcb != NULL) {
        while (used > 0) {
            u16_t k = used > 0xFFFFu ? 0xFFFFu : (u16_t)used;
            tcp_recved(s_pcb, k);
            used -= k;
        }
    }
    NET_UNLOCK();
}

uint32_t ntrip_net_held(void)
{
#if NTRIP_NET_HAS_W5500
    if (ON_ETH()) return ntrip_w5500_held();
#endif
    return s_held;
}

void ntrip_net_set_dns(const uint8_t ip[4])
{
#if NTRIP_NET_HAS_W5500
    ntrip_w5500_set_dns(ip);
#endif
#if !APP_BOARD_HAS_WIFI
    ip_addr_t a;
    IP_ADDR4(&a, ip[0], ip[1], ip[2], ip[3]);
    dns_setserver(0, &a);
#else
    (void)ip;
#endif
}
