#include "net_console.h"

#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "eth.h"

/* The main unit of the split (APP_ROLE=main) has console_link.c instead;
 * this file then runs on the network coprocessor. */
#if !APP_NET_COPROC

#if APP_WEB_BUILT
#include "lwip/pbuf.h"
#include "lwip/tcp.h"
#if APP_BOARD_HAS_WIFI
/* lwIP runs in the CYW43 background context: take its lock from the main
 * loop; the callbacks below run with it held (as in ntrip_net_lwip.c). */
#include "pico/cyw43_arch.h"
#define NET_LOCK()   cyw43_arch_lwip_begin()
#define NET_UNLOCK() cyw43_arch_lwip_end()
#else
/* A plain Pico 2: lwIP is polled from the main loop (eth_netif.c). */
#define NET_LOCK()   ((void)0)
#define NET_UNLOCK() ((void)0)
#endif
#define HAS_LWIP 1
#else
#define HAS_LWIP 0
#endif

/* The W5500's own sockets on a Pico 2 W (ETH_STACK=sockets); none on the
 * network coprocessor (NET_CONSOLE_NO_W5500). */
#ifdef NET_CONSOLE_NO_W5500
#define HAS_W5500 0
#else
#define HAS_W5500 (APP_BOARD_HAS_WIFI && !APP_ETH_LWIP)
#endif
#if HAS_W5500
#include "w5500.h"
#endif

#define KEEPALIVE_5S   2u        /* W5500: keep-alive every 10 s           */
#define W_POLL_US      10000u    /* W5500 socket state read every 10 ms    */

typedef enum { CLI_NONE = 0, CLI_LWIP, CLI_W5500 } cli_t;

static bool s_enabled;
static uint16_t s_port;
static cli_t s_cli;
static bool s_new;
static uint8_t s_peer[4];
static uint16_t s_peer_port;
static uint64_t s_since;
static uint32_t s_clients, s_replaced, s_out, s_in, s_out_prev, s_out_bps;
static uint64_t s_next_sec;
/* What a client sent just before it closed (e.g. field_log.py's "log off"):
 * still read after the close. */
static uint8_t s_last[64];
static uint32_t s_last_n, s_last_off;

/* ---- lwIP ---------------------------------------------------------------- */

#if HAS_LWIP
static bool s_lwip_ok;              /* lwIP runs */
static struct tcp_pcb *s_lpcb;      /* listening */
static uint16_t s_lport;            /* its port  */
static struct tcp_pcb *s_cpcb;      /* the client */
static struct pbuf *s_rx;           /* received, not yet read */
static uint16_t s_rx_off;
/* From the callbacks (lock held) to the main loop. */
static volatile bool s_ev_accept, s_ev_closed;

static void l_free_rx(void)
{
    if (s_rx != NULL) pbuf_free(s_rx);
    s_rx = NULL;
    s_rx_off = 0;
}

/* Lock held. */
static void l_drop_client(void)
{
    if (s_cpcb != NULL) {
        tcp_arg(s_cpcb, NULL);
        tcp_recv(s_cpcb, NULL);
        tcp_err(s_cpcb, NULL);
        if (tcp_close(s_cpcb) != ERR_OK) tcp_abort(s_cpcb);
        s_cpcb = NULL;
    }
    l_free_rx();
}

static void l_err_cb(void *arg, err_t err)
{
    (void)arg;
    (void)err;
    s_cpcb = NULL; /* already freed */
    s_ev_closed = true;
}

static err_t l_recv_cb(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err)
{
    (void)arg;
    (void)pcb;
    if (p == NULL) {
        s_ev_closed = true; /* the client closed its side */
        return ERR_OK;
    }
    if (err != ERR_OK) {
        pbuf_free(p);
        return ERR_OK;
    }
    if (s_rx == NULL) s_rx = p;
    else pbuf_cat(s_rx, p);
    return ERR_OK;
}

static err_t l_accept_cb(void *arg, struct tcp_pcb *newpcb, err_t err)
{
    (void)arg;
    if (err != ERR_OK || newpcb == NULL) return ERR_VAL;
    /* One client: the newer one wins. */
    if (s_cpcb != NULL) {
        l_drop_client();
        s_replaced++;
    }
    s_cpcb = newpcb;
    tcp_arg(newpcb, NULL);
    tcp_recv(newpcb, l_recv_cb);
    tcp_err(newpcb, l_err_cb);
    tcp_nagle_disable(newpcb); /* usb_log.c sends in pieces itself */
    /* A client gone without a FIN is noticed in about 30 s. */
    ip_set_option(newpcb, SOF_KEEPALIVE);
    newpcb->keep_idle = 15000;
    newpcb->keep_intvl = 5000;
    newpcb->keep_cnt = 3;
    s_ev_closed = false;
    s_ev_accept = true;
    return ERR_OK;
}

static void l_stop_listen(void)
{
    NET_LOCK();
    l_drop_client();
    if (s_lpcb != NULL) {
        tcp_accept(s_lpcb, NULL);
        tcp_close(s_lpcb);
        s_lpcb = NULL;
    }
    s_ev_accept = s_ev_closed = false;
    NET_UNLOCK();
    if (s_cli == CLI_LWIP) s_cli = CLI_NONE;
}

static void l_listen(uint16_t port)
{
    NET_LOCK();
    struct tcp_pcb *pcb = tcp_new_ip_type(IPADDR_TYPE_V4);
    bool ok = false;
    if (pcb != NULL) {
        ip_set_option(pcb, SOF_REUSEADDR);
        if (tcp_bind(pcb, IP4_ADDR_ANY, port) == ERR_OK) {
            struct tcp_pcb *l = tcp_listen_with_backlog(pcb, 1);
            if (l != NULL) {
                s_lpcb = l;
                s_lport = port;
                tcp_accept(l, l_accept_cb);
                ok = true;
            }
        }
        if (!ok) tcp_close(pcb); /* not freed by a failed bind or listen */
    }
    NET_UNLOCK();
    if (!ok) printf("[console] can't listen on TCP %u (lwIP)\n", (unsigned)port);
}
#endif /* HAS_LWIP */

/* ---- W5500 sockets --------------------------------------------------------- */

#if HAS_W5500
static bool s_wlisten;     /* the socket is open as a server */
static uint32_t s_wgen;    /* eth_setup_gen() it was opened in */
static uint16_t s_wport;
static uint64_t s_wnext;

static void w_close(void)
{
    struct w5500 *w = eth_w5500();
    if (s_wlisten && w != NULL && eth_setup_gen() == s_wgen) w5500_close(w, NET_CONSOLE_W5500_SOCK);
    s_wlisten = false;
    if (s_cli == CLI_W5500) s_cli = CLI_NONE;
}

static bool w_poll(uint64_t now)
{
    if (now < s_wnext) return false;
    s_wnext = now + W_POLL_US;
    struct w5500 *w = eth_w5500();
    if (w == NULL || !s_enabled) {
        if (w == NULL) s_wlisten = false; /* the chip is gone or down: so is the socket */
        if (s_cli == CLI_W5500) s_cli = CLI_NONE;
        if (s_enabled || !s_wlisten) return false;
        w_close();
        return true;
    }
    if (s_wlisten && (eth_setup_gen() != s_wgen || s_wport != s_port)) {
        /* Set up again (new addresses): the socket was closed with it. */
        if (eth_setup_gen() == s_wgen) w5500_close(w, NET_CONSOLE_W5500_SOCK);
        s_wlisten = false;
        if (s_cli == CLI_W5500) s_cli = CLI_NONE;
    }
    if (!s_wlisten) {
        if (w5500_tcp_listen(w, NET_CONSOLE_W5500_SOCK, s_port, KEEPALIVE_5S) != W5500_OK) {
            printf("[console] can't listen on TCP %u (W5500)\n", (unsigned)s_port);
            s_wnext = now + 1000000u;
            return true;
        }
        s_wlisten = true;
        s_wgen = eth_setup_gen();
        s_wport = s_port;
        return true;
    }
    w5500_tcp_state_t st = w5500_tcp_poll(w, NET_CONSOLE_W5500_SOCK, NULL);
    if (st == W5500_TCP_ESTABLISHED && s_cli != CLI_W5500) {
        /* A client on Ethernet: replaces one on lwIP. */
#if HAS_LWIP
        if (s_cli == CLI_LWIP) {
            NET_LOCK();
            l_drop_client();
            NET_UNLOCK();
            s_replaced++;
        }
#endif
        s_cli = CLI_W5500;
        s_new = true;
        s_clients++;
        s_since = now;
        w5500_tcp_peer(w, NET_CONSOLE_W5500_SOCK, s_peer, &s_peer_port);
        printf("[console] client %u.%u.%u.%u:%u on ethernet\n", s_peer[0], s_peer[1], s_peer[2], s_peer[3],
               (unsigned)s_peer_port);
        return true;
    }
    if (st == W5500_TCP_PEER_CLOSED || st == W5500_TCP_CLOSED) {
        /* The client left (or was never there and the socket closed):
         * listen again. */
        if (s_cli == CLI_W5500) {
            if (st == W5500_TCP_PEER_CLOSED) {
                int n = w5500_tcp_read(w, NET_CONSOLE_W5500_SOCK, s_last, sizeof s_last);
                s_last_n = n > 0 ? (uint32_t)n : 0u;
                s_last_off = 0;
            }
            printf("[console] client on ethernet left\n");
            s_cli = CLI_NONE;
        }
        w5500_tcp_disconnect(w, NET_CONSOLE_W5500_SOCK);
        s_wlisten = false;
        return true;
    }
    return false;
}
#endif /* HAS_W5500 */

/* ---- common -------------------------------------------------------------------- */

void net_console_init(bool lwip)
{
#if HAS_LWIP
    s_lwip_ok = lwip;
#else
    (void)lwip;
#endif
    s_next_sec = 0;
}

void net_console_apply(const settings_t *s)
{
    bool en = s->net_console != 0 && s->net_console_port != 0;
    uint16_t port = s->net_console_port;
    if (en == s_enabled && port == s_port) return;
#if HAS_LWIP
    if (s_lpcb != NULL) l_stop_listen();
#endif
    s_enabled = en;
    s_port = port;
#if HAS_W5500
    /* w_poll() opens or closes the socket. */
    s_wnext = 0;
#endif
#if HAS_LWIP
    if (en && s_lwip_ok) l_listen(port);
#endif
    if (en) printf("[console] network console on TCP %u\n", (unsigned)port);
    else printf("[console] network console off\n");
}

bool net_console_poll(uint64_t now)
{
    bool worked = false;
#if HAS_LWIP
    if (s_ev_accept || s_ev_closed) {
        NET_LOCK();
        bool acc = s_ev_accept, closed = s_ev_closed;
        s_ev_accept = s_ev_closed = false;
        if (closed) {
            if (s_rx != NULL) {
                uint32_t n = s_rx->tot_len - s_rx_off;
                if (n > sizeof s_last) n = sizeof s_last;
                s_last_n = pbuf_copy_partial(s_rx, s_last, (u16_t)n, s_rx_off);
                s_last_off = 0;
            }
            l_drop_client();
        }
        ip_addr_t ip = { 0 };
        uint16_t port = 0;
        if (acc && s_cpcb != NULL) {
            ip = s_cpcb->remote_ip;
            port = s_cpcb->remote_port;
        }
        NET_UNLOCK();
        if (closed && s_cli == CLI_LWIP) {
            printf("[console] client left\n");
            s_cli = CLI_NONE;
        }
        if (acc && !closed) {
#if HAS_W5500
            if (s_cli == CLI_W5500 && s_wlisten) {
                /* The Ethernet client is replaced: listen there again. */
                struct w5500 *w = eth_w5500();
                if (w != NULL) w5500_tcp_disconnect(w, NET_CONSOLE_W5500_SOCK);
                s_wlisten = false;
                s_replaced++;
            }
#endif
            s_cli = CLI_LWIP;
            s_new = true;
            s_clients++;
            s_since = now;
            const uint32_t a = ip4_addr_get_u32(ip_2_ip4(&ip));
            memcpy(s_peer, &a, 4);
            s_peer_port = port;
            printf("[console] client %u.%u.%u.%u:%u on %s\n", s_peer[0], s_peer[1], s_peer[2], s_peer[3],
                   (unsigned)port, APP_BOARD_HAS_WIFI ? "wifi" : "ethernet");
        }
        worked = true;
    }
#endif
#if HAS_W5500
    worked |= w_poll(now);
#endif
    if (now >= s_next_sec) {
        s_out_bps = s_out - s_out_prev;
        s_out_prev = s_out;
        s_next_sec = now + 1000000u;
    }
    return worked;
}

bool net_console_connected(void) { return s_cli != CLI_NONE; }

bool net_console_take_new(void)
{
    bool n = s_new;
    s_new = false;
    return n;
}

uint32_t net_console_room(void)
{
#if HAS_LWIP
    if (s_cli == CLI_LWIP) {
        NET_LOCK();
        uint32_t room = 0;
        if (s_cpcb != NULL && tcp_sndqueuelen(s_cpcb) < TCP_SND_QUEUELEN - 2) room = tcp_sndbuf(s_cpcb);
        NET_UNLOCK();
        return room;
    }
#endif
#if HAS_W5500
    if (s_cli == CLI_W5500) {
        struct w5500 *w = eth_w5500();
        return w != NULL ? w5500_tcp_room(w, NET_CONSOLE_W5500_SOCK) : 0u;
    }
#endif
    return 0;
}

uint32_t net_console_write(const void *data, uint32_t len)
{
    if (len == 0) return 0;
#if HAS_LWIP
    if (s_cli == CLI_LWIP) {
        uint32_t took = 0;
        NET_LOCK();
        if (s_cpcb != NULL) {
            uint32_t room = tcp_sndbuf(s_cpcb);
            uint32_t n = len < room ? len : room;
            if (n > 0 && tcp_write(s_cpcb, data, (u16_t)n, TCP_WRITE_FLAG_COPY) == ERR_OK) {
                tcp_output(s_cpcb);
                took = n;
            }
        }
        NET_UNLOCK();
        s_out += took;
        return took;
    }
#endif
#if HAS_W5500
    if (s_cli == CLI_W5500) {
        struct w5500 *w = eth_w5500();
        if (w == NULL || w5500_tcp_send(w, NET_CONSOLE_W5500_SOCK, data, len) != W5500_OK) return 0;
        s_out += len;
        return len;
    }
#endif
    (void)data;
    return 0;
}

uint32_t net_console_read(void *buf, uint32_t cap)
{
    if (s_last_off < s_last_n) {
        uint32_t n = s_last_n - s_last_off;
        if (n > cap) n = cap;
        memcpy(buf, &s_last[s_last_off], n);
        s_last_off += n;
        s_in += n;
        return n;
    }
#if HAS_LWIP
    if (s_cli == CLI_LWIP) {
        uint32_t n = 0;
        NET_LOCK();
        if (s_rx != NULL && s_cpcb != NULL) {
            uint32_t avail = s_rx->tot_len - s_rx_off;
            n = avail < cap ? avail : cap;
            pbuf_copy_partial(s_rx, buf, (u16_t)n, s_rx_off);
            uint32_t off = s_rx_off + n;
            /* Free the pbufs read to the end. */
            while (s_rx != NULL && off >= s_rx->len) {
                off -= s_rx->len;
                struct pbuf *next = s_rx->next;
                if (next != NULL) pbuf_ref(next);
                pbuf_free(s_rx);
                s_rx = next;
            }
            s_rx_off = (uint16_t)off;
            tcp_recved(s_cpcb, (u16_t)n);
        }
        NET_UNLOCK();
        s_in += n;
        return n;
    }
#endif
#if HAS_W5500
    if (s_cli == CLI_W5500) {
        struct w5500 *w = eth_w5500();
        if (w == NULL) return 0;
        int n = w5500_tcp_read(w, NET_CONSOLE_W5500_SOCK, buf, cap);
        if (n <= 0) return 0;
        s_in += (uint32_t)n;
        return (uint32_t)n;
    }
#endif
    (void)buf;
    (void)cap;
    return 0;
}

void net_console_status(net_console_status_t *out, uint64_t now)
{
    memset(out, 0, sizeof *out);
    out->enabled = s_enabled;
    out->port = s_port;
#if HAS_LWIP
    out->lwip = s_lpcb != NULL;
#endif
#if HAS_W5500
    out->w5500 = s_wlisten;
#endif
    out->connected = s_cli != CLI_NONE;
    out->via = s_cli == CLI_W5500 ? "ethernet" : s_cli == CLI_LWIP ? (APP_BOARD_HAS_WIFI ? "wifi" : "ethernet") : "";
    if (out->connected) {
        memcpy(out->peer, s_peer, 4);
        out->peer_port = s_peer_port;
        out->connected_s = (uint32_t)((now - s_since) / 1000000u);
    }
    out->clients = s_clients;
    out->replaced = s_replaced;
    out->bytes_out = s_out;
    out->bytes_in = s_in;
    out->out_per_s = s_out_bps;
}
#endif /* !APP_NET_COPROC */
