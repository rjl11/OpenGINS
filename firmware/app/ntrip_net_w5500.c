#include "ntrip_net_w5500.h"

#if NTRIP_NET_HAS_W5500

#include <stdio.h>
#include <string.h>

#include "pico/time.h"

#include "dns_query.h"
#include "eth.h"
#include "w5500.h"

#define SOCK            ETH_NTRIP_SOCK
#define DNS_TRY_US      2000000u /* per query; the client's own connect timeout (10 s) bounds the whole */
#define DNS_TRIES       3u
#define KEEPALIVE_5S    3u       /* 15 s idle, as on lwIP; then the chip's retries (about 6 s) */
#define STAGE_LEN       1024u

typedef enum { W_IDLE = 0, W_DNS, W_CONNECTING, W_CONNECTED, W_ENDED } wstate_t;

static wstate_t s_st;
static w5500_t *s_w;           /* the chip while a session is open      */
static uint32_t s_gen;          /* eth_setup_gen() when the session opened */
static uint8_t  s_dns[4];
static char     s_host[DNS_NAME_MAX + 1];
static uint16_t s_port;
static uint16_t s_dns_id, s_seq;
static unsigned s_dns_tries;
static uint64_t s_dns_sent_us;
/* Bytes read out of the chip, not yet consumed. */
static uint8_t  s_stage[STAGE_LEN];
static size_t   s_off, s_len;
static bool     s_peer_closed;  /* FIN seen: closed once the bytes are taken */
static bool     s_ev_connected, s_ev_closed;
static ntrip_net_err_t s_ev_why;

/* A local port in 49152-65535, different for each socket opened. */
static uint16_t next_port(void)
{
    s_seq++;
    return (uint16_t)(49152u + (((uint32_t)time_us_64() ^ (uint32_t)s_seq * 7919u) & 0x3FFFu));
}

static void post_closed(ntrip_net_err_t why)
{
    if (s_st == W_ENDED || s_st == W_IDLE) return;
    s_st = W_ENDED;
    s_ev_why = why;
    s_ev_closed = true;
}

void ntrip_w5500_set_dns(const uint8_t ip[4]) { memcpy(s_dns, ip, 4); }

bool ntrip_w5500_ready(void) { return eth_w5500() != NULL; }

static bool start_tcp(const uint8_t ip[4])
{
    int rc = w5500_tcp_connect(s_w, SOCK, next_port(), ip, s_port, KEEPALIVE_5S);
    if (rc != W5500_OK) {
        printf("[ntrip] W5500 connect failed: %s\n", w5500_strerror(rc));
        return false;
    }
    s_st = W_CONNECTING;
    return true;
}

static bool send_query(void)
{
    static uint8_t q[DNS_QUERY_MAX];
    s_dns_id = (uint16_t)(time_us_64() ^ ((uint32_t)s_seq << 8));
    size_t n = dns_build_a_query(q, sizeof q, s_dns_id, s_host);
    if (n == 0) return false;
    int rc = w5500_udp_send(s_w, SOCK, s_dns, DNS_PORT, q, n);
    s_dns_sent_us = time_us_64();
    s_dns_tries++;
    /* BUSY: the previous try's ARP still runs; counted as a try anyway. */
    return rc == W5500_OK || rc == W5500_E_SEND_FAIL || rc == W5500_E_BUSY;
}

bool ntrip_w5500_open(const char *host, uint16_t port)
{
    ntrip_w5500_close();
    s_w = eth_w5500();
    if (s_w == NULL || host == NULL || strlen(host) > DNS_NAME_MAX) return false;
    s_gen = eth_setup_gen();
    s_port = port;
    s_ev_connected = s_ev_closed = false;
    uint8_t ip[4];
    if (dns_parse_ipv4(host, ip)) return start_tcp(ip);

    static const uint8_t k_none[4] = { 0, 0, 0, 0 };
    if (memcmp(s_dns, k_none, 4) == 0) {
        printf("[ntrip] no DNS server set for the W5500 (eth_dns)\n");
        return false;
    }
    snprintf(s_host, sizeof s_host, "%s", host);
    if (w5500_udp_open(s_w, SOCK, next_port()) != W5500_OK) return false;
    s_dns_tries = 0;
    s_st = W_DNS;
    if (!send_query()) {
        w5500_close(s_w, SOCK);
        s_st = W_IDLE;
        return false;
    }
    return true;
}

void ntrip_w5500_close(void)
{
    if (s_w != NULL && s_gen == eth_setup_gen() && eth_w5500() != NULL) {
        if (s_st == W_DNS) w5500_close(s_w, SOCK);
        else if (s_st == W_CONNECTING || s_st == W_CONNECTED || s_st == W_ENDED) w5500_tcp_disconnect(s_w, SOCK);
    }
    s_st = W_IDLE;
    s_w = NULL;
    s_off = s_len = 0;
    s_peer_closed = false;
    s_ev_connected = s_ev_closed = false;
}

/* The chip was set up again, or Ethernet is down: the socket is gone. */
static bool chip_lost(void)
{
    return s_w == NULL || s_gen != eth_setup_gen() || eth_w5500() == NULL;
}

static void poll_dns(void)
{
    static uint8_t buf[DNS_REPLY_MAX]; /* static: core 0's stack is tight (TODO.md) */
    uint8_t from[4];
    uint16_t from_port;
    for (unsigned i = 0; i < 4u; i++) {
        int n = w5500_udp_recv(s_w, SOCK, from, &from_port, buf, sizeof buf);
        if (n <= 0) break;
        if (memcmp(from, s_dns, 4) != 0 || from_port != DNS_PORT) continue;
        uint8_t ip[4];
        dns_rc_t rc = dns_parse_a_reply(buf, (size_t)n, s_dns_id, ip);
        if (rc == DNS_E_FORMAT) continue; /* an old try's answer, or junk */
        w5500_close(s_w, SOCK);
        if (rc != DNS_OK) {
            printf("[ntrip] DNS %s: %s\n", s_host, dns_rc_name(rc));
            post_closed(NTRIP_NET_DNS);
            return;
        }
        printf("[ntrip] DNS %s = %u.%u.%u.%u\n", s_host, ip[0], ip[1], ip[2], ip[3]);
        if (!start_tcp(ip)) post_closed(NTRIP_NET_ERROR);
        return;
    }
    if (time_us_64() - s_dns_sent_us >= DNS_TRY_US) {
        if (s_dns_tries >= DNS_TRIES || !send_query()) {
            printf("[ntrip] DNS %s: no answer from %u.%u.%u.%u\n", s_host, s_dns[0], s_dns[1], s_dns[2], s_dns[3]);
            w5500_close(s_w, SOCK);
            post_closed(NTRIP_NET_DNS);
        }
    }
}

static ntrip_net_err_t end_why(w5500_tcp_end_t end, bool was_connected)
{
    switch (end) {
    case W5500_TCP_END_TIMEOUT: return NTRIP_NET_TIMEOUT;
    case W5500_TCP_END_RESET:   return was_connected ? NTRIP_NET_RESET : NTRIP_NET_REFUSED;
    default:                    return NTRIP_NET_ERROR;
    }
}

/* Advances the session; called once per main-loop pass from the event read. */
static void poll_session(void)
{
    if (s_st == W_IDLE || s_st == W_ENDED) return;
    if (chip_lost()) {
        post_closed(NTRIP_NET_ERROR);
        return;
    }
    if (s_st == W_DNS) {
        poll_dns();
        return;
    }
    w5500_tcp_end_t end;
    const w5500_tcp_state_t t = w5500_tcp_poll(s_w, SOCK, &end);
    if (s_st == W_CONNECTING) {
        if (t == W5500_TCP_ESTABLISHED || t == W5500_TCP_PEER_CLOSED) {
            s_st = W_CONNECTED;
            s_ev_connected = true;
            s_peer_closed = t == W5500_TCP_PEER_CLOSED;
        } else if (t == W5500_TCP_CLOSED) {
            post_closed(end_why(end, false));
        }
        return;
    }
    /* Connected. */
    if (t == W5500_TCP_PEER_CLOSED) {
        s_peer_closed = true;
    } else if (t == W5500_TCP_CLOSED) {
        s_off = s_len = 0; /* reset or timed out: what is left is not worth sending on */
        post_closed(end_why(end, true));
    }
}

ntrip_net_ev_t ntrip_w5500_event(ntrip_net_err_t *why)
{
    poll_session();
    if (s_st == W_CONNECTED && s_peer_closed && ntrip_w5500_held() == 0) {
        post_closed(NTRIP_NET_CLOSED); /* after the bytes before the FIN */
    }
    if (s_ev_closed) {
        s_ev_closed = false;
        s_ev_connected = false;
        *why = s_ev_why;
        return NTRIP_NET_EV_CLOSED;
    }
    if (s_ev_connected) {
        s_ev_connected = false;
        return NTRIP_NET_EV_CONNECTED;
    }
    return NTRIP_NET_EV_NONE;
}

bool ntrip_w5500_send(const void *data, size_t len)
{
    if (s_st != W_CONNECTED || chip_lost()) return false;
    return w5500_tcp_send(s_w, SOCK, data, len) == W5500_OK;
}

size_t ntrip_w5500_peek(const uint8_t **p)
{
    if (s_off == s_len && s_st == W_CONNECTED && !chip_lost()) {
        int n = w5500_tcp_read(s_w, SOCK, s_stage, sizeof s_stage);
        s_off = 0;
        s_len = n > 0 ? (size_t)n : 0;
    }
    *p = s_stage + s_off;
    return s_len - s_off;
}

void ntrip_w5500_consume(size_t n)
{
    size_t avail = s_len - s_off;
    s_off += n < avail ? n : avail;
}

uint32_t ntrip_w5500_held(void)
{
    uint32_t h = (uint32_t)(s_len - s_off);
    if (s_st == W_CONNECTED && !chip_lost()) h += w5500_tcp_avail(s_w, SOCK);
    return h;
}

#endif /* NTRIP_NET_HAS_W5500 */
