#include "eth.h"
#include "net_console.h"

#include <stdio.h>
#include <string.h>

#include "pico/time.h"
#include "pico/unique_id.h"

#include "aog_pgn.h"
#include "app_config.h"
/* The coprocessor builds this file with its own pins (BOARD_PINS_FILE,
 * coproc_pico/board_pins.h); a quoted include would find this folder's. */
#ifdef BOARD_PINS_FILE
#include BOARD_PINS_FILE
#else
#include "board_pins.h"
#endif
#include "flow_link.h"
#include "front_link.h"
#include "rtcm_frame.h"
#include "w5500.h"
#if APP_ETH_LWIP
#include "lwip/pbuf.h"
#include "lwip/udp.h"

#include "eth_netif.h"
#endif

#define AOG_PORT          8888u    /* module PGNs from AgIO / AgOpenWeb */
#define AOG_REPLY_PORT    9999u
#define FRONT_DGRAM_MAX   160u     /* a flow_link frame is at most 135 bytes */
#define RETRY_US          5000000u /* fitted, but no chip: try again */
#define PHY_PERIOD_US     250000u
#define RTCM_PERIOD_US    1000u    /* datagrams come >= 10 ms apart (plan) */
#define RTCM_PER_POLL     8u
#define FRONT_PER_POLL    8u
#define RTCM_DGRAM_MAX    600u     /* AgOpenWeb: <= 256, bridge ceiling 512 */
#define NTP_SOCK          5u       /* the NTP server's W5500 socket (sockets) */
#define NTP_PER_POLL      4u

/* The five UDP channels. With the chip's own sockets (ETH_STACK=sockets)
 * the channel number is the W5500 socket; with lwIP (ETH_STACK=lwip) each
 * is a UDP PCB on the MACRAW netif. The NMEA channel sends from
 * APP_NMEA_ETH_PORT to the port in the settings, and receives nothing. */
enum { CH_PAOGI = 0, CH_RTCM, CH_FRONT, CH_AOG, CH_NMEA, CH_COUNT };
static const uint16_t k_ch_port[CH_COUNT] = {
    (uint16_t)APP_ETH_PAOGI_PORT, (uint16_t)APP_ETH_RTCM_PORT, (uint16_t)APP_ETH_FRONT_PORT, (uint16_t)AOG_PORT,
    (uint16_t)APP_NMEA_ETH_PORT,
};

static w5500_t        s_w;
static bool           s_pins_used;   /* we have driven the pins since boot */
static bool           s_dirty;       /* settings changed: apply on the next poll */
static bool           s_fitted;
static uint8_t        s_ip[4], s_mask[4], s_gw[4], s_bcast[4];
static eth_state_t    s_state;
static bool           s_socks_open;  /* the channels (or MACRAW) are open */
static uint64_t       s_next_retry, s_next_phy, s_next_rtcm;
static w5500_phy_t    s_phy;
static eth_rtcm_out_fn s_rtcm_out;
static rtcm_frame_t   s_rtcm;
static uint64_t       s_rtcm_last_us;
static eth_status_t   s_st; /* the counters; state fields filled on read */
static ntp_server_t  *s_ntp;     /* NULL: no NTP server on Ethernet */
static bool           s_ntp_open;
static uint32_t       s_setup_gen; /* configure() and chip_down() calls */

const char *eth_state_name(eth_state_t s)
{
    switch (s) {
    case ETH_OFF:       return "off";
    case ETH_NOT_FOUND: return "not_found";
    case ETH_NO_LINK:   return "no_link";
    case ETH_UP:        return "up";
    default:            return "?";
    }
}

/* ---- Channels ------------------------------------------------------------- */

#if APP_ETH_LWIP
/* lwIP hands a datagram to its PCB's callback inside eth_netif_poll(), right
 * after its frame was read out of the chip. The callback copies it into the
 * channel's queue with that read time (w5500_t.rx_us), and the channel polls
 * below take it from there as they took it from a socket before. */
#define QUEUE_LEN 8u
typedef struct {
    uint64_t t_us;
    uint8_t  ip[4];
    uint16_t port;
    uint16_t len;
    uint8_t  data[RTCM_DGRAM_MAX];
} dgram_t;
typedef struct {
    struct udp_pcb *pcb;
    unsigned depth;              /* 0: the channel receives nothing */
    unsigned head, count;
    dgram_t  q[QUEUE_LEN];
} chan_t;
static chan_t s_ch[CH_COUNT];
static uint64_t s_send_us[CH_COUNT];

static void ch_recv_cb(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr, u16_t port)
{
    (void)pcb;
    chan_t *c = &s_ch[(uintptr_t)arg];
    if (c->count >= c->depth || p->tot_len > RTCM_DGRAM_MAX) {
        s_st.rx_queue_full++;
        pbuf_free(p);
        return;
    }
    dgram_t *d = &c->q[(c->head + c->count) % QUEUE_LEN];
    d->t_us = s_w.rx_us;
    const uint32_t a = ip4_addr_get_u32(ip_2_ip4(addr)); /* network order */
    memcpy(d->ip, &a, 4);
    d->port = port;
    d->len = pbuf_copy_partial(p, d->data, p->tot_len, 0);
    c->count++;
    pbuf_free(p);
}

/* The PCBs, once: bound to any address, so a new IP needs nothing here. */
static int ch_open_all(void)
{
    static const unsigned k_depth[CH_COUNT] = { 0, QUEUE_LEN, QUEUE_LEN, 2, 0 };
    for (unsigned k = 0; k < CH_COUNT; k++) {
        chan_t *c = &s_ch[k];
        c->head = c->count = 0;
        if (c->pcb != NULL) {
            continue;
        }
        c->pcb = udp_new();
        if (c->pcb == NULL || udp_bind(c->pcb, IP_ANY_TYPE, k_ch_port[k]) != ERR_OK) {
            return W5500_E_SOCKET;
        }
        ip_set_option(c->pcb, SOF_BROADCAST);
        c->depth = k_depth[k];
        if (c->depth > 0) {
            udp_recv(c->pcb, ch_recv_cb, (void *)(uintptr_t)k);
        }
        /* $PAOGI's and NMEA's PCBs have no callback: lwIP drops what others
         * send to them. */
    }
    return W5500_OK;
}

static int ch_send(unsigned ch, const uint8_t ip[4], uint16_t port, const void *data, size_t len)
{
    chan_t *c = &s_ch[ch];
    if (c->pcb == NULL) {
        return W5500_E_SOCKET;
    }
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, (u16_t)len, PBUF_RAM);
    if (p == NULL) {
        return W5500_E_TOO_BIG;
    }
    memcpy(p->payload, data, len);
    ip_addr_t dst;
    IP_ADDR4(&dst, ip[0], ip[1], ip[2], ip[3]);
    /* The time of the last SEND on socket 0. When the destination's MAC is
     * known, that is this datagram's frame; while ARP is still resolving it
     * is the ARP request, which is earlier: the clock sync then sees a long
     * round trip and leaves that request out of its fit. */
    err_t e = udp_sendto(c->pcb, p, &dst, port);
    s_send_us[ch] = s_w.send_us[0];
    pbuf_free(p);
    return e == ERR_OK ? W5500_OK : W5500_E_SOCKET;
}

static int ch_recv(unsigned ch, uint8_t ip[4], uint16_t *port, void *buf, size_t cap, uint64_t *t_us)
{
    chan_t *c = &s_ch[ch];
    if (c->count == 0) {
        return 0;
    }
    const dgram_t *d = &c->q[c->head];
    size_t n = d->len < cap ? d->len : cap;
    memcpy(buf, d->data, n);
    if (ip != NULL) memcpy(ip, d->ip, 4);
    if (port != NULL) *port = d->port;
    if (t_us != NULL) *t_us = d->t_us;
    c->head = (c->head + 1u) % QUEUE_LEN;
    c->count--;
    return (int)n;
}

static uint64_t ch_send_us(unsigned ch) { return s_send_us[ch]; }

/* The NTP server: its own PCB and a small queue of 48-byte headers, each
 * timed by its frame's read (w5500_t.rx_us). */
#define NTP_QUEUE 4u
typedef struct {
    uint64_t  t_us;
    ip_addr_t addr;
    uint16_t  port;
    uint16_t  len;   /* the datagram's length; data holds its first 48 bytes */
    uint8_t   data[NTP_PKT_LEN];
} ntp_req_t;
static struct udp_pcb *s_ntp_pcb;
static ntp_req_t s_ntp_q[NTP_QUEUE];
static unsigned s_ntp_head, s_ntp_count;

static void ntp_recv_cb(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr, u16_t port)
{
    (void)arg;
    (void)pcb;
    s_st.ntp_datagrams++;
    if (s_ntp_count >= NTP_QUEUE) {
        s_st.rx_queue_full++;
        pbuf_free(p);
        return;
    }
    ntp_req_t *r = &s_ntp_q[(s_ntp_head + s_ntp_count) % NTP_QUEUE];
    r->t_us = s_w.rx_us;
    ip_addr_copy(r->addr, *addr);
    r->port = port;
    r->len = p->tot_len;
    pbuf_copy_partial(p, r->data, NTP_PKT_LEN, 0);
    s_ntp_count++;
    pbuf_free(p);
}

static bool ntp_open(void)
{
    s_ntp_head = s_ntp_count = 0;
    if (s_ntp_pcb == NULL) {
        s_ntp_pcb = udp_new();
        if (s_ntp_pcb == NULL || udp_bind(s_ntp_pcb, IP_ANY_TYPE, (u16_t)NTP_PORT) != ERR_OK) {
            return false;
        }
        udp_recv(s_ntp_pcb, ntp_recv_cb, NULL);
    }
    return true;
}

static bool ntp_poll(uint64_t now)
{
    (void)now;
    bool worked = false;
    for (unsigned i = 0; i < NTP_PER_POLL && s_ntp_count > 0; i++) {
        const ntp_req_t *r = &s_ntp_q[s_ntp_head];
        uint8_t out[NTP_PKT_LEN];
        worked = true;
        if (ntp_server_reply(s_ntp, r->data, r->len, r->t_us, time_us_64(), out)) {
            struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, NTP_PKT_LEN, PBUF_RAM);
            err_t e = ERR_MEM;
            if (p != NULL) {
                /* Just before the send: lwIP writes the frame to the chip
                 * inside the call when the client's MAC is known. */
                ntp_server_stamp_tx(s_ntp, out, time_us_64());
                memcpy(p->payload, out, NTP_PKT_LEN);
                e = udp_sendto(s_ntp_pcb, p, &r->addr, r->port);
                pbuf_free(p);
            }
            if (e != ERR_OK) s_st.ntp_send_errors++;
        }
        s_ntp_head = (s_ntp_head + 1u) % NTP_QUEUE;
        s_ntp_count--;
    }
    return worked;
}

#else /* the chip's own UDP sockets: channel k is socket k */

static int ch_open_all(void)
{
    int rc = W5500_OK;
    for (unsigned k = 0; k < CH_COUNT && rc == W5500_OK; k++) {
        rc = w5500_udp_open(&s_w, k, k_ch_port[k]);
    }
    return rc;
}

static int ch_send(unsigned ch, const uint8_t ip[4], uint16_t port, const void *data, size_t len)
{
    return w5500_udp_send(&s_w, ch, ip, port, data, len);
}

static int ch_recv(unsigned ch, uint8_t ip[4], uint16_t *port, void *buf, size_t cap, uint64_t *t_us)
{
    /* Taken just before the read: the datagram is already in the chip, so
     * this is after its arrival by at most the time since the last poll,
     * and never before it. */
    if (t_us != NULL) *t_us = time_us_64();
    return w5500_udp_recv(&s_w, ch, ip, port, buf, cap);
}

/* Timed by the SEND command itself (w5500.h, send_us), not after the wait
 * for the chip to take it. */
static uint64_t ch_send_us(unsigned ch) { return s_w.send_us[ch]; }

/* The NTP server on socket 5, timed by INTn where it can be. */
static uint64_t s_next_ntp;

static bool ntp_open(void)
{
    if (w5500_udp_open(&s_w, NTP_SOCK, (uint16_t)NTP_PORT) != W5500_OK) {
        return false;
    }
    if (w5500_int_enable(&s_w, NTP_SOCK) != W5500_OK) {
        printf("[eth] NTP: no INTn stamps, timed by polling\n");
    }
    return true;
}

static bool ntp_poll(uint64_t now)
{
    /* On an INTn edge at once; else every millisecond, for a datagram that
     * came while a flag held INTn low (it has no edge of its own). */
    if (!w5500_int_pending(&s_w) && now < s_next_ntp) {
        return false;
    }
    s_next_ntp = now + RTCM_PERIOD_US;
    bool worked = false;
    for (unsigned i = 0; i < NTP_PER_POLL; i++) {
        uint8_t buf[NTP_PKT_LEN], ip[4], out[NTP_PKT_LEN];
        uint16_t port = 0;
        uint64_t t_rx = 0;
        bool by_int = false;
        int n = s_w.int_on ? w5500_udp_recv_int(&s_w, NTP_SOCK, ip, &port, buf, sizeof buf, &t_rx, &by_int)
                           : ch_recv(NTP_SOCK, ip, &port, buf, sizeof buf, &t_rx);
        if (n <= 0) {
            break;
        }
        worked = true;
        s_st.ntp_datagrams++;
        if (by_int) s_st.ntp_int_stamps++;
        if (!ntp_server_reply(s_ntp, buf, (size_t)n, t_rx, time_us_64(), out)) {
            continue;
        }
        /* Before the 48 bytes go over SPI and SEND is written: the stamp is
         * early by that write, some 10-20 us (estimate, not yet measured). */
        ntp_server_stamp_tx(s_ntp, out, time_us_64());
        int rc = w5500_udp_send(&s_w, NTP_SOCK, ip, port, out, NTP_PKT_LEN);
        if (rc != W5500_OK && rc != W5500_E_SEND_FAIL) {
            s_st.ntp_send_errors++; /* busy: the previous reply's ARP still runs */
        }
    }
    return worked;
}
#endif

void eth_set_ntp(ntp_server_t *srv) { s_ntp = srv; }

/* ---- Setup ---------------------------------------------------------------- */

/* The front unit's via (core/front_link.h): channel CH_FRONT. */
static front_tx_t front_send(const uint8_t ip[4], uint16_t port, const void *data, size_t len, uint64_t *t_sent)
{
    int rc = ch_send(CH_FRONT, ip != NULL ? ip : s_bcast, port, data, len);
    /* Timed by the SEND command (ch_send_us()). With the chip's sockets the
     * destination is written only when it changes, so the unit's address
     * is not resolved by ARP again on every request. The chip's own delay
     * from SEND to the wire is not yet measured. */
    *t_sent = ch_send_us(CH_FRONT);
    if (rc == W5500_E_BUSY) {
        return FRONT_TX_BUSY;
    }
    /* SEND_FAIL: the earlier datagram failed, this one went out. */
    return rc == W5500_OK || rc == W5500_E_SEND_FAIL ? FRONT_TX_SENT : FRONT_TX_FAILED;
}

void eth_init(eth_rtcm_out_fn rtcm_out)
{
    s_rtcm_out = rtcm_out;
    rtcm_frame_init(&s_rtcm);
    pico_unique_board_id_t id;
    pico_get_unique_board_id(&id);
    /* Locally administered, unicast; the low five bytes of the unique ID. */
    s_st.mac[0] = 0x02;
    memcpy(&s_st.mac[1], &id.id[PICO_UNIQUE_BOARD_ID_SIZE_BYTES - 5], 5);
    s_st.rtcm_age_ms = -1;
    front_link_set_via(FRONT_VIA_ETH, front_send, eth_up);
#if APP_ETH_LWIP
    eth_netif_init();
#endif
}

void eth_apply_settings(const settings_t *s)
{
    if (s->eth_fitted == s_fitted && memcmp(s->eth_ip, s_ip, 4) == 0 &&
        memcmp(s->eth_mask, s_mask, 4) == 0 && memcmp(s->eth_gw, s_gw, 4) == 0) {
        return;
    }
    s_fitted = s->eth_fitted != 0;
    memcpy(s_ip, s->eth_ip, 4);
    memcpy(s_mask, s->eth_mask, 4);
    memcpy(s_gw, s->eth_gw, 4);
    for (int i = 0; i < 4; i++) {
        s_bcast[i] = (uint8_t)(s_ip[i] | (uint8_t)~s_mask[i]);
    }
    s_dirty = true;
}

/* Addresses and channels onto a chip that answers. */
static void configure(void)
{
    s_socks_open = false;
    s_setup_gen++;
#if APP_ETH_LWIP
    /* lwIP on MACRAW (plans/pico-variants-and-options.md): the chip gets
     * only the MAC; its own IP stays 0.0.0.0 so it doesn't answer ARP or
     * ping for lwIP. lwIP also serves the web pages on a plain Pico 2. */
    static const uint8_t k_none[4] = { 0, 0, 0, 0 };
    int rc = w5500_set_net(&s_w, s_st.mac, k_none, k_none, k_none);
    if (rc == W5500_OK) rc = w5500_macraw_open(&s_w);
    if (rc == W5500_OK) {
        eth_netif_start(&s_w, s_st.mac, s_ip, s_mask, s_gw);
        eth_netif_set_link(s_phy.link);
        rc = ch_open_all();
    }
    const char *how = "lwIP on MACRAW";
#else
    for (unsigned k = 0; k < CH_COUNT; k++) {
        w5500_close(&s_w, k);
    }
    w5500_close(&s_w, NTP_SOCK);
    w5500_close(&s_w, ETH_NTRIP_SOCK); /* the NTRIP client sees the new gen and starts over */
    w5500_close(&s_w, NET_CONSOLE_W5500_SOCK); /* so does the network console */
    int rc = w5500_set_net(&s_w, s_st.mac, s_ip, s_mask, s_gw);
    if (rc == W5500_OK) rc = ch_open_all();
    const char *how = "W5500 sockets";
#endif
    if (rc != W5500_OK) {
        printf("[eth] setup failed (%s): %s; retrying in %u s\n", how, w5500_strerror(rc),
               (unsigned)(RETRY_US / 1000000u));
        s_next_retry = time_us_64() + RETRY_US;
        return;
    }
    s_socks_open = true;
    s_ntp_open = s_ntp != NULL && ntp_open();
    if (s_ntp != NULL) {
        printf("[eth] NTP server on :%u%s\n", (unsigned)NTP_PORT, s_ntp_open ? "" : ": open failed");
    }
    rtcm_frame_init(&s_rtcm);
    printf("[eth] %s, %u.%u.%u.%u/%u.%u.%u.%u: $PAOGI to %u.%u.%u.%u:%u, RTCM on :%u, front unit on :%u, "
           "AOG scan on :%u\n", how, s_ip[0], s_ip[1], s_ip[2], s_ip[3], s_mask[0], s_mask[1], s_mask[2],
           s_mask[3], s_bcast[0], s_bcast[1], s_bcast[2], s_bcast[3], (unsigned)APP_ETH_PAOGI_PORT,
           (unsigned)APP_ETH_RTCM_PORT, (unsigned)APP_ETH_FRONT_PORT, (unsigned)AOG_PORT);
}

static void start(uint64_t now)
{
    const w5500_config_t cfg = {
        .spi = PIN_W5500_SPI,
        .pin_miso = PIN_W5500_MISO, .pin_cs = PIN_W5500_CS, .pin_sck = PIN_W5500_SCK,
        .pin_mosi = PIN_W5500_MOSI, .pin_rst = PIN_W5500_RST, .pin_int = PIN_W5500_INT,
        .baud_hz = APP_ETH_SPI_HZ,
#if APP_ETH_LWIP
        /* MACRAW on socket 0 gets all of the chip's buffer (about 10 full
         * frames each way); no other socket is opened. */
        .tx_kb = { 16, 0, 0, 0, 0, 0, 0, 0 },
        .rx_kb = { 16, 0, 0, 0, 0, 0, 0, 0 },
#else
        /* RTCM gets 4 KB to receive: 8 of AgOpenWeb's 512-byte datagrams
         * between 1 ms polls (plan, "Hold several datagrams between
         * polls"). The $PAOGI socket receives nothing (other modules'
         * broadcasts to 9999 would only fill it), the RTCM socket sends
         * nothing. The NMEA socket only sends, one datagram of about 250
         * bytes per epoch. Socket 6, the NTRIP client's TCP, gets 4 KB of
         * window (plans/ntrip-client.md, Phase 3) and 2 KB for the request.
         * Socket 7, the network console's TCP server, gets 4 KB to send
         * (the log stream, plans/network-serial-port.md) and 2 KB for
         * commands and RTCM; with it the RX memory is all 16 KB used. */
        .tx_kb = { 2, 0, 2, 1, 1, 1, 2, 4 },
        .rx_kb = { 0, 4, 4, 1, 0, 1, 4, 2 }, /* socket 5: NTP, 6: NTRIP, 7: network console */
#endif
    };
    s_pins_used = true;
    int rc = w5500_init(&s_w, &cfg);
    s_st.spi_hz = s_w.baud_actual;
    if (rc != W5500_OK) {
        if (s_state != ETH_NOT_FOUND) {
            printf("[eth] %s (SPI %lu Hz); retrying every %u s\n", w5500_strerror(rc),
                   (unsigned long)s_w.baud_actual, (unsigned)(RETRY_US / 1000000u));
        }
        w5500_hold_reset(&s_w);
        s_state = ETH_NOT_FOUND;
        s_next_retry = now + RETRY_US;
        return;
    }
    printf("[eth] W5500 found, SPI %lu Hz\n", (unsigned long)s_w.baud_actual);
    memset(&s_phy, 0, sizeof s_phy); /* so the first link up is reported */
    s_state = ETH_NO_LINK;
    s_next_phy = now;
    configure();
}

/* The chip is reset or gone: its settings and sockets are lost. */
static void chip_down(void)
{
    s_setup_gen++;
#if APP_ETH_LWIP
    eth_netif_stop();
#endif
    w5500_hold_reset(&s_w);
    s_socks_open = false;
}

/* ---- The channels' work --------------------------------------------------- */

static void on_frame(void *ctx, const uint8_t *f, size_t len)
{
    (void)ctx;
    s_st.rtcm_last_type = rtcm_frame_msg_type(f, len);
    const eth_rtcm_result_t r = s_rtcm_out != NULL ? s_rtcm_out(f, len) : ETH_RTCM_NOT_SELECTED;
    if (r == ETH_RTCM_FORWARDED) {
        s_st.rtcm_forwarded++;
    } else if (r == ETH_RTCM_REFUSED) {
        s_st.rtcm_refused++;
    } else {
        s_st.rtcm_dropped++;
    }
}

static bool rtcm_poll(uint64_t now)
{
    static uint8_t buf[RTCM_DGRAM_MAX];
    bool worked = false;
    for (unsigned i = 0; i < RTCM_PER_POLL; i++) {
        uint8_t ip[4];
        int n = ch_recv(CH_RTCM, ip, NULL, buf, sizeof buf, NULL);
        if (n <= 0) {
            break;
        }
        worked = true;
        s_st.rtcm_datagrams++;
        s_st.rtcm_bytes += (uint32_t)n;
        s_rtcm_last_us = now;
        memcpy(s_st.rtcm_src_ip, ip, 4);
        rtcm_frame_push(&s_rtcm, buf, (size_t)n, on_frame, NULL);
    }
    return worked;
}

static bool front_poll(void)
{
    static uint8_t buf[FRONT_DGRAM_MAX];
    bool worked = false;
    for (unsigned i = 0; i < FRONT_PER_POLL; i++) {
        uint8_t ip[4];
        uint16_t port;
        /* The datagram's arrival, as near as polling gets (ch_recv()): for
         * the clock sync's round trip and the flow frame's arrival. */
        uint64_t t_rx;
        int n = ch_recv(CH_FRONT, ip, &port, buf, sizeof buf, &t_rx);
        if (n <= 0) {
            break;
        }
        worked = true;
        s_st.front_datagrams++;
        front_link_rx(FRONT_VIA_ETH, ip, port, buf, (size_t)n, t_rx);
    }
    return worked;
}

static bool aog_poll(void)
{
    uint8_t buf[AOG_PGN_MAX], out[AOG_PGN_MAX];
    int n = ch_recv(CH_AOG, NULL, NULL, buf, sizeof buf, NULL);
    if (n <= 0) {
        return false;
    }
    aog_req_t req = aog_pgn_parse(buf, (size_t)n);
    size_t k = aog_pgn_reply(req, s_ip, out, sizeof out);
    if (k == 0) {
        return true;
    }
    static const uint8_t k_all[4] = { 255, 255, 255, 255 };
    int rc = ch_send(CH_AOG, req == AOG_REQ_SCAN ? k_all : s_bcast, (uint16_t)AOG_REPLY_PORT, out, k);
    if (rc == W5500_OK || rc == W5500_E_SEND_FAIL) {
        if (req == AOG_REQ_SCAN) {
            s_st.aog_scans++;
            printf("[eth] AgOpenGPS scan answered: %u.%u.%u.%u\n", s_ip[0], s_ip[1], s_ip[2], s_ip[3]);
        } else {
            s_st.aog_hellos++;
        }
    }
    return true;
}

bool eth_poll(uint64_t now)
{
    if (s_dirty) {
        s_dirty = false;
        if (!s_fitted) {
            if (s_pins_used) {
                chip_down();
            }
            if (s_state != ETH_OFF) {
                printf("[eth] off (not fitted)\n");
            }
            s_state = ETH_OFF;
            s_socks_open = false;
            return true;
        }
        if (s_w.present) {
            configure(); /* new addresses */
        } else {
            start(now);
        }
        return true;
    }
    if (!s_fitted) {
        return false;
    }
    if (!s_w.present) {
        if (now >= s_next_retry) {
            start(now);
            return true;
        }
        return false;
    }
    if (!s_socks_open && now >= s_next_retry) {
        configure(); /* the last setup failed */
        return true;
    }
    bool worked = false;
    if (now >= s_next_phy) {
        s_next_phy = now + PHY_PERIOD_US;
        if (!w5500_alive(&s_w)) {
            /* Reset by a glitch, or unplugged: its settings are gone. */
            printf("[eth] W5500 stopped answering; starting over\n");
            chip_down();
            memset(&s_phy, 0, sizeof s_phy);
            s_state = ETH_NOT_FOUND;
            s_next_retry = now;
            return true;
        }
        bool was = s_phy.link;
        w5500_phy(&s_w, &s_phy);
        if (s_phy.link != was) {
            if (s_phy.link) s_st.link_ups++;
            printf("[eth] link %s%s\n", s_phy.link ? "up" : "down",
                   s_phy.link ? (s_phy.mbps100 ? " 100 Mb/s" : " 10 Mb/s") : "");
#if APP_ETH_LWIP
            if (s_socks_open) {
                eth_netif_set_link(s_phy.link);
            }
#endif
        }
        s_state = s_phy.link ? ETH_UP : ETH_NO_LINK;
        worked = true;
    }
#if APP_ETH_LWIP
    /* Every pass: the frames into lwIP (ARP, ping, the web pages on a plain
     * Pico 2, and the channels' queues), and its timers. */
    if (s_socks_open) {
        worked |= eth_netif_poll();
    }
#endif
    if (s_state == ETH_UP && s_socks_open && s_ntp_open) {
        worked |= ntp_poll(now);
    }
    if (s_state == ETH_UP && s_socks_open && now >= s_next_rtcm) {
        s_next_rtcm = now + RTCM_PERIOD_US;
        worked |= rtcm_poll(now);
        worked |= front_poll();
        worked |= aog_poll();
    } else if (s_state == ETH_UP && s_socks_open && front_link_sync_pending(now)) {
        /* A reply is due: read it on every pass, not every 1 ms, so its
         * arrival time is close. */
        worked |= front_poll();
    }
    return worked;
}

bool eth_up(void) { return s_state == ETH_UP && s_socks_open; }

struct w5500 *eth_w5500(void)
{
#if APP_ETH_LWIP
    return NULL;
#else
    return eth_up() ? &s_w : NULL;
#endif
}

uint32_t eth_setup_gen(void) { return s_setup_gen; }

void eth_send_paogi(const char *line, size_t len)
{
    if (!eth_up()) {
        return;
    }
    int rc = ch_send(CH_PAOGI, s_bcast, (uint16_t)APP_ETH_PAOGI_PORT, line, len);
    if (rc == W5500_OK) {
        s_st.paogi_sent++;
    } else {
        s_st.paogi_errors++;
        if (rc == W5500_E_SEND_FAIL) {
            s_st.paogi_sent++; /* the earlier one failed, this one went out */
        }
    }
}

void eth_send_nmea(const char *buf, size_t len, uint16_t port)
{
    if (!eth_up()) {
        return;
    }
    int rc = ch_send(CH_NMEA, s_bcast, port, buf, len);
    if (rc == W5500_OK || rc == W5500_E_SEND_FAIL) {
        s_st.nmea_sent++;
    }
    if (rc != W5500_OK) {
        s_st.nmea_errors++;
    }
}

/* Age in ms, 0 for a time stamped a little after now. */
static int32_t age_ms(uint64_t now, uint64_t t)
{
    return now > t ? (int32_t)((now - t) / 1000u) : 0;
}

void eth_get_status(eth_status_t *st, uint64_t now)
{
    *st = s_st;
    st->state = s_state;
    memcpy(st->ip, s_ip, 4);
    st->mbps100 = s_phy.mbps100;
    st->full_duplex = s_phy.full_duplex;
    st->rtcm_frames = s_rtcm.frames;
    st->rtcm_crc_errors = s_rtcm.crc_errors;
    st->rtcm_age_ms = s_rtcm_last_us == 0 ? -1 : age_ms(now, s_rtcm_last_us);
}
