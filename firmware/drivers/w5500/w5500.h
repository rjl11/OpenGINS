/*
 * WIZnet W5500 Ethernet controller on SPI: UDP sockets, or raw Ethernet
 * frames on socket 0 (MACRAW) for a host IP stack such as lwIP
 * (plans/ethernet-w5500-agopenweb.md, plans/pico-variants-and-options.md).
 *
 * A small register-level driver in place of WIZnet's ioLibrary: the W5500
 * runs the TCP/IP stack itself, and this firmware needs only static IP
 * settings, UDP sockets, one TCP client socket (the NTRIP client on a
 * Pico 2 W, plans/ntrip-client.md) and the PHY link bit. Register map and SPI frame
 * format: W5500 datasheet v1.1 (docs/datasheets/W5500_ds_v110e.pdf),
 * sections 2 (SPI frame), 4.1 (common registers) and 4.2 (socket
 * registers). The MACRAW frame layout (a 2-byte length that counts itself,
 * no FCS on receive, the FCS added by the chip on send) is not in the
 * datasheet; it is taken from WIZnet's ioLibrary, Ethernet/socket.c
 * (external/ioLibrary_Driver).
 *
 *  - SPI frame: 16-bit offset, control byte (block select, read/write,
 *    variable-length mode with CS framing), then the data.
 *  - Socket buffers: the offset into a socket's TX or RX block wraps in the
 *    chip, so the pointers are used as they are.
 *  - Sending is non-blocking: w5500_udp_send() issues SEND and returns; the
 *    next send on that socket first checks that the previous one ended
 *    (SEND_OK, or TIMEOUT when ARP for a unicast address got no answer).
 *    A broadcast needs no ARP and ends within microseconds.
 *
 * The app polls. The INT pin serves one UDP socket only, as an arrival
 * stamp (w5500_int_enable(), w5500_udp_recv_int()): its falling edge is
 * timed in a GPIO interrupt. Runs on core 0. Not thread safe. Error codes
 * are below -100.
 */
#ifndef W5500_H
#define W5500_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hardware/spi.h"

#ifdef __cplusplus
extern "C" {
#endif

#define W5500_OK              0
#define W5500_E_NOT_FOUND  (-101) /* VERSIONR did not read 0x04              */
#define W5500_E_SOCKET     (-102) /* socket number out of range, or not open */
#define W5500_E_BUSY       (-103) /* the previous send has not ended yet     */
#define W5500_E_TOO_BIG    (-104) /* more than the socket's free TX space    */
#define W5500_E_TIMEOUT    (-105) /* a command did not finish                */
#define W5500_E_SEND_FAIL  (-106) /* the previous send ended in TIMEOUT      */
#define W5500_E_FRAME      (-107) /* a MACRAW frame length out of range       */

/* Largest Ethernet frame in MACRAW, without the FCS: 14-byte header and a
 * 1500-byte payload. */
#define W5500_FRAME_MAX    1514u

#define W5500_SOCKETS      8

typedef struct {
    spi_inst_t *spi;
    unsigned    pin_miso, pin_cs, pin_sck, pin_mosi, pin_rst, pin_int;
    uint32_t    baud_hz;
    /* Buffer per socket in KB: 0, 1, 2, 4, 8 or 16; each set sums to <= 16. */
    uint8_t     tx_kb[W5500_SOCKETS];
    uint8_t     rx_kb[W5500_SOCKETS];
} w5500_config_t;

typedef struct w5500 {
    w5500_config_t cfg;
    uint32_t baud_actual;
    bool     present;                  /* VERSIONR read 0x04 at init          */
    bool     open[W5500_SOCKETS];
    bool     send_pending[W5500_SOCKETS];
    bool     send_failed[W5500_SOCKETS];   /* a timeout taken off by recv_int */
    uint32_t send_timeouts[W5500_SOCKETS];
    /* time_us_64() right after the last SEND command was written to Sn_CR,
     * before waiting for the chip to take it: the closest the app gets to
     * when the datagram leaves (the clock sync times its requests by it). */
    uint64_t send_us[W5500_SOCKETS];
    /* Destination last written to Sn_DIPR / Sn_DPORT. Rewritten only when
     * it changes: the chip resolves a unicast address by ARP after DIPR
     * changes, so a fixed destination is not looked up on every send
     * (not yet checked on a W5500). */
    uint8_t  dst_ip[W5500_SOCKETS][4];
    uint16_t dst_port[W5500_SOCKETS];
    bool     dst_set[W5500_SOCKETS];
    /* MACRAW on socket 0: time_us_64() just before the last frame was read
     * out of the chip (it arrived at most one poll interval earlier), and
     * the frames dropped as malformed. */
    uint64_t rx_us;
    uint32_t raw_bad;
    /* INTn for one UDP socket (w5500_int_enable()). int_clear: the socket's
     * flags were all clear after the last service, so the next edge is a
     * datagram's arrival if RECV alone is set then. */
    bool     int_on;
    uint8_t  int_sock;
    bool     int_clear;
    uint32_t int_seen;         /* edges counted up to the last service */
    uint32_t int_stamps;       /* datagrams timed by the INTn edge        */
    uint32_t int_read_stamps;  /* datagrams timed by the read (no edge)  */
    /* TCP: a connect was started on the socket and its end not yet read. */
    bool     tcp_live[W5500_SOCKETS];
} w5500_t;

typedef struct {
    bool link;
    bool mbps100;
    bool full_duplex;
} w5500_phy_t;

/* Sets up SPI and the pins, pulses RST, checks the chip version and sets the
 * socket buffer sizes. Blocks about 2 ms. */
int w5500_init(w5500_t *w, const w5500_config_t *cfg);

/* Holds the chip in reset (RST low, about 0 mA from its PHY). */
void w5500_hold_reset(w5500_t *w);

/* MAC, IP, subnet mask and gateway. */
int w5500_set_net(w5500_t *w, const uint8_t mac[6], const uint8_t ip[4], const uint8_t mask[4],
                  const uint8_t gw[4]);

/* True while the chip still answers (VERSIONR reads 0x04). False after a
 * power glitch, a loose cable to the module or w5500_hold_reset(): the
 * caller starts over with w5500_init(). */
bool w5500_alive(w5500_t *w);

/* PHYCFGR: link, speed and duplex. */
bool w5500_phy(w5500_t *w, w5500_phy_t *out);

/* Opens socket sock as UDP on local port. Broadcasts are received. */
int w5500_udp_open(w5500_t *w, unsigned sock, uint16_t port);
void w5500_close(w5500_t *w, unsigned sock);

/* Queues one datagram (at most the socket's TX buffer) and issues SEND.
 * Returns W5500_OK, or W5500_E_BUSY while the previous send has not ended
 * (nothing is sent), or another error. W5500_E_SEND_FAIL reports that the
 * previous send timed out; this one was still sent. send_us[sock] is the
 * time of the SEND command. */
int w5500_udp_send(w5500_t *w, unsigned sock, const uint8_t ip[4], uint16_t port, const void *data,
                   size_t len);

/* Next received datagram into buf. Returns its length (copied up to cap,
 * the rest discarded), 0 when there is none, or a negative error. ip and
 * port, if not NULL, get the sender. */
int w5500_udp_recv(w5500_t *w, unsigned sock, uint8_t ip[4], uint16_t *port, void *buf, size_t cap);

/* INTn as the arrival stamp of open UDP socket s, the only socket unmasked
 * in SIMR (4.1). Installs the falling-edge GPIO interrupt on pin_int once.
 * Call again after each w5500_init() / w5500_udp_open() of that socket.
 * Datasheet 4.2: Sn_IMR also gates whether a flag is set in Sn_IR, so
 * SEND_OK and TIMEOUT stay unmasked and INTn also falls when a send ends. */
int w5500_int_enable(w5500_t *w, unsigned s);

/* INTn has fallen since the last w5500_udp_recv_int(): a datagram or a
 * finished send waits. No SPI. */
bool w5500_int_pending(const w5500_t *w);

/* As w5500_udp_recv(), for the INTn socket, which it also services: a
 * finished send's flag is taken off (w5500_udp_send() reports a timeout on
 * the next send), and RECV once the socket is empty, so INTn can fall again.
 * *t_us gets the datagram's arrival: the INTn edge when the flags were all
 * clear before it, it is the only edge since, and RECV alone is set
 * (*from_int true); else the time of this call, after the arrival by at
 * most the time since the last poll. Call when w5500_int_pending() and
 * also every millisecond or so (an arrival during a pending flag has no
 * edge of its own). */
int w5500_udp_recv_int(w5500_t *w, unsigned s, uint8_t ip[4], uint16_t *port, void *buf, size_t cap,
                       uint64_t *t_us, bool *from_int);

/* Opens socket 0 in MACRAW: every Ethernet frame on the wire is received
 * (MAC filter off, so multicast such as mDNS gets through; broadcast on;
 * IPv6 blocked), and frames are sent as they are. Give socket 0 all of the
 * chip's buffer (tx_kb / rx_kb 16 for socket 0, 0 for the others) and open
 * no other socket. Set the MAC with w5500_set_net() first; leave the
 * chip's own IP at 0.0.0.0 so it doesn't answer for the host stack. */
int w5500_macraw_open(w5500_t *w);

/* Sends one frame (14 to W5500_FRAME_MAX bytes, without the FCS, which the
 * chip adds). Waits up to about 2 ms for the previous frame to leave.
 * Returns W5500_OK or a negative error (W5500_E_BUSY when the previous one
 * still hasn't left; nothing is sent). */
int w5500_macraw_send(w5500_t *w, const void *frame, size_t len);

/* Next received frame into buf. Returns its length (copied up to cap, the
 * rest discarded), 0 when there is none, or a negative error. rx_us is set
 * before the read. */
int w5500_macraw_recv(w5500_t *w, void *buf, size_t cap);

/* ---- TCP client (one connection per socket; the NTRIP client's) ----------
 * Register sequence after WIZnet's ioLibrary, Ethernet/socket.c
 * (external/ioLibrary_Driver, reference only) and datasheet 4.2 (Sn_MR,
 * Sn_CR, Sn_SR). Nothing blocks longer than a socket command (about 2 ms
 * at worst). Retransmission follows the common RTR / RCR set at init: the
 * chip doubles the 100 ms timeout per retry, so with RCR 5 a connection
 * with no answer to its retransmissions is dropped after about 6.3 s. */

typedef enum {
    W5500_TCP_CLOSED = 0,  /* not open, or closed after a disconnect       */
    W5500_TCP_CONNECTING,  /* SYN sent, no answer yet                      */
    W5500_TCP_ESTABLISHED,
    W5500_TCP_PEER_CLOSED, /* the peer sent FIN; received bytes still readable */
    W5500_TCP_LISTENING,   /* a server socket waiting for its client   */
} w5500_tcp_state_t;

/* Why a connection ended (w5500_tcp_poll()). */
typedef enum {
    W5500_TCP_END_NONE = 0,
    W5500_TCP_END_TIMEOUT, /* no answer to the SYN or to retransmissions  */
    W5500_TCP_END_RESET,   /* RST, or the peer closed and the chip closed */
} w5500_tcp_end_t;

/* Opens socket s as TCP on local_port and starts connecting to ip:port.
 * Keep-alive every keepalive_5s × 5 s once data has been sent (0 = off).
 * Returns W5500_OK when the SYN is on its way. */
int w5500_tcp_connect(w5500_t *w, unsigned s, uint16_t local_port, const uint8_t ip[4], uint16_t port,
                      uint8_t keepalive_5s);

/* The socket's state; *end (may be NULL) gets why it is CLOSED once it was
 * connecting or connected. Reads Sn_SR and Sn_IR. */
w5500_tcp_state_t w5500_tcp_poll(w5500_t *w, unsigned s, w5500_tcp_end_t *end);

/* Opens socket s as a TCP server on port (LISTEN). The socket itself
 * becomes the connection when a client comes (w5500_tcp_poll() then says
 * ESTABLISHED); after it ends, listen again. Keep-alive as for connect.
 * Datasheet 4.2, Sn_CR LISTEN. */
int w5500_tcp_listen(w5500_t *w, unsigned s, uint16_t port, uint8_t keepalive_5s);

/* The connected peer's address and port (Sn_DIPR, Sn_DPORT). */
void w5500_tcp_peer(w5500_t *w, unsigned s, uint8_t ip[4], uint16_t *port);

/* Bytes w5500_tcp_send() takes now: 0 while the previous send has not been
 * taken (SEND_OK), else the TX buffer's free size (Sn_TX_FSR). */
uint16_t w5500_tcp_room(w5500_t *w, unsigned s);

/* Queues len bytes and issues SEND. W5500_E_BUSY while the previous send
 * has not been taken (SEND_OK) or the TX buffer has no room for len;
 * nothing is sent then. */
int w5500_tcp_send(w5500_t *w, unsigned s, const void *data, size_t len);

/* Received bytes waiting in the chip. */
uint16_t w5500_tcp_avail(w5500_t *w, unsigned s);

/* Up to cap received bytes into buf, taken out of the chip (its window
 * opens by as many). Returns the count, 0 if none, or a negative error. */
int w5500_tcp_read(w5500_t *w, unsigned s, void *buf, size_t cap);

/* Sends FIN while connected (DISCON), else closes at once. The socket is
 * closed for good by the next w5500_tcp_connect() / w5500_udp_open() /
 * w5500_close() on it. */
void w5500_tcp_disconnect(w5500_t *w, unsigned s);

const char *w5500_strerror(int rc);

#ifdef __cplusplus
}
#endif

#endif /* W5500_H */
