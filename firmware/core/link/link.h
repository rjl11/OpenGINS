/* One end of the main unit <-> network coprocessor link
 * (plans/coprocessor-split.md, "The link").
 *
 * Frames: COBS with a zero delimiter, a 12-byte header and a CRC-32 trailer,
 * up to LINK_MAX_PAYLOAD bytes of messages each. A message is a type, a
 * stream id, a length and its bytes.
 *
 * Reliable messages travel in numbered frames, sent again from the sender's
 * window (go-back-N over LINK_WINDOW frames) until acknowledged, and are
 * delivered once and in order. Datagram messages travel in unnumbered
 * frames; a lost one is gone. Every frame carries the cumulative ack of the
 * other direction.
 *
 * Credits: each reliable stream has a byte limit the receiver advertises
 * (bytes delivered + room it has, link_set_rx_room()). The sender never
 * queues past it, so a slow consumer (RTCM into COM1) slows the producer
 * (the NTRIP socket) instead of losing bytes.
 *
 * Sessions: each end picks a random nonzero session id at init and sends it
 * in every frame, with the peer's id as it knows it. A frame addressed to
 * another session carries no acks, credits or reliable data, so after either
 * end restarts both drop what was in flight and start counting afresh; the
 * application sees LINK_EV_PEER_NEW and sends its state again.
 *
 * The platform moves the bytes: link_rx() takes what arrived, and
 * link_tx_take() / link_tx_release() hand out the encoded bytes in one
 * contiguous block, for a DMA transfer. No heap, no platform calls;
 * time comes in as microseconds. Platform-free C11.
 */
#ifndef LINK_H
#define LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "link_cobs.h"

#define LINK_FRAME_VERSION   1u     /* the frame header's layout               */
#define LINK_HDR_SIZE        12u
#define LINK_CRC_SIZE        4u
#define LINK_MAX_PAYLOAD     512u
#define LINK_FRAME_MAX       (LINK_HDR_SIZE + LINK_MAX_PAYLOAD + LINK_CRC_SIZE)
#define LINK_MSG_HDR         4u     /* type, stream, length (u16 LE)           */
#define LINK_MSG_MAX         (LINK_MAX_PAYLOAD - LINK_MSG_HDR)
#define LINK_ENC_MAX         (LINK_COBS_MAX(LINK_FRAME_MAX) + 1u) /* + delimiter */
#define LINK_WINDOW          4u     /* reliable frames in flight               */
#define LINK_STREAMS         8u     /* reliable streams 0..7                   */
#define LINK_STREAM_NONE     0xFFu  /* the stream id of a datagram message     */
#define LINK_TXBUF           (2u * LINK_ENC_MAX + 1u) /* one half of the TX double buffer */
#define LINK_ROOM_UNLIMITED  0x40000000u

/* Link-internal message types; the application's start at 0x10 (link_msg.h). */
#define LINK_MSG_CREDIT      0x01u
#define LINK_MSG_HELLO       0x02u
#define LINK_MSG_HEARTBEAT   0x03u

/* Timing (microseconds). */
#define LINK_RTO_US          30000u   /* first retransmit timeout              */
#define LINK_RTO_MAX_US      500000u  /* backoff cap while the peer is silent  */
#define LINK_ACK_DELAY_US    500u     /* an ack-only frame after this          */
#define LINK_CREDIT_GAP_US   1000u    /* credit updates at most this often     */
#define LINK_HEARTBEAT_US    100000u  /* 10 Hz                                 */
#define LINK_HELLO_US        1000000u /* HELLO again until the peer answers    */
#define LINK_PEER_TIMEOUT_US 500000u  /* link_peer_up() after this much silence */

typedef enum {
    LINK_ROLE_MAIN = 1,
    LINK_ROLE_COPROC = 2,
} link_role_t;

/* HELLO's payload: what each end tells the other at link up. */
typedef struct __attribute__((packed)) {
    uint16_t proto_version;  /* the message set (link_msg.h, LINK_PROTO_VERSION) */
    uint8_t  role;           /* link_role_t                                     */
    uint8_t  board;          /* link_msg.h, LINK_BOARD_*                        */
    char     fw[40];         /* git describe, NUL-padded                        */
} link_hello_t;

/* HEARTBEAT's payload: the sender's counters, for the soak test's report. */
typedef struct __attribute__((packed)) {
    uint32_t uptime_ms;
    uint32_t rx_frames;
    uint32_t rx_crc_err;
    uint32_t rx_cobs_err;
    uint32_t tx_retx_frames;
} link_heartbeat_t;

typedef struct {
    uint32_t tx_frames;        /* frames encoded, retransmits included          */
    uint32_t tx_wire_bytes;    /* encoded bytes handed to the platform          */
    uint32_t tx_retx_frames;   /* frames sent again                             */
    uint32_t tx_rto;           /* retransmit timeouts                           */
    uint32_t tx_nak_retx;      /* go-backs on a NAK                             */
    uint32_t tx_rel_refused;   /* link_send() refused: window or credit        */
    uint32_t tx_dgram_refused; /* link_send_dgram() refused: frame full         */
    uint32_t tx_rel_lost;      /* reliable frames dropped at a peer restart     */
    uint32_t rx_wire_bytes;
    uint32_t rx_frames;        /* valid frames                                  */
    uint32_t rx_crc_err;
    uint32_t rx_cobs_err;      /* malformed COBS or oversize                    */
    uint32_t rx_hdr_err;       /* short frame, bad length or version            */
    uint32_t rx_dup;           /* reliable frames seen before                   */
    uint32_t rx_ooo;           /* reliable frames ahead of a gap                */
    uint32_t rx_other_session; /* reliable frames for another session           */
    uint32_t rx_msgs;
    uint32_t peer_new;         /* peer sessions seen                            */
} link_stats_t;

typedef struct {
    uint8_t        type;
    uint8_t        stream;  /* LINK_STREAM_NONE for a datagram */
    bool           reliable;
    uint16_t       len;
    const uint8_t *data;
    uint64_t       rx_us;   /* the time passed to link_rx()   */
} link_msg_t;

typedef enum {
    LINK_EV_PEER_NEW = 1,   /* a peer session started: resend state           */
    LINK_EV_PEER_HELLO,     /* the peer's HELLO arrived (link_peer_hello())   */
} link_event_t;

typedef struct {
    link_role_t  role;
    uint8_t      board;
    uint16_t     proto_version;
    const char  *fw;
    uint16_t     session;   /* random, nonzero; different at every boot      */
    void       (*on_msg)(void *ctx, const link_msg_t *m);
    void       (*on_event)(void *ctx, link_event_t ev);
    void        *ctx;
} link_cfg_t;

typedef struct {
    uint64_t sent_us;
    uint16_t len;            /* payload bytes                                  */
    uint8_t  buf[LINK_FRAME_MAX];
} link_slot_t;

typedef struct {
    link_cfg_t   cfg;
    link_hello_t hello;

    /* Reliable send window: frames [tx_base, tx_next) are closed, of which
     * [tx_base, tx_sent) are on the wire; the open frame (if tx_open) has
     * seq tx_next. Seq s lives in slot (slot_base + (s - tx_base)) % NSLOT. */
    link_slot_t  slot[LINK_WINDOW + 1u];
    uint8_t      slot_base;
    uint8_t      tx_base, tx_next, tx_sent;
    uint8_t      tx_hi;                   /* one past the highest seq sent     */
    bool         tx_open;
    uint32_t     rto_us;
    bool         nak_go_back;
    bool         nak_used;                /* went back on a NAK for this base  */
    uint32_t     tx_queued[LINK_STREAMS]; /* reliable bytes queued per stream  */
    uint32_t     tx_limit[LINK_STREAMS];  /* the peer's advertised limit       */
    uint8_t      tx_limit_valid;          /* bit per stream                    */

    /* The open datagram frame. */
    uint16_t     dg_len;
    uint8_t      dg_buf[LINK_FRAME_MAX];

    /* Encoded bytes: two halves, one may be out with the platform. */
    uint8_t      txb[2][LINK_TXBUF];
    uint16_t     txb_len[2];
    uint8_t      txb_fill;               /* the half being filled               */
    bool         txb_out;                /* the other half is with the platform */

    /* Receive. */
    link_cobs_dec_t dec;
    uint8_t      rxf[LINK_FRAME_MAX];
    uint16_t     peer_session;           /* 0 until a frame arrived             */
    bool         rx_synced;              /* a frame addressed to us arrived     */
    uint8_t      rx_expected;
    bool         ack_pending;
    uint64_t     ack_since_us;
    bool         nak_pending;
    uint64_t     last_rx_us;
    bool         ever_rx;
    uint32_t     rx_delivered[LINK_STREAMS];
    uint32_t     rx_room[LINK_STREAMS];
    uint32_t     rx_room_base[LINK_STREAMS]; /* rx_delivered when the room was set */
    uint32_t     credit_sent[LINK_STREAMS];
    bool         credit_all;             /* send every stream's limit next      */
    uint64_t     last_credit_us;
    uint64_t     last_hb_us;
    uint64_t     last_hello_us;
    bool         hello_due;
    bool         peer_hello_valid;
    link_hello_t peer_hello;

    link_stats_t st;
} link_t;

/* Sets up one end; nothing is sent until link_poll(). */
void link_init(link_t *l, const link_cfg_t *cfg);

/* Restarts with a new session id (the bench test's simulated reboot). */
void link_restart(link_t *l, uint16_t session);

/* Queues a reliable message on stream (0..LINK_STREAMS-1). Returns false and
 * queues nothing when the window is full, the peer's credit for the stream
 * is short, or before the peer is known. len <= LINK_MSG_MAX. */
bool link_send(link_t *l, uint8_t stream, uint8_t type, const void *data, uint16_t len);

/* Queues a datagram message. Returns false when the open datagram frame has
 * no room (it leaves at the next link_poll() with TX room). */
bool link_send_dgram(link_t *l, uint8_t type, const void *data, uint16_t len);

/* Bytes link_send() takes now on stream, counting the credit and the
 * window; 0 before the peer is known. Guaranteed for a block sent as
 * messages of LINK_MSG_MAX bytes (the last one shorter) with nothing else
 * sent in between: a block of n bytes in k messages needs room >= n. */
uint32_t link_send_room(const link_t *l, uint8_t stream);

/* The room the receiving application has on stream (bytes it can take
 * beyond what was delivered). Default LINK_ROOM_UNLIMITED. */
void link_set_rx_room(link_t *l, uint8_t stream, uint32_t room);

/* Bytes received from the wire, all at time now_us. Messages and events
 * are delivered from inside this call. */
void link_rx(link_t *l, const uint8_t *data, size_t n, uint64_t now_us);

/* Timers, retransmits, acks, credits, heartbeats; encodes frames into the
 * free TX half. Call often, and right before link_tx_take(). */
void link_poll(link_t *l, uint64_t now_us);

/* The encoded bytes waiting to go, or NULL if none or a block is still out.
 * The block stays valid until link_tx_release(). */
const uint8_t *link_tx_take(link_t *l, size_t *n);
void link_tx_release(link_t *l);

/* Both ends know each other's session: acks and credits flow. */
bool link_ready(const link_t *l);

/* A valid frame from the peer within LINK_PEER_TIMEOUT_US. */
bool link_peer_up(const link_t *l, uint64_t now_us);

/* The peer's HELLO, or NULL if none arrived from this peer session. */
const link_hello_t *link_peer_hello(const link_t *l);

/* The peer's HELLO arrived with our proto_version. */
bool link_proto_match(const link_t *l);

#endif
