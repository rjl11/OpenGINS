#include "link.h"

#include <string.h>

/* Frame header (little-endian):
 *   0  version         LINK_FRAME_VERSION
 *   1  flags           F_REL, F_ACK, F_NAK
 *   2  seq             this frame's number (reliable frames)
 *   3  base            the sender's oldest unacknowledged reliable frame
 *   4  ack             the next reliable frame the sender expects (F_ACK)
 *   5  reserved        0
 *   6  src session     the sender's
 *   8  dst session     the receiver's, as the sender knows it (0 if not)
 *  10  payload length
 * then the messages, then the CRC-32 of everything before it. */
#define F_REL 0x01u
#define F_ACK 0x02u
#define F_NAK 0x04u

#define NSLOT (LINK_WINDOW + 1u)

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t *p, uint32_t v)
{
    put16(p, (uint16_t)v);
    put16(p + 2, (uint16_t)(v >> 16));
}

static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

static uint32_t get32(const uint8_t *p) { return get16(p) | ((uint32_t)get16(p + 2) << 16); }

static link_slot_t *slot_of(link_t *l, uint8_t seq)
{
    return &l->slot[(l->slot_base + (uint8_t)(seq - l->tx_base)) % NSLOT];
}

static uint8_t closed_frames(const link_t *l) { return (uint8_t)(l->tx_next - l->tx_base); }

static void make_hello(link_t *l)
{
    memset(&l->hello, 0, sizeof l->hello);
    l->hello.proto_version = l->cfg.proto_version;
    l->hello.role = (uint8_t)l->cfg.role;
    l->hello.board = l->cfg.board;
    if (l->cfg.fw) {
        strncpy(l->hello.fw, l->cfg.fw, sizeof l->hello.fw - 1u);
    }
}

static void reset_session_state(link_t *l)
{
    /* Our reliable frames: dropped; numbering goes on from tx_next. */
    l->st.tx_rel_lost += closed_frames(l) + (l->tx_open ? 1u : 0u);
    l->tx_base = l->tx_next;
    l->tx_sent = l->tx_next;
    l->tx_hi = l->tx_next;
    l->tx_open = false;
    l->slot_base = 0;
    l->rto_us = LINK_RTO_US;
    l->nak_go_back = false;
    l->nak_used = false;
    memset(l->tx_queued, 0, sizeof l->tx_queued);
    memset(l->tx_limit, 0, sizeof l->tx_limit);
    l->tx_limit_valid = 0;

    l->rx_synced = false;
    l->rx_expected = 0;
    l->ack_pending = false;
    l->nak_pending = false;
    memset(l->rx_delivered, 0, sizeof l->rx_delivered);
    memset(l->rx_room_base, 0, sizeof l->rx_room_base);
    memset(l->credit_sent, 0, sizeof l->credit_sent);
    l->credit_all = true;
    l->peer_hello_valid = false;
    l->hello_due = true;
}

void link_init(link_t *l, const link_cfg_t *cfg)
{
    memset(l, 0, sizeof *l);
    l->cfg = *cfg;
    link_restart(l, cfg->session);
    memset(&l->st, 0, sizeof l->st);
}

void link_restart(link_t *l, uint16_t session)
{
    link_cfg_t cfg = l->cfg;
    link_stats_t st = l->st;
    memset(l, 0, sizeof *l);
    l->cfg = cfg;
    l->st = st;
    l->cfg.session = session ? session : 1u;
    make_hello(l);
    link_cobs_dec_init(&l->dec, l->rxf, sizeof l->rxf);
    for (unsigned s = 0; s < LINK_STREAMS; s++) {
        l->rx_room[s] = LINK_ROOM_UNLIMITED;
    }
    reset_session_state(l);
    l->st.tx_rel_lost = st.tx_rel_lost;
}

/* ---- send ------------------------------------------------------------- */

static bool append_msg(uint8_t *payload, uint16_t *plen, uint8_t type, uint8_t stream,
                       const void *data, uint16_t len)
{
    if ((uint32_t)*plen + LINK_MSG_HDR + len > LINK_MAX_PAYLOAD) {
        return false;
    }
    uint8_t *p = payload + *plen;
    p[0] = type;
    p[1] = stream;
    put16(p + 2, len);
    if (len) {
        memcpy(p + LINK_MSG_HDR, data, len);
    }
    *plen = (uint16_t)(*plen + LINK_MSG_HDR + len);
    return true;
}

static bool close_open(link_t *l)
{
    if (!l->tx_open || closed_frames(l) >= LINK_WINDOW) {
        return false;
    }
    l->tx_next++;
    l->tx_open = false;
    return true;
}

static uint32_t credit_room(const link_t *l, uint8_t stream)
{
    if (!(l->tx_limit_valid & (1u << stream))) {
        return 0;
    }
    int32_t room = (int32_t)(l->tx_limit[stream] - l->tx_queued[stream]);
    return room > 0 ? (uint32_t)room : 0u;
}

bool link_send(link_t *l, uint8_t stream, uint8_t type, const void *data, uint16_t len)
{
    if (stream >= LINK_STREAMS || len > LINK_MSG_MAX || credit_room(l, stream) < len) {
        l->st.tx_rel_refused++;
        return false;
    }
    if (l->tx_open &&
        slot_of(l, l->tx_next)->len + LINK_MSG_HDR + len > LINK_MAX_PAYLOAD) {
        if (!close_open(l)) {
            l->st.tx_rel_refused++;
            return false;
        }
    }
    if (!l->tx_open) {
        if (closed_frames(l) >= NSLOT) {
            l->st.tx_rel_refused++;
            return false;
        }
        slot_of(l, l->tx_next)->len = 0;
        l->tx_open = true;
    }
    link_slot_t *s = slot_of(l, l->tx_next);
    append_msg(s->buf + LINK_HDR_SIZE, &s->len, type, stream, data, len);
    l->tx_queued[stream] += len;
    return true;
}

uint32_t link_send_room(const link_t *l, uint8_t stream)
{
    if (stream >= LINK_STREAMS) {
        return 0;
    }
    uint32_t credit = credit_room(l, stream);
    uint32_t closed = closed_frames(l);
    /* New frames link_send() can still open: each one but the last must
     * be closed (at most LINK_WINDOW closed), the open one first. A full
     * message fills a new frame, so a block in messages of LINK_MSG_MAX
     * gets LINK_MSG_MAX per new frame and nothing from the open frame's
     * tail, which only counts for a block small enough for it alone. */
    uint32_t fresh = l->tx_open ? (closed < LINK_WINDOW ? LINK_WINDOW - closed : 0u)
                                : LINK_WINDOW + 1u - closed;
    uint32_t win = fresh * LINK_MSG_MAX;
    if (l->tx_open) {
        uint32_t used = l->slot[(l->slot_base + closed) % NSLOT].len + LINK_MSG_HDR;
        uint32_t tail = used < LINK_MAX_PAYLOAD ? LINK_MAX_PAYLOAD - used : 0u;
        if (tail > win) {
            win = tail;
        }
    }
    return credit < win ? credit : win;
}

static bool dg_append(link_t *l, uint8_t type, const void *data, uint16_t len)
{
    return append_msg(l->dg_buf + LINK_HDR_SIZE, &l->dg_len, type, LINK_STREAM_NONE, data, len);
}

bool link_send_dgram(link_t *l, uint8_t type, const void *data, uint16_t len)
{
    if (len > LINK_MSG_MAX || !dg_append(l, type, data, len)) {
        l->st.tx_dgram_refused++;
        return false;
    }
    return true;
}

void link_set_rx_room(link_t *l, uint8_t stream, uint32_t room)
{
    if (stream < LINK_STREAMS) {
        /* The room is what the application had free at this moment: the
         * limit counts from the bytes delivered so far, not from those
         * delivered by the time the credit goes out. */
        l->rx_room[stream] = room;
        l->rx_room_base[stream] = l->rx_delivered[stream];
    }
}

/* ---- encode ----------------------------------------------------------- */

static bool encode_frame(link_t *l, uint8_t *frame, uint16_t plen, uint8_t flags, uint8_t seq)
{
    size_t flen = LINK_HDR_SIZE + plen + LINK_CRC_SIZE;
    uint16_t *blen = &l->txb_len[l->txb_fill];
    size_t lead = (*blen == 0) ? 1u : 0u; /* a zero first: ends any partial frame */
    if (*blen + lead + LINK_COBS_MAX(flen) + 1u > LINK_TXBUF) {
        return false;
    }
    if (l->rx_synced) {
        flags |= F_ACK;
        if (l->nak_pending) {
            flags |= F_NAK;
            l->nak_pending = false;
        }
        l->ack_pending = false;
    }
    frame[0] = LINK_FRAME_VERSION;
    frame[1] = flags;
    frame[2] = seq;
    frame[3] = l->tx_base;
    frame[4] = l->rx_expected;
    frame[5] = 0;
    put16(frame + 6, l->cfg.session);
    put16(frame + 8, l->peer_session);
    put16(frame + 10, plen);
    put32(frame + LINK_HDR_SIZE + plen, link_crc32(frame, LINK_HDR_SIZE + plen));

    uint8_t *dst = l->txb[l->txb_fill] + *blen;
    if (lead) {
        *dst++ = 0;
    }
    size_t n = link_cobs_encode(frame, flen, dst);
    dst[n] = 0;
    *blen = (uint16_t)(*blen + lead + n + 1u);
    l->st.tx_frames++;
    return true;
}

static void queue_credits(link_t *l, uint64_t now_us)
{
    if (!l->rx_synced) {
        return;
    }
    bool gap_ok = (now_us - l->last_credit_us) >= LINK_CREDIT_GAP_US;
    uint8_t msg[LINK_STREAMS * 5u];
    uint16_t n = 0;
    for (unsigned s = 0; s < LINK_STREAMS; s++) {
        uint32_t limit = l->rx_room[s] == LINK_ROOM_UNLIMITED
                       ? l->rx_delivered[s] + LINK_ROOM_UNLIMITED
                       : l->rx_room_base[s] + l->rx_room[s];
        if (l->credit_all || (gap_ok && limit != l->credit_sent[s])) {
            msg[n] = (uint8_t)s;
            put32(msg + n + 1, limit);
            n = (uint16_t)(n + 5u);
        }
    }
    if (n == 0 || !dg_append(l, LINK_MSG_CREDIT, msg, n)) {
        return;
    }
    for (uint16_t i = 0; i < n; i += 5u) {
        l->credit_sent[msg[i]] = get32(msg + i + 1);
    }
    l->credit_all = false;
    l->last_credit_us = now_us;
}

void link_poll(link_t *l, uint64_t now_us)
{
    /* Retransmit: the oldest frame unacknowledged too long, or a NAK. Not
     * while a go-back still waits for room in the TX buffer (tx_sent is
     * back at tx_base): sent_us is stale until the frame is encoded again. */
    if (l->tx_sent != l->tx_base) {
        link_slot_t *b = slot_of(l, l->tx_base);
        if (now_us - b->sent_us >= l->rto_us) {
            l->tx_sent = l->tx_base;
            l->rto_us = l->rto_us * 2u > LINK_RTO_MAX_US ? LINK_RTO_MAX_US : l->rto_us * 2u;
            l->st.tx_rto++;
            l->nak_used = false;
        } else if (l->nak_go_back) {
            l->tx_sent = l->tx_base;
            l->st.tx_nak_retx++;
        }
    }
    l->nak_go_back = false;

    /* Link-internal datagrams. */
    if (l->hello_due || (!l->rx_synced && now_us - l->last_hello_us >= LINK_HELLO_US)) {
        if (dg_append(l, LINK_MSG_HELLO, &l->hello, sizeof l->hello)) {
            l->hello_due = false;
            l->last_hello_us = now_us;
        }
    }
    if (now_us - l->last_hb_us >= LINK_HEARTBEAT_US) {
        link_heartbeat_t hb = {
            .uptime_ms = (uint32_t)(now_us / 1000u),
            .rx_frames = l->st.rx_frames,
            .rx_crc_err = l->st.rx_crc_err,
            .rx_cobs_err = l->st.rx_cobs_err,
            .tx_retx_frames = l->st.tx_retx_frames,
        };
        if (dg_append(l, LINK_MSG_HEARTBEAT, &hb, sizeof hb)) {
            l->last_hb_us = now_us;
            l->credit_all = true;
        }
    }
    queue_credits(l, now_us);

    for (;;) {
        /* Closed reliable frames not on the wire yet, retransmits first. */
        while (l->tx_sent != l->tx_next) {
            link_slot_t *s = slot_of(l, l->tx_sent);
            if (!encode_frame(l, s->buf, s->len, F_REL, l->tx_sent)) {
                return;
            }
            uint8_t off = (uint8_t)(l->tx_sent - l->tx_base);
            if (off < (uint8_t)(l->tx_hi - l->tx_base)) {
                l->st.tx_retx_frames++;
            } else {
                l->tx_hi = (uint8_t)(l->tx_sent + 1u);
            }
            s->sent_us = now_us;
            l->tx_sent++;
        }
        /* The open frame leaves when nothing is waiting behind the block out
         * with the platform, so messages batch while the wire is busy. */
        if (l->tx_open && slot_of(l, l->tx_next)->len > 0 &&
            (l->txb_len[l->txb_fill] == 0 ||
             slot_of(l, l->tx_next)->len >= LINK_MAX_PAYLOAD / 2u) &&
            close_open(l)) {
            continue;
        }
        break;
    }

    if (l->dg_len > 0) {
        if ((l->txb_len[l->txb_fill] == 0 || l->dg_len >= LINK_MAX_PAYLOAD / 2u) &&
            encode_frame(l, l->dg_buf, l->dg_len, 0, 0)) {
            l->dg_len = 0;
        }
    } else if (l->rx_synced && (l->nak_pending ||
               (l->ack_pending && now_us - l->ack_since_us >= LINK_ACK_DELAY_US))) {
        encode_frame(l, l->dg_buf, 0, 0, 0);
    }
}

const uint8_t *link_tx_take(link_t *l, size_t *n)
{
    if (l->txb_out || l->txb_len[l->txb_fill] == 0) {
        return NULL;
    }
    uint8_t out = l->txb_fill;
    l->txb_fill ^= 1u;
    l->txb_len[l->txb_fill] = 0;
    l->txb_out = true;
    *n = l->txb_len[out];
    l->st.tx_wire_bytes += (uint32_t)*n;
    return l->txb[out];
}

void link_tx_release(link_t *l)
{
    l->txb_len[l->txb_fill ^ 1u] = 0;
    l->txb_out = false;
}

/* ---- receive ---------------------------------------------------------- */

static void process_ack(link_t *l, uint8_t ack, bool nak)
{
    uint8_t k = (uint8_t)(ack - l->tx_base);
    if (k > (uint8_t)(l->tx_hi - l->tx_base)) {
        return; /* acks a frame never sent: stale or bogus */
    }
    if (k > 0) {
        bool sent_behind = (uint8_t)(l->tx_sent - l->tx_base) < k;
        l->tx_base = ack;
        l->slot_base = (uint8_t)((l->slot_base + k) % NSLOT);
        if (sent_behind) {
            l->tx_sent = l->tx_base;
        }
        l->rto_us = LINK_RTO_US;
        l->nak_used = false;
    }
    /* The peer saw a frame after a gap at tx_base: send again from there,
     * once per base (the frames behind the gap NAK too); the timeout
     * covers a resend that is lost again. */
    if (nak && l->tx_hi != l->tx_base && !l->nak_used) {
        l->nak_go_back = true;
        l->nak_used = true;
    }
}

static void deliver(link_t *l, const uint8_t *p, uint16_t plen, bool reliable, bool dst_ok,
                    uint64_t now_us)
{
    uint16_t off = 0;
    while (off + LINK_MSG_HDR <= plen) {
        link_msg_t m = {
            .type = p[off],
            .stream = p[off + 1],
            .reliable = reliable,
            .len = get16(p + off + 2),
            .data = p + off + LINK_MSG_HDR,
            .rx_us = now_us,
        };
        if ((uint32_t)off + LINK_MSG_HDR + m.len > plen) {
            l->st.rx_hdr_err++;
            return;
        }
        off = (uint16_t)(off + LINK_MSG_HDR + m.len);
        l->st.rx_msgs++;
        switch (m.type) {
        case LINK_MSG_CREDIT:
            if (dst_ok) {
                for (uint16_t i = 0; i + 5u <= m.len; i += 5u) {
                    uint8_t s = m.data[i];
                    if (s < LINK_STREAMS) {
                        l->tx_limit[s] = get32(m.data + i + 1);
                        l->tx_limit_valid |= (uint8_t)(1u << s);
                    }
                }
            }
            break;
        case LINK_MSG_HELLO:
            memset(&l->peer_hello, 0, sizeof l->peer_hello);
            memcpy(&l->peer_hello, m.data,
                   m.len < sizeof l->peer_hello ? m.len : sizeof l->peer_hello);
            l->peer_hello.fw[sizeof l->peer_hello.fw - 1u] = 0;
            l->peer_hello_valid = true;
            if (l->cfg.on_event) {
                l->cfg.on_event(l->cfg.ctx, LINK_EV_PEER_HELLO);
            }
            break;
        default:
            if (reliable && m.stream < LINK_STREAMS) {
                l->rx_delivered[m.stream] += m.len;
            }
            if (l->cfg.on_msg) {
                l->cfg.on_msg(l->cfg.ctx, &m);
            }
            break;
        }
    }
}

static void handle_frame(link_t *l, const uint8_t *f, size_t len, uint64_t now_us)
{
    if (len < LINK_HDR_SIZE + LINK_CRC_SIZE) {
        l->st.rx_hdr_err++;
        return;
    }
    if (get32(f + len - LINK_CRC_SIZE) != link_crc32(f, len - LINK_CRC_SIZE)) {
        l->st.rx_crc_err++;
        return;
    }
    uint16_t plen = get16(f + 10);
    uint16_t src = get16(f + 6);
    if (f[0] != LINK_FRAME_VERSION || LINK_HDR_SIZE + plen + LINK_CRC_SIZE != len || src == 0) {
        l->st.rx_hdr_err++;
        return;
    }
    uint8_t flags = f[1], seq = f[2], base = f[3], ack = f[4];
    bool dst_ok = get16(f + 8) == l->cfg.session;

    l->st.rx_frames++;
    l->last_rx_us = now_us;
    l->ever_rx = true;

    if (src != l->peer_session) {
        reset_session_state(l);
        l->peer_session = src;
        l->st.peer_new++;
        if (l->cfg.on_event) {
            l->cfg.on_event(l->cfg.ctx, LINK_EV_PEER_NEW);
        }
    }
    if (dst_ok && !l->rx_synced) {
        l->rx_synced = true;
        l->rx_expected = base;
        l->credit_all = true;
    }
    if (dst_ok && (flags & F_ACK)) {
        process_ack(l, ack, (flags & F_NAK) != 0);
    }

    const uint8_t *payload = f + LINK_HDR_SIZE;
    if (!(flags & F_REL)) {
        deliver(l, payload, plen, false, dst_ok, now_us);
        return;
    }
    if (!dst_ok) {
        l->st.rx_other_session++;
        return;
    }
    if (!l->ack_pending) {
        l->ack_pending = true;
        l->ack_since_us = now_us;
    }
    uint8_t d = (uint8_t)(seq - l->rx_expected);
    if (d == 0) {
        l->rx_expected++;
        deliver(l, payload, plen, true, true, now_us);
    } else if (d < 128u) {
        l->st.rx_ooo++;
        l->nak_pending = true;
    } else {
        l->st.rx_dup++;
    }
}

void link_rx(link_t *l, const uint8_t *data, size_t n, uint64_t now_us)
{
    l->st.rx_wire_bytes += (uint32_t)n;
    for (size_t i = 0; i < n; i++) {
        int r = link_cobs_dec_byte(&l->dec, data[i]);
        if (r > 0) {
            handle_frame(l, l->rxf, l->dec.len, now_us);
        } else if (r < 0) {
            l->st.rx_cobs_err++;
        }
    }
}

bool link_ready(const link_t *l) { return l->rx_synced; }

bool link_peer_up(const link_t *l, uint64_t now_us)
{
    return l->ever_rx && now_us - l->last_rx_us < LINK_PEER_TIMEOUT_US;
}

const link_hello_t *link_peer_hello(const link_t *l)
{
    return l->peer_hello_valid ? &l->peer_hello : NULL;
}

bool link_proto_match(const link_t *l)
{
    return l->peer_hello_valid && l->peer_hello.proto_version == l->cfg.proto_version;
}
