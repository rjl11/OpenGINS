/* NTPv4 client/server replies from the GNSS time model (ntp_server.h,
 * plans/ntp-server.md). Packet layout: RFC 5905 §7.3. */
#include "ntp_server.h"

#include <string.h>

#define MODE_CLIENT  3u
#define MODE_SERVER  4u
#define LI_NONE      0u
#define LI_UNSYNC    3u

/* Offsets in the packet. */
#define OFS_STRATUM  1
#define OFS_POLL     2
#define OFS_PREC     3
#define OFS_RDELAY   4
#define OFS_RDISP    8
#define OFS_REFID    12
#define OFS_REF      16
#define OFS_ORG      24
#define OFS_REC      32
#define OFS_XMT      40

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

static void put_ts(uint8_t *p, const gnss_time_utc_t *u)
{
    put_u32(p, (uint32_t)u->ntp_s); /* era wrap: the low 32 bits */
    put_u32(p + 4, u->ntp_frac);
}

void ntp_server_init(ntp_server_t *s, const gnss_time_t *time)
{
    memset(s, 0, sizeof *s);
    s->time = time;
    s->enabled = true;
}

void ntp_server_enable(ntp_server_t *s, bool on) { s->enabled = on; }

/* Token bucket: true if a reply may go out now. */
static bool take_token(ntp_server_t *s, uint64_t now_us)
{
    const uint64_t full = (uint64_t)NTP_RATE_PER_S * 1000000u;
    if (!s->have_bucket) {
        s->tokens = full;
        s->have_bucket = true;
    } else if (now_us > s->t_bucket) {
        s->tokens += (now_us - s->t_bucket) * NTP_RATE_PER_S;
        if (s->tokens > full) s->tokens = full;
    }
    s->t_bucket = now_us;
    if (s->tokens < 1000000u) {
        return false;
    }
    s->tokens -= 1000000u;
    return true;
}

bool ntp_server_reply(ntp_server_t *s, const uint8_t *req, size_t len, uint64_t t_rx_us, uint64_t now_us,
                      uint8_t out[NTP_PKT_LEN])
{
    s->requests++;
    if (!s->enabled) {
        s->off++;
        return false;
    }
    if (req == NULL || len < NTP_PKT_LEN) {
        s->bad++;
        return false;
    }
    const unsigned vn = (req[0] >> 3) & 7u;
    const unsigned mode = req[0] & 7u;
    if (mode != MODE_CLIENT || vn < 1u || vn > 4u) {
        s->bad++;
        return false;
    }

    memset(out, 0, NTP_PKT_LEN);
    memcpy(out + OFS_ORG, req + OFS_XMT, 8); /* origin: the client's transmit */

    if (!take_token(s, now_us)) {
        if (s->kissed && now_us - s->t_kiss < NTP_KISS_GAP_US) {
            s->capped++;
            return false;
        }
        s->kissed = true;
        s->t_kiss = now_us;
        s->kisses++;
        out[0] = (uint8_t)((LI_UNSYNC << 6) | (vn << 3) | MODE_SERVER);
        out[OFS_STRATUM] = 0u;
        out[OFS_POLL] = req[OFS_POLL];
        memcpy(out + OFS_REFID, "RATE", 4);
        return true;
    }

    int poll = (int8_t)req[OFS_POLL];
    if (poll < NTP_POLL_MIN) poll = NTP_POLL_MIN;
    if (poll > NTP_POLL_MAX) poll = NTP_POLL_MAX;
    out[OFS_POLL] = (uint8_t)poll;
    out[OFS_PREC] = (uint8_t)(int8_t)NTP_PRECISION;

    gnss_time_utc_t rx, ref;
    gnss_time_state_t st = gnss_time_utc(s->time, t_rx_us, now_us, &rx);
    bool synced = st == GNSS_TIME_SYNC || st == GNSS_TIME_HOLDOVER;
    if (synced) {
        out[0] = (uint8_t)((LI_NONE << 6) | (vn << 3) | MODE_SERVER);
        out[OFS_STRATUM] = 1u;
        memcpy(out + OFS_REFID, "GPS\0", 4);
        /* Root dispersion, 16.16 seconds, rounded up. */
        uint64_t d = ((uint64_t)rx.disp_us * 65536u + 999999u) / 1000000u;
        put_u32(out + OFS_RDISP, d > UINT32_MAX ? UINT32_MAX : (uint32_t)(d ? d : 1u));
        s->replies++;
    } else {
        out[0] = (uint8_t)((LI_UNSYNC << 6) | (vn << 3) | MODE_SERVER);
        out[OFS_STRATUM] = 16u;
        s->unsynced++;
    }
    if (st != GNSS_TIME_NONE) {
        gnss_time_utc(s->time, s->time->t_anchor_us, now_us, &ref);
        put_ts(out + OFS_REF, &ref);
        put_ts(out + OFS_REC, &rx);
    }
    return true;
}

void ntp_server_stamp_tx(const ntp_server_t *s, uint8_t out[NTP_PKT_LEN], uint64_t t_tx_us)
{
    if (out[OFS_STRATUM] == 0u) {
        return; /* a kiss */
    }
    gnss_time_utc_t tx;
    if (gnss_time_utc(s->time, t_tx_us, t_tx_us, &tx) == GNSS_TIME_NONE) {
        return;
    }
    put_ts(out + OFS_XMT, &tx);
}
