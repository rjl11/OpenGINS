#include "ntrip.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "fw_version.h"
#include "gnss_rx.h"
#include "ntrip_net.h"
#include "ntrip_proto.h"
#include "rtcm_frame.h"

#define READS_PER_POLL 8u   /* pbufs looked at per main-loop pass */

static ntrip_t s_n;
static rtcm_frame_t s_fr;
static eth_rtcm_out_fn s_out;
static bool s_inited;
static unsigned s_which = NTRIP_NET_AUTO;
static const char *s_net_name = "";
static char s_agent[48];

/* The GGA for the caster: the last fix, kept after it is lost. */
static ntrip_fix_t s_fix;
static bool s_fix_have;

/* Room for RTCM bytes downstream (ntrip_client_set_room()). */
#ifndef NTRIP_ROOM_DEFAULT
#define NTRIP_ROOM_DEFAULT gnss_rx_tx_free
#endif
static size_t (*s_room)(void) = NTRIP_ROOM_DEFAULT;

/* Counters for the status. */
static uint32_t s_held_max, s_tx_wait, s_forwarded, s_not_selected, s_refused;

/* ---- the session's io ----------------------------------------------------------- */

static bool io_connect(void *ctx, const char *host, uint16_t port)
{
    (void)ctx;
    return ntrip_net_open(host, port);
}

static bool io_send(void *ctx, const void *d, size_t n)
{
    (void)ctx;
    return ntrip_net_send(d, n);
}

static void io_close(void *ctx)
{
    (void)ctx;
    ntrip_net_close();
}

static void on_frame(void *ctx, const uint8_t *f, size_t len)
{
    (void)ctx;
    ntrip_note_frame(&s_n);
    switch (s_out(f, len)) {
    case ETH_RTCM_FORWARDED:    s_forwarded++; break;
    case ETH_RTCM_NOT_SELECTED: s_not_selected++; break;
    default:                    s_refused++; break;
    }
}

/* The body into the framer, but only as much as COM1's TX ring can take
 * once framed: every frame the push completes is at most the bytes already
 * held by the framer plus the new ones. The rest stays in TCP. */
static size_t io_body(void *ctx, const uint8_t *d, size_t n)
{
    (void)ctx;
    size_t room = s_room ? s_room() : 0;
    if (room <= s_fr.n) {
        s_tx_wait++;
        return 0;
    }
    room -= s_fr.n;
    if (n > room) {
        n = room;
        s_tx_wait++;
    }
    rtcm_frame_push(&s_fr, d, n, on_frame, NULL);
    return n;
}

static bool io_gga(void *ctx, char *out, size_t cap)
{
    (void)ctx;
    if (!s_fix_have) return false;
    return ntrip_gga_format(out, cap, s_fix.utc_s, s_fix.lat, s_fix.lon, s_fix.quality, s_fix.n_sv, s_fix.hdop,
                            s_fix.hgt, s_fix.und) > 0;
}

/* ---- public --------------------------------------------------------------------- */

void ntrip_client_init(eth_rtcm_out_fn out)
{
    s_out = out;
    snprintf(s_agent, sizeof s_agent, "OpenGINS/%s", app_fw_version);
    ntrip_net_init();
    rtcm_frame_init(&s_fr);
    const ntrip_io_t io = { NULL, io_connect, io_send, io_close, io_body, io_gga };
    ntrip_init(&s_n, &io);
    s_inited = true;
}

void ntrip_client_apply(const settings_t *s, uint64_t now)
{
    if (!s_inited) return;
    ntrip_net_set_dns(s->eth_dns);
    s_which = s->ntrip_net;
    ntrip_cfg_t c;
    memset(&c, 0, sizeof c);
    snprintf(c.host, sizeof c.host, "%s", s->ntrip_host);
    c.port = s->ntrip_port;
    snprintf(c.mount, sizeof c.mount, "%s", s->ntrip_mount);
    snprintf(c.user, sizeof c.user, "%s", s->ntrip_user);
    snprintf(c.pass, sizeof c.pass, "%s", s->ntrip_pass);
    c.raw_tcp = s->ntrip_mode == SETTINGS_NTRIP_MODE_TCP;
    c.gga_s = s->ntrip_gga_s;
    c.agent = s_agent;
    /* The network is checked first, so a session starts at once when it is up. */
    ntrip_set_net(&s_n, ntrip_net_ready(s_which, &s_net_name), now);
    ntrip_configure(&s_n, &c, s->ntrip_on != 0, now);
}

void ntrip_client_note_fix(const um980_nav_t *n, int quality, float hdop)
{
    ntrip_fix_t f;
    if (ntrip_fix_from_nav(n, quality, hdop, &f)) ntrip_client_set_fix(&f);
}

void ntrip_client_set_fix(const ntrip_fix_t *f)
{
    s_fix = *f;
    s_fix_have = true;
}

void ntrip_client_set_room(size_t (*room)(void)) { s_room = room; }

bool ntrip_client_poll(uint64_t now)
{
    if (!s_inited || s_n.st.state == NTRIP_ST_OFF) return false;
    bool worked = false;

    /* The network: checked every pass (a few register reads). */
    ntrip_set_net(&s_n, ntrip_net_ready(s_which, &s_net_name), now);

    /* Received bytes first, so a close behind them comes after them. */
    for (unsigned i = 0; i < READS_PER_POLL; i++) {
        const uint8_t *p;
        size_t n = ntrip_net_peek(&p);
        if (n == 0) break;
        size_t k = ntrip_rx(&s_n, p, n, now);
        ntrip_net_consume(k);
        worked = true;
        if (k < n) break; /* no room in COM1's ring: the rest waits in TCP */
    }
    uint32_t held = ntrip_net_held();
    if (held > s_held_max) s_held_max = held;

    ntrip_net_err_t why;
    switch (ntrip_net_event(&why)) {
    case NTRIP_NET_EV_CONNECTED:
        ntrip_on_connected(&s_n, now);
        worked = true;
        break;
    case NTRIP_NET_EV_CLOSED:
        ntrip_on_closed(&s_n, why, now);
        worked = true;
        break;
    default:
        break;
    }
    ntrip_tick(&s_n, now);
    return worked;
}

void ntrip_client_snap(ntrip_client_snap_t *o, uint64_t now)
{
    memset(o, 0, sizeof *o);
    o->running = s_inited;
    if (!s_inited) return;
    const ntrip_status_t *st = ntrip_status(&s_n);
    o->state = (uint8_t)st->state;
    o->last_cat = (uint8_t)st->last_cat;
    o->version = st->version;
    o->chunked = st->chunked;
    o->raw_tcp = s_n.cfg.raw_tcp;
    o->port = s_n.cfg.port;
    o->connects = st->connects;
    o->streams = st->streams;
    o->frames = st->frames;
    o->gga_sent = st->gga_sent;
    o->bytes = st->bytes;
    o->data_age_ms = st->t_last_data_us == 0 ? -1 : (int32_t)((now - st->t_last_data_us) / 1000u);
    o->retry_in_s = (int32_t)((st->retry_at_us > now ? st->retry_at_us - now : 0) / 1000000u);
    o->forwarded = s_forwarded;
    o->not_selected = s_not_selected;
    o->refused = s_refused;
    o->crc_errors = s_fr.crc_errors;
    o->skipped = s_fr.skipped;
    o->held_max = s_held_max;
    o->tx_waits = s_tx_wait;
    snprintf(o->net, sizeof o->net, "%s", s_net_name);
    snprintf(o->host, sizeof o->host, "%s", s_n.cfg.host);
    snprintf(o->mount, sizeof o->mount, "%s", s_n.cfg.mount);
    snprintf(o->message, sizeof o->message, "%s", st->message);
    snprintf(o->first_line, sizeof o->first_line, "%s", st->first_line);
}

void ntrip_client_print(uint64_t now)
{
    ntrip_client_snap_t sn;
    ntrip_client_snap(&sn, now);
    ntrip_snap_print(&sn);
}

void ntrip_client_json(jw_t *w, uint64_t now)
{
    ntrip_client_snap_t sn;
    ntrip_client_snap(&sn, now);
    ntrip_snap_json(w, &sn);
}
