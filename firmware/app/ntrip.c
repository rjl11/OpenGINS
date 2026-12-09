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
static struct {
    bool     have;
    double   utc_s, lat, lon, hgt;
    float    und, hdop;
    int      quality, n_sv;
} s_fix;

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
    size_t room = gnss_rx_tx_free();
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
    if (!s_fix.have) return false;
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
    if (!n->pos_usable || quality <= 0) return;
    double tod = fmod((double)n->tow_ms / 1000.0 - (double)n->leap_s, 86400.0);
    if (tod < 0) tod += 86400.0;
    s_fix.utc_s = tod;
    s_fix.lat = n->lat_deg;
    s_fix.lon = n->lon_deg;
    s_fix.hgt = n->hgt_msl_m;
    s_fix.und = n->undulation_m;
    s_fix.n_sv = n->n_used;
    s_fix.hdop = hdop > 0.0f ? hdop : 1.0f;
    s_fix.quality = quality;
    s_fix.have = true;
}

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

static long age_ms(uint64_t now, uint64_t t) { return t == 0 ? -1 : (long)((now - t) / 1000u); }

void ntrip_client_print(uint64_t now)
{
    if (!s_inited) return;
    const ntrip_status_t *st = ntrip_status(&s_n);
    if (st->state == NTRIP_ST_OFF) return;
    printf("NTRIP %-11s %s:%u/%s on %s", ntrip_state_name(st->state), s_n.cfg.host, (unsigned)s_n.cfg.port,
           s_n.cfg.raw_tcp ? "(raw tcp)" : s_n.cfg.mount, s_net_name);
    if (st->state == NTRIP_ST_STREAM) {
        printf("  v%u%s %lu frames %llu B, data %ld ms ago, GGA %lu", (unsigned)st->version,
               st->chunked ? " chunked" : "", (unsigned long)st->frames, (unsigned long long)st->bytes,
               age_ms(now, st->t_last_data_us), (unsigned long)st->gga_sent);
    } else if (st->state == NTRIP_ST_WAIT) {
        printf("  retry in %lu s", (unsigned long)((st->retry_at_us > now ? st->retry_at_us - now : 0) / 1000000u));
    }
    printf("  forwarded %lu, not selected %lu, refused %lu, crc %lu, skipped %lu, held max %lu, tx waits %lu, "
           "connects %lu\n",
           (unsigned long)s_forwarded, (unsigned long)s_not_selected, (unsigned long)s_refused,
           (unsigned long)s_fr.crc_errors, (unsigned long)s_fr.skipped, (unsigned long)s_held_max,
           (unsigned long)s_tx_wait, (unsigned long)st->connects);
    if (st->last_cat != NTRIP_CAT_NONE) {
        printf("      last: %s: %s%s%s\n", ntrip_cat_name(st->last_cat), st->message,
               st->first_line[0] ? " | " : "", st->first_line);
    }
}

void ntrip_client_json(jw_t *w, uint64_t now)
{
    jw_obj(w, "ntrip");
    if (!s_inited) {
        jw_str(w, "state", "not running");
        jw_end(w, '}');
        return;
    }
    const ntrip_status_t *st = ntrip_status(&s_n);
    jw_str(w, "state", ntrip_state_name(st->state));
    jw_str(w, "net", s_net_name);
    jw_str(w, "caster", s_n.cfg.host);
    jw_int(w, "port", s_n.cfg.port);
    jw_str(w, "mount", s_n.cfg.raw_tcp ? "" : s_n.cfg.mount);
    jw_int(w, "version", st->version);
    jw_bool(w, "chunked", st->chunked);
    jw_str(w, "last_error", ntrip_cat_name(st->last_cat));
    jw_str(w, "message", st->message);
    jw_str(w, "first_line", st->first_line);
    jw_int(w, "frames", st->frames);
    jw_int(w, "bytes", (long long)st->bytes);
    if (st->state == NTRIP_ST_STREAM) jw_int(w, "data_age_ms", age_ms(now, st->t_last_data_us));
    else jw_null(w, "data_age_ms");
    if (st->state == NTRIP_ST_WAIT)
        jw_int(w, "retry_in_s", (long long)((st->retry_at_us > now ? st->retry_at_us - now : 0) / 1000000u));
    jw_int(w, "gga_sent", st->gga_sent);
    jw_int(w, "connects", st->connects);
    jw_int(w, "streams", st->streams);
    jw_int(w, "forwarded", s_forwarded);
    jw_int(w, "not_selected", s_not_selected);
    jw_int(w, "refused", s_refused);
    jw_int(w, "crc_errors", s_fr.crc_errors);
    jw_int(w, "skipped", s_fr.skipped);
    jw_int(w, "held_max", s_held_max);
    jw_int(w, "tx_waits", s_tx_wait);
    jw_end(w, '}');
}
