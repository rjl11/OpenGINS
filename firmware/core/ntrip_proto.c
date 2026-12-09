#include "ntrip_proto.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* Seconds to wait after consecutive failed attempts; the last repeats. */
static const uint8_t k_backoff_s[] = { 1, 2, 4, 8, 15 };

/* ---- small text helpers ------------------------------------------------------- */

static char lower(char c) { return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c; }

/* text (lower case) contains word (lower case). */
static bool has(const char *text, const char *word)
{
    return strstr(text, word) != NULL;
}

static bool has_any(const char *text, const char *const *words)
{
    for (; *words != NULL; words++) {
        if (has(text, *words)) return true;
    }
    return false;
}

static bool starts_with(const uint8_t *d, size_t n, const char *p)
{
    size_t k = strlen(p);
    return n >= k && memcmp(d, p, k) == 0;
}

static bool starts_with_nocase(const char *s, size_t n, const char *p)
{
    size_t k = strlen(p);
    if (n < k) return false;
    for (size_t i = 0; i < k; i++) {
        if (lower(s[i]) != lower(p[i])) return false;
    }
    return true;
}

/* The value of header line "name:" (case ignored), lower-cased into out. */
static void header_value(const char *hdr, size_t n, const char *name, char *out, size_t cap)
{
    out[0] = '\0';
    size_t k = strlen(name);
    size_t i = 0;
    while (i < n) {
        size_t e = i;
        while (e < n && hdr[e] != '\n') e++;
        /* line hdr[i..e) */
        size_t j = i;
        while (j < e && (hdr[j] == ' ' || hdr[j] == '\t')) j++;
        if (e - j > k && starts_with_nocase(hdr + j, e - j, name)) {
            size_t c = j + k;
            while (c < e && (hdr[c] == ' ' || hdr[c] == '\t')) c++;
            if (c < e && hdr[c] == ':') {
                c++;
                size_t o = 0;
                while (c < e && o + 1 < cap) {
                    char ch = hdr[c++];
                    if (ch == '\r') break;
                    out[o++] = lower(ch);
                }
                out[o] = '\0';
                return;
            }
        }
        i = e + 1;
    }
}

/* ---- Base64, request ---------------------------------------------------------- */

size_t ntrip_base64(const uint8_t *in, size_t n, char *out, size_t cap)
{
    static const char k[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t need = (n + 2) / 3 * 4;
    if (need + 1 > cap) {
        if (cap > 0) out[0] = '\0';
        return 0;
    }
    size_t o = 0;
    for (size_t i = 0; i < n; i += 3) {
        uint32_t v = (uint32_t)in[i] << 16;
        if (i + 1 < n) v |= (uint32_t)in[i + 1] << 8;
        if (i + 2 < n) v |= in[i + 2];
        out[o++] = k[(v >> 18) & 63];
        out[o++] = k[(v >> 12) & 63];
        out[o++] = i + 1 < n ? k[(v >> 6) & 63] : '=';
        out[o++] = i + 2 < n ? k[v & 63] : '=';
    }
    out[o] = '\0';
    return o;
}

typedef struct {
    char  *p;
    size_t n, cap;
    bool   over;
} sb_t;

static void sb_add(sb_t *b, const char *s)
{
    size_t k = strlen(s);
    if (b->over || b->n + k + 1 > b->cap) {
        b->over = true;
        return;
    }
    memcpy(b->p + b->n, s, k + 1);
    b->n += k;
}

size_t ntrip_build_request(const ntrip_cfg_t *cfg, int version, const char *gga, char *out, size_t cap)
{
    sb_t b = { out, 0, cap, cap == 0 };
    if (cap > 0) out[0] = '\0';
    const bool v2 = version == 2;

    /* The mount point, percent-escaped (anything but RFC 3986's unreserved). */
    char mount[NTRIP_MOUNT_MAX * 3 + 1];
    size_t m = 0;
    for (const char *c = cfg->mount; *c != '\0' && m + 4 < sizeof mount; c++) {
        unsigned char u = (unsigned char)*c;
        if ((u >= 'A' && u <= 'Z') || (u >= 'a' && u <= 'z') || (u >= '0' && u <= '9') || u == '-' || u == '.' ||
            u == '_' || u == '~') {
            mount[m++] = (char)u;
        } else {
            static const char hex[] = "0123456789ABCDEF";
            mount[m++] = '%';
            mount[m++] = hex[u >> 4];
            mount[m++] = hex[u & 15];
        }
    }
    mount[m] = '\0';

    char t[NTRIP_HOST_MAX + 16];
    sb_add(&b, "GET /");
    sb_add(&b, mount);
    sb_add(&b, v2 ? " HTTP/1.1\r\n" : " HTTP/1.0\r\n");
    if (v2) {
        sb_add(&b, "Host: ");
        sb_add(&b, cfg->host);
        if (cfg->port != 80) {
            snprintf(t, sizeof t, ":%u", (unsigned)cfg->port);
            sb_add(&b, t);
        }
        sb_add(&b, "\r\nNtrip-Version: Ntrip/2.0\r\n");
    }
    sb_add(&b, "User-Agent: NTRIP ");
    sb_add(&b, cfg->agent != NULL ? cfg->agent : "OpenGINS");
    sb_add(&b, "\r\n");
    if (cfg->user[0] != '\0' || cfg->pass[0] != '\0') {
        char login[NTRIP_USER_MAX + NTRIP_PASS_MAX + 2];
        char b64[(sizeof login + 2) / 3 * 4 + 1];
        int k = snprintf(login, sizeof login, "%s:%s", cfg->user, cfg->pass);
        ntrip_base64((const uint8_t *)login, (size_t)k, b64, sizeof b64);
        sb_add(&b, "Authorization: Basic ");
        sb_add(&b, b64);
        sb_add(&b, "\r\n");
    }
    if (v2 && gga != NULL && gga[0] != '\0') {
        sb_add(&b, "Ntrip-GGA: ");
        sb_add(&b, gga);
        sb_add(&b, "\r\n");
    }
    if (v2) sb_add(&b, "Connection: close\r\n");
    sb_add(&b, "\r\n");
    if (b.over) {
        if (cap > 0) out[0] = '\0';
        return 0;
    }
    return b.n;
}

/* ---- the reply header --------------------------------------------------------- */

/* Index where the first line's text ends, *next past its line break; -1 if
 * there is no line break yet. */
static long line_end(const uint8_t *d, size_t n, size_t *next)
{
    const uint8_t *lf = memchr(d, '\n', n);
    if (lf == NULL) return -1;
    size_t i = (size_t)(lf - d);
    *next = i + 1;
    return (i > 0 && d[i - 1] == '\r') ? (long)i - 1 : (long)i;
}

static bool header_text(uint8_t b) { return b == '\r' || b == '\n' || (b >= 0x20 && b < 0x7f); }

bool ntrip_header_end(const uint8_t *d, size_t n, size_t *hdr_len, size_t *body_off)
{
    size_t next;
    long first = line_end(d, n, &next);
    /* RTKLIB / RTKBase: "ICY 200 OK" and one line break, then the stream with
     * no blank line, also to a 2.0 request. */
    if (first >= 0 && starts_with(d, n, "ICY ") && next < n && !header_text(d[next])) {
        *hdr_len = (size_t)first;
        *body_off = next;
        return true;
    }
    for (size_t i = 0; i < n; i++) {
        if (d[i] != '\n') continue;
        if (i + 1 < n && d[i + 1] == '\n') {
            *hdr_len = i;
            *body_off = i + 2;
            return true;
        }
        if (i + 2 < n && d[i + 1] == '\r' && d[i + 2] == '\n') {
            *hdr_len = (i > 0 && d[i - 1] == '\r') ? i - 1 : i;
            *body_off = i + 3;
            return true;
        }
    }
    return false;
}

bool ntrip_icy_line_only(const uint8_t *d, size_t n)
{
    size_t next;
    return starts_with(d, n, "ICY ") && line_end(d, n, &next) >= 0 && next == n;
}

static bool looks_like_sourcetable(const uint8_t *b, size_t n)
{
    return starts_with(b, n, "STR;") || starts_with(b, n, "CAS;") || starts_with(b, n, "NET;") ||
           starts_with(b, n, "SOURCETABLE");
}

static const char *const k_busy_words[] = { "too many", "already", "in use", "banned", "blocked", "busy", "limit",
                                            "try again", "start up", "starting up", NULL };
static const char *const k_login_words[] = { "password", "unauthor", "login", "credential", "user", NULL };
static const char *const k_mount_words[] = { "mount", "not found", "no such", NULL };

static ntrip_reply_t reply(ntrip_cat_t cat, bool chunked, const char *msg)
{
    ntrip_reply_t r = { cat, chunked, false, msg };
    return r;
}

/* Free text (lower case) matched on key words; otherwise cat / msg. */
static ntrip_reply_t from_text(const char *t, bool chunked, ntrip_cat_t cat, const char *msg, bool v2nu)
{
    if (has_any(t, k_busy_words))
        return reply(NTRIP_CAT_BUSY, chunked, "the caster cannot take another connection now (busy, starting up, or this login is in use)");
    if (has(t, "email") || has(t, "e-mail"))
        return reply(NTRIP_CAT_LOGIN, chunked, "this caster wants an e-mail address as the user name");
    if (has_any(t, k_login_words))
        return reply(NTRIP_CAT_LOGIN, chunked, "login refused (check the user name and password)");
    if (has_any(t, k_mount_words))
        return reply(NTRIP_CAT_MOUNT, chunked, "mount point not found");
    ntrip_reply_t r = reply(cat, chunked, msg);
    r.v2_not_understood = v2nu && cat == NTRIP_CAT_NOT_UNDERSTOOD;
    return r;
}

ntrip_reply_t ntrip_classify(const char *hdr, size_t hdr_len, const uint8_t *body, size_t body_n)
{
    char ct[48], te[48];
    header_value(hdr, hdr_len, "Content-Type", ct, sizeof ct);
    header_value(hdr, hdr_len, "Transfer-Encoding", te, sizeof te);
    const bool chunked = has(te, "chunked");

    /* The first line, trimmed. */
    size_t a = 0, e = 0;
    while (e < hdr_len && hdr[e] != '\n') e++;
    while (a < e && (hdr[a] == ' ' || hdr[a] == '\t' || hdr[a] == '\r')) a++;
    while (e > a && (hdr[e - 1] == ' ' || hdr[e - 1] == '\t' || hdr[e - 1] == '\r')) e--;
    const char *first = hdr + a;
    const size_t fn = e - a;

    /* Lower-cased first line and the start of the body, for the key words. */
    char t[320];
    size_t tn = 0;
    for (size_t i = 0; i < fn && tn + 1 < sizeof t; i++) t[tn++] = lower(first[i]);
    if (tn + 1 < sizeof t) t[tn++] = ' ';
    for (size_t i = 0; i < body_n && i < 256 && tn + 1 < sizeof t; i++) {
        uint8_t c = body[i];
        t[tn++] = (c >= 32 && c < 127) ? lower((char)c) : ' ';
    }
    t[tn] = '\0';
    char tf[sizeof t]; /* the first line alone */
    size_t fl = fn < sizeof tf - 1 ? fn : sizeof tf - 1;
    for (size_t i = 0; i < fl; i++) tf[i] = lower(first[i]);
    tf[fl] = '\0';

    if (fn == 0) return reply(NTRIP_CAT_NOT_UNDERSTOOD, chunked, "the caster sent an empty reply");
    if (starts_with_nocase(first, fn, "SOURCETABLE"))
        return reply(NTRIP_CAT_MOUNT, chunked, "mount point not found (the caster sent its source table)");
    if (starts_with((const uint8_t *)first, fn, "ICY 200")) {
        return looks_like_sourcetable(body, body_n)
                   ? reply(NTRIP_CAT_MOUNT, chunked, "mount point not found (the caster sent its source table)")
                   : reply(NTRIP_CAT_ACCEPTED, chunked, "");
    }
    if (starts_with_nocase(first, fn, "ERROR"))
        return from_text(tf, chunked, NTRIP_CAT_NOT_UNDERSTOOD, "the caster refused the request", false);

    /* "HTTP/d.d" spaces, three digits. */
    int code = -1;
    if (fn >= 12 && memcmp(first, "HTTP/", 5) == 0 && first[5] >= '0' && first[5] <= '9' && first[6] == '.' &&
        first[7] >= '0' && first[7] <= '9' && (first[8] == ' ' || first[8] == '\t')) {
        size_t i = 8;
        while (i < fn && (first[i] == ' ' || first[i] == '\t')) i++;
        if (i + 3 <= fn && first[i] >= '0' && first[i] <= '9' && first[i + 1] >= '0' && first[i + 1] <= '9' &&
            first[i + 2] >= '0' && first[i + 2] <= '9') {
            code = (first[i] - '0') * 100 + (first[i + 1] - '0') * 10 + (first[i + 2] - '0');
        }
    }
    if (code < 0)
        return from_text(tf, chunked, NTRIP_CAT_NOT_UNDERSTOOD, "unexpected caster reply", true);

    switch (code) {
    case 200:
        if (has(ct, "sourcetable") || looks_like_sourcetable(body, body_n))
            return reply(NTRIP_CAT_MOUNT, chunked, "mount point not found (the caster sent its source table)");
        if (body_n > 0 && body[0] == '<')
            return reply(NTRIP_CAT_NOT_UNDERSTOOD, chunked,
                         "this address answered with a web page, not an NTRIP caster (check the address and port)");
        return reply(NTRIP_CAT_ACCEPTED, chunked, "");
    case 401:
        /* Some casters also answer 401 for a mount point they do not have. */
        return reply(NTRIP_CAT_LOGIN, chunked, "authentication failed (check the user name, password and mount point)");
    case 403:
        return from_text(t, chunked, NTRIP_CAT_LOGIN, "access denied", false);
    case 404:
        return reply(NTRIP_CAT_MOUNT, chunked, "mount point not found");
    case 429: case 502: case 503: case 504:
        return reply(NTRIP_CAT_BUSY, chunked, "the caster is busy or unavailable");
    case 400:
        /* A caster that does not know NTRIP 2.0 may answer this way. */
        return from_text(t, chunked, NTRIP_CAT_NOT_UNDERSTOOD, "the caster refused the request (bad request)", true);
    case 505: {
        ntrip_reply_t r = reply(NTRIP_CAT_NOT_UNDERSTOOD, chunked, "the caster refused the request (HTTP version)");
        r.v2_not_understood = true;
        return r;
    }
    default:
        return from_text(t, chunked, NTRIP_CAT_NOT_UNDERSTOOD, "the caster refused the request", false);
    }
}

/* ---- chunked transfer decoding ------------------------------------------------ */

enum { CH_SIZE, CH_EXT, CH_SIZE_LF, CH_DATA, CH_DATA_CR, CH_DATA_LF, CH_DONE };

void ntrip_chunk_init(ntrip_chunk_t *c) { memset(c, 0, sizeof *c); }

static int hexval(uint8_t b)
{
    if (b >= '0' && b <= '9') return b - '0';
    if (b >= 'a' && b <= 'f') return b - 'a' + 10;
    if (b >= 'A' && b <= 'F') return b - 'A' + 10;
    return -1;
}

size_t ntrip_chunk_feed(ntrip_chunk_t *c, const uint8_t *d, size_t n, ntrip_chunk_out_t out, void *ctx)
{
    size_t i = 0;
    while (i < n) {
        if (c->broken) {
            return i + out(ctx, d + i, n - i);
        }
        uint8_t b = d[i];
        switch (c->st) {
        case CH_SIZE: {
            int v = hexval(b);
            if (v >= 0 && c->remaining <= 0x0FFFFFFFu) {
                c->remaining = c->remaining * 16u + (uint32_t)v;
                c->size_seen = true;
                i++;
            } else if (c->size_seen && b == ';') {
                c->st = CH_EXT;
                i++;
            } else if (c->size_seen && b == '\r') {
                c->st = CH_SIZE_LF;
                i++;
            } else if (c->size_seen && b == ' ') {
                i++; /* some servers pad the size */
            } else {
                c->broken = true;
            }
            break;
        }
        case CH_EXT:
            if (b == '\r') c->st = CH_SIZE_LF;
            i++;
            break;
        case CH_SIZE_LF:
            if (b != '\n') { c->broken = true; break; }
            c->st = c->remaining == 0 ? CH_DONE : CH_DATA;
            i++;
            break;
        case CH_DATA: {
            size_t take = n - i < c->remaining ? n - i : c->remaining;
            size_t k = out(ctx, d + i, take);
            i += k;
            c->remaining -= (uint32_t)k;
            if (c->remaining == 0) c->st = CH_DATA_CR;
            if (k < take) return i;
            break;
        }
        case CH_DATA_CR:
            if (b != '\r') { c->broken = true; break; }
            c->st = CH_DATA_LF;
            i++;
            break;
        case CH_DATA_LF:
            if (b != '\n') { c->broken = true; break; }
            c->st = CH_SIZE;
            c->size_seen = false;
            i++;
            break;
        default: /* CH_DONE: trailers are not data */
            return n;
        }
    }
    return i;
}

/* ---- GGA ---------------------------------------------------------------------- */

size_t ntrip_gga_format(char *out, size_t cap, double utc_s, double lat_deg, double lon_deg, int quality,
                        int n_sv, float hdop, double hgt_msl_m, float undulation_m)
{
    /* Minutes to 5 decimals, from whole units so 59.999999' never prints as 60'. */
    const double k = 60.0 * 100000.0;
    long long la = llround(fabs(lat_deg) * k), lo = llround(fabs(lon_deg) * k);
    long long cs = llround(utc_s * 100.0) % 8640000LL;
    if (cs < 0) cs += 8640000LL;
    if (n_sv < 0) n_sv = 0;
    if (n_sv > 99) n_sv = 99;
    char body[NTRIP_GGA_MAX];
    int m = snprintf(body, sizeof body,
                     "GPGGA,%02d%02d%02d.%02d,%02lld%02lld.%05lld,%c,%03lld%02lld.%05lld,%c,%d,%02d,%.1f,%.1f,M,%.1f,M,,",
                     (int)(cs / 360000), (int)(cs / 6000 % 60), (int)(cs / 100 % 60), (int)(cs % 100),
                     la / (long long)k, la / 100000 % 60, la % 100000, lat_deg < 0 ? 'S' : 'N',
                     lo / (long long)k, lo / 100000 % 60, lo % 100000, lon_deg < 0 ? 'W' : 'E', quality, n_sv,
                     (double)hdop, hgt_msl_m, (double)undulation_m);
    if (m < 0 || (size_t)m >= sizeof body) return 0;
    uint8_t x = 0;
    for (int i = 0; i < m; i++) x ^= (uint8_t)body[i];
    int n = snprintf(out, cap, "$%s*%02X", body, x);
    if (n < 0 || (size_t)n >= cap) {
        if (cap > 0) out[0] = '\0';
        return 0;
    }
    return (size_t)n;
}

/* ---- the session -------------------------------------------------------------- */

static void set_state(ntrip_t *s, ntrip_state_t st, uint64_t now)
{
    s->st.state = st;
    s->t_state_us = now;
}

static bool conn_open(const ntrip_t *s)
{
    return s->st.state == NTRIP_ST_CONNECTING || s->st.state == NTRIP_ST_HEADER || s->st.state == NTRIP_ST_STREAM;
}

static void set_msg(ntrip_t *s, ntrip_cat_t cat, const char *msg)
{
    s->st.last_cat = cat;
    snprintf(s->st.message, sizeof s->st.message, "%s", msg);
}

/* A failed attempt: close, then wait out the backoff, or give up for good
 * on a refused login or mount point. */
static void fail(ntrip_t *s, ntrip_cat_t cat, const char *msg, uint64_t now)
{
    if (conn_open(s)) s->io.close(s->io.ctx);
    set_msg(s, cat, msg);
    s->v1_retry = false;
    s->body_n = s->body_off = 0;
    if (cat == NTRIP_CAT_LOGIN || cat == NTRIP_CAT_MOUNT) {
        set_state(s, NTRIP_ST_GAVE_UP, now);
        return;
    }
    s->st.attempts++;
    size_t i = s->st.attempts < sizeof k_backoff_s ? s->st.attempts : sizeof k_backoff_s;
    s->st.retry_at_us = now + (uint64_t)k_backoff_s[i - 1] * 1000000u;
    set_state(s, NTRIP_ST_WAIT, now);
}

static void start_attempt(ntrip_t *s, uint64_t now)
{
    s->st.version = s->cfg.raw_tcp ? 0 : s->v1_retry ? 1 : s->version_ok ? s->version_ok : 2;
    s->st.connects++;
    s->st.first_line[0] = '\0';
    s->hdr_n = 0;
    s->body_n = s->body_off = 0;
    s->st.chunked = false;
    set_state(s, NTRIP_ST_CONNECTING, now);
    if (!s->io.connect(s->io.ctx, s->cfg.host, s->cfg.port)) {
        fail(s, NTRIP_CAT_NO_NETWORK, "cannot start a connection (no network?)", now);
    }
}

/* Off, waiting for a network, or an attempt now. */
static void restart(ntrip_t *s, uint64_t now)
{
    if (conn_open(s)) s->io.close(s->io.ctx);
    s->st.attempts = 0;
    s->v1_retry = false;
    if (!s->on || s->cfg.host[0] == '\0' || s->cfg.port == 0) {
        set_state(s, NTRIP_ST_OFF, now);
    } else if (!s->net_up) {
        set_state(s, NTRIP_ST_NO_NET, now);
    } else {
        start_attempt(s, now);
    }
}

void ntrip_init(ntrip_t *s, const ntrip_io_t *io)
{
    memset(s, 0, sizeof *s);
    s->io = *io;
}

void ntrip_configure(ntrip_t *s, const ntrip_cfg_t *cfg, bool on, uint64_t now)
{
    bool same = on == s->on && strcmp(cfg->host, s->cfg.host) == 0 && cfg->port == s->cfg.port &&
                strcmp(cfg->mount, s->cfg.mount) == 0 && strcmp(cfg->user, s->cfg.user) == 0 &&
                strcmp(cfg->pass, s->cfg.pass) == 0 && cfg->raw_tcp == s->cfg.raw_tcp;
    s->cfg.gga_s = cfg->gga_s; /* applies without a restart */
    s->cfg.agent = cfg->agent;
    if (same && s->st.state != NTRIP_ST_OFF) return;
    s->cfg = *cfg;
    s->on = on;
    s->version_ok = 0;
    s->st.last_cat = NTRIP_CAT_NONE;
    s->st.message[0] = '\0';
    restart(s, now);
}

void ntrip_set_net(ntrip_t *s, bool up, uint64_t now)
{
    if (up == s->net_up) return;
    s->net_up = up;
    if (!up) {
        if (s->st.state == NTRIP_ST_OFF || s->st.state == NTRIP_ST_GAVE_UP) return;
        if (conn_open(s)) s->io.close(s->io.ctx);
        set_state(s, NTRIP_ST_NO_NET, now);
    } else if (s->st.state == NTRIP_ST_NO_NET) {
        s->st.attempts = 0;
        start_attempt(s, now);
    }
}

static void send_gga(ntrip_t *s, uint64_t now)
{
    s->t_gga_us = now;
    if (s->io.gga == NULL) return;
    char g[NTRIP_GGA_MAX + 2];
    if (!s->io.gga(s->io.ctx, g, NTRIP_GGA_MAX)) return;
    size_t n = strlen(g);
    g[n++] = '\r';
    g[n++] = '\n';
    if (s->io.send(s->io.ctx, g, n)) s->st.gga_sent++;
}

static void enter_stream(ntrip_t *s, uint64_t now)
{
    set_state(s, NTRIP_ST_STREAM, now);
    s->st.streams++;
    s->st.frames = 0;
    s->st.bytes = 0;
    s->st.t_last_data_us = now;
    s->t_gga_us = now;
    /* NTRIP 1.0 has no request header for the position: right after the reply. */
    if (s->st.version == 1 && s->cfg.gga_s > 0) send_gga(s, now);
}

void ntrip_on_connected(ntrip_t *s, uint64_t now)
{
    if (s->st.state != NTRIP_ST_CONNECTING) return;
    if (s->cfg.raw_tcp) {
        enter_stream(s, now);
        return;
    }
    char g[NTRIP_GGA_MAX];
    const char *gga = NULL;
    if (s->st.version == 2 && s->cfg.gga_s > 0 && s->io.gga != NULL && s->io.gga(s->io.ctx, g, sizeof g)) gga = g;
    size_t n = ntrip_build_request(&s->cfg, s->st.version, gga, s->req, sizeof s->req);
    if (n == 0 || !s->io.send(s->io.ctx, s->req, n)) {
        fail(s, NTRIP_CAT_UNREACHABLE, "sending the request failed", now);
        return;
    }
    s->hdr_n = 0;
    s->t_hdr_us = now;
    set_state(s, NTRIP_ST_HEADER, now);
}

static size_t body_out(void *ctx, const uint8_t *d, size_t n)
{
    ntrip_t *s = ctx;
    return s->io.body(s->io.ctx, d, n);
}

/* Body bytes through the chunk decoder when the reply was chunked. */
static size_t deliver(ntrip_t *s, const uint8_t *d, size_t n, uint64_t now)
{
    if (n == 0) return 0;
    size_t k = s->st.chunked ? ntrip_chunk_feed(&s->chunk, d, n, body_out, s) : s->io.body(s->io.ctx, d, n);
    if (k > 0) {
        s->st.bytes += k;
        s->st.t_last_data_us = now;
    }
    return k;
}

/* The bytes that came behind the header; true when none are left. */
static bool drain_held(ntrip_t *s, uint64_t now)
{
    if (s->body_off < s->body_n) {
        s->body_off += (uint16_t)deliver(s, (const uint8_t *)s->hdr + s->body_off, s->body_n - s->body_off, now);
    }
    return s->body_off >= s->body_n;
}

static void stream_ended(ntrip_t *s, uint64_t now)
{
    if (s->st.frames > 0) fail(s, NTRIP_CAT_LOST, "the caster closed the connection", now);
    else fail(s, NTRIP_CAT_NO_CORR, "the caster closed the connection before sending corrections (mount point or account refused?)", now);
}

/* The header is hdr[0..hdr_len); the body starts at body_off. */
static void header_done(ntrip_t *s, size_t hdr_len, size_t body_off, uint64_t now)
{
    size_t fl = 0;
    while (fl < hdr_len && s->hdr[fl] != '\n' && s->hdr[fl] != '\r' && fl + 1 < sizeof s->st.first_line) {
        s->st.first_line[fl] = (char)((uint8_t)s->hdr[fl] >= 32 && (uint8_t)s->hdr[fl] < 127 ? s->hdr[fl] : '?');
        fl++;
    }
    s->st.first_line[fl] = '\0';
    ntrip_reply_t r = ntrip_classify(s->hdr, hdr_len, (const uint8_t *)s->hdr + body_off, s->hdr_n - body_off);
    if (r.cat == NTRIP_CAT_ACCEPTED) {
        s->st.chunked = r.chunked;
        ntrip_chunk_init(&s->chunk);
        s->body_off = (uint16_t)body_off;
        s->body_n = s->hdr_n;
        enter_stream(s, now);
        drain_held(s, now);
        return;
    }
    if (r.v2_not_understood && s->st.version == 2 && !s->v1_retry) {
        /* Once with NTRIP 1.0, at once. */
        s->io.close(s->io.ctx);
        s->v1_retry = true;
        start_attempt(s, now);
        return;
    }
    fail(s, r.cat, r.message, now);
}

size_t ntrip_rx(ntrip_t *s, const uint8_t *d, size_t n, uint64_t now)
{
    if (s->st.state == NTRIP_ST_HEADER) {
        size_t room = NTRIP_HDR_MAX - s->hdr_n;
        size_t k = n < room ? n : room;
        memcpy(s->hdr + s->hdr_n, d, k);
        s->hdr_n += (uint16_t)k;
        s->hdr[s->hdr_n] = '\0';
        if (k > 0) s->t_hdr_us = now;
        size_t hl, bo;
        if (ntrip_header_end((const uint8_t *)s->hdr, s->hdr_n, &hl, &bo)) {
            header_done(s, hl, bo, now);
            return k;
        }
        if (s->hdr_n >= NTRIP_HDR_MAX) {
            fail(s, NTRIP_CAT_NOT_UNDERSTOOD, "the caster sent an invalid reply (header too long)", now);
            return n;
        }
        return k;
    }
    if (s->st.state == NTRIP_ST_STREAM) {
        if (!drain_held(s, now)) return 0;
        return deliver(s, d, n, now);
    }
    return n; /* nothing is expected: dropped */
}

void ntrip_on_closed(ntrip_t *s, ntrip_net_err_t why, uint64_t now)
{
    char m[sizeof s->st.message];
    switch (s->st.state) {
    case NTRIP_ST_CONNECTING:
        switch (why) {
        case NTRIP_NET_DNS:     snprintf(m, sizeof m, "cannot find %s (check the name and the internet connection)", s->cfg.host); break;
        case NTRIP_NET_REFUSED: snprintf(m, sizeof m, "%s:%u refused the connection (is the caster on?)", s->cfg.host, (unsigned)s->cfg.port); break;
        case NTRIP_NET_TIMEOUT: snprintf(m, sizeof m, "no answer from %s:%u", s->cfg.host, (unsigned)s->cfg.port); break;
        default:                snprintf(m, sizeof m, "cannot connect to %s:%u", s->cfg.host, (unsigned)s->cfg.port); break;
        }
        fail(s, NTRIP_CAT_UNREACHABLE, m, now);
        break;
    case NTRIP_ST_HEADER:
        if (s->hdr_n == 0) {
            fail(s, NTRIP_CAT_UNREACHABLE, "the caster closed the connection without answering", now);
            break;
        }
        /* Closed before the header was complete: judge what there is. */
        header_done(s, s->hdr_n, s->hdr_n, now);
        if (s->st.state == NTRIP_ST_STREAM) stream_ended(s, now);
        else if (s->st.state == NTRIP_ST_CONNECTING) { /* the 1.0 retry started */ }
        break;
    case NTRIP_ST_STREAM:
        stream_ended(s, now);
        break;
    default:
        break;
    }
}

void ntrip_note_frame(ntrip_t *s)
{
    if (s->st.state != NTRIP_ST_STREAM) return;
    if (s->st.frames++ == 0) {
        /* Corrections flow: the next outage starts at the first backoff step,
         * and a reconnect starts with the version that worked. */
        s->st.attempts = 0;
        if (s->st.version != 0) s->version_ok = s->st.version;
        s->st.last_cat = NTRIP_CAT_NONE;
        s->st.message[0] = '\0';
    }
}

void ntrip_tick(ntrip_t *s, uint64_t now)
{
    switch (s->st.state) {
    case NTRIP_ST_CONNECTING:
        if (now - s->t_state_us >= (uint64_t)NTRIP_CONNECT_S * 1000000u) {
            char m[sizeof s->st.message];
            snprintf(m, sizeof m, "no answer from %s:%u", s->cfg.host, (unsigned)s->cfg.port);
            fail(s, NTRIP_CAT_UNREACHABLE, m, now);
        }
        break;
    case NTRIP_ST_HEADER:
        if (ntrip_icy_line_only((const uint8_t *)s->hdr, s->hdr_n) &&
            now - s->t_hdr_us >= (uint64_t)NTRIP_ICY_GRACE_MS * 1000u) {
            /* RTKLIB sends "ICY 200 OK" alone and waits for the next epoch. */
            header_done(s, s->hdr_n, s->hdr_n, now);
        } else if (now - s->t_state_us >= (uint64_t)NTRIP_HEADER_S * 1000000u) {
            fail(s, NTRIP_CAT_UNREACHABLE, "the caster did not answer the request", now);
        }
        break;
    case NTRIP_ST_STREAM:
        drain_held(s, now);
        if (!s->cfg.raw_tcp && s->cfg.gga_s > 0 && now - s->t_gga_us >= (uint64_t)s->cfg.gga_s * 1000000u) {
            send_gga(s, now);
        }
        if (now - s->st.t_last_data_us >= (uint64_t)NTRIP_NODATA_S * 1000000u) {
            if (s->st.frames > 0) {
                fail(s, NTRIP_CAT_LOST, "no corrections for 10 s", now);
            } else {
                fail(s, NTRIP_CAT_NO_CORR, s->st.bytes > 0
                     ? "connected, but no RTCM 3 in what arrives (another format on this mount point?)"
                     : "connected, but nothing is coming in (some casters need the position: GGA)", now);
            }
        }
        break;
    case NTRIP_ST_WAIT:
        if (now >= s->st.retry_at_us) {
            if (s->net_up) start_attempt(s, now);
            else set_state(s, NTRIP_ST_NO_NET, now);
        }
        break;
    default:
        break;
    }
}

const ntrip_status_t *ntrip_status(const ntrip_t *s) { return &s->st; }

const char *ntrip_state_name(ntrip_state_t st)
{
    switch (st) {
    case NTRIP_ST_OFF:        return "off";
    case NTRIP_ST_NO_NET:     return "no network";
    case NTRIP_ST_CONNECTING: return "connecting";
    case NTRIP_ST_HEADER:     return "reply";
    case NTRIP_ST_STREAM:     return "streaming";
    case NTRIP_ST_WAIT:       return "waiting";
    case NTRIP_ST_GAVE_UP:    return "gave up";
    default:                  return "?";
    }
}

const char *ntrip_cat_name(ntrip_cat_t c)
{
    switch (c) {
    case NTRIP_CAT_NONE:           return "none";
    case NTRIP_CAT_ACCEPTED:       return "accepted";
    case NTRIP_CAT_NO_NETWORK:     return "no_network";
    case NTRIP_CAT_UNREACHABLE:    return "unreachable";
    case NTRIP_CAT_LOGIN:          return "login";
    case NTRIP_CAT_MOUNT:          return "mount";
    case NTRIP_CAT_BUSY:           return "busy";
    case NTRIP_CAT_NO_CORR:        return "no_corrections";
    case NTRIP_CAT_LOST:           return "lost";
    case NTRIP_CAT_NOT_UNDERSTOOD: return "not_understood";
    default:                       return "?";
    }
}
