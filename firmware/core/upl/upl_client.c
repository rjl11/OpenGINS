#include "upl_client.h"

#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* Seconds to wait after losses in a row; the last repeats. */
static const uint8_t k_backoff_s[] = { 1, 2, 4, 8, 15, 60 };
#define S(x) ((uint64_t)(x) * 1000000u)
/* A hello entry and its two places in the reply are shorter than this. */
#define HELLO_ENTRY 112u

/* ---- small things --------------------------------------------------------- */

static void to_state(upl_t *u, upl_state_t st, uint64_t now)
{
    u->st = st;
    u->t_state = now;
}

static void session_forget(upl_t *u)
{
    u->session_open = false;
    u->greeted = false;
    u->rq = UPL_RQ_NONE;
    memset(u->skey, 0, sizeof u->skey);
}

static void hang_up(upl_t *u)
{
    if (u->st >= UPL_CONNECTING) u->io.close(u->io.ctx);
    session_forget(u);
}

/* The connection cannot be used any more; closed: the other side did it. */
static void lost(upl_t *u, const char *why, bool closed, uint64_t now)
{
    if (closed) session_forget(u);
    else hang_up(u);
    const size_t last = sizeof k_backoff_s - 1u;
    u->retry_us = now + S(k_backoff_s[u->fails < last ? u->fails : last]);
    u->fails++;
    u->losses++;
    u->error = why;
    to_state(u, UPL_WAIT, now);
}

/* A connection that did its work ended: a new one at once. */
static void renew(upl_t *u, bool closed, uint64_t now)
{
    if (closed) session_forget(u);
    else hang_up(u);
    u->retry_us = now;
    to_state(u, UPL_WAIT, now);
}

void upl_file_id(uint32_t vol, const upl_file_t *f, char out[UPL_ID_MAX])
{
    snprintf(out, UPL_ID_MAX, "%08" PRIx32 "/%08" PRIx32 "/%s%05" PRIu32 ".BIN", vol, f->nonce, f->sum ? "SUM" : "LOG", f->num);
}

static bool same_file(const upl_file_t *a, const upl_file_t *b)
{
    return a->num == b->num && a->nonce == b->nonce && a->sum == b->sum;
}

static upl_file_t *find(upl_t *u, const upl_file_t *f)
{
    for (uint32_t i = 0; i < u->n_files; i++) {
        if (same_file(&u->files[i], f)) return &u->files[i];
    }
    return NULL;
}

/* ---- what the platform says ----------------------------------------------- */

void upl_init(upl_t *u, const upl_io_t *io, const char *unit, const char *firmware, uint8_t *buf, uint32_t cap,
              upl_file_t *files, uint32_t files_cap)
{
    memset(u, 0, sizeof *u);
    u->io = *io;
    if (u->io.sha256 == NULL) u->io.sha256 = upl_sha256_soft;
    snprintf(u->unit, sizeof u->unit, "%s", unit);
    /* Into JSON as it is. */
    size_t k = 0;
    for (const char *p = firmware; *p != '\0' && k + 1u < sizeof u->firmware; p++) {
        if (*p >= ' ' && *p < 0x7f && *p != '"' && *p != '\\') u->firmware[k++] = *p;
    }
    u->buf = buf;
    u->cap = cap > UPL_CHUNK_MAX ? UPL_CHUNK_MAX : cap;
    u->files = files;
    u->files_cap = files_cap;
    u->error = "";
}

void upl_configure(upl_t *u, const upl_cfg_t *c, const char *settings, uint64_t now)
{
    const bool other = strcmp(c->host, u->cfg.host) != 0 || c->port != u->cfg.port ||
                       memcmp(c->key, u->cfg.key, sizeof c->key) != 0;
    const bool was = u->cfg.on;
    u->cfg = *c;
    snprintf(u->settings, sizeof u->settings, "%s", settings);
    if (other || !c->on) {
        hang_up(u);
        for (uint32_t i = 0; i < u->n_files; i++) {
            u->files[i].known = u->files[i].complete = u->files[i].want = false;
            u->files[i].bad = 0;
        }
        u->t_files = 0;
    }
    if (!c->on) {
        to_state(u, UPL_OFF, now);
        u->error = "";
    } else if (!was || other) {
        u->fails = 0;
        u->refused = false;
        u->error = "";
        u->retry_us = now;
        to_state(u, u->net_up ? UPL_WAIT : UPL_NO_NET, now);
    } else {
        u->greeted = false; /* the settings' hash */
    }
}

void upl_set_net(upl_t *u, bool up, uint64_t now)
{
    if (up == u->net_up) return;
    u->net_up = up;
    if (u->st == UPL_OFF) return;
    if (!up) {
        hang_up(u);
        to_state(u, UPL_NO_NET, now);
    } else {
        u->fails = 0;
        u->retry_us = now;
        to_state(u, UPL_WAIT, now);
    }
}

void upl_set_files(upl_t *u, uint32_t vol, const upl_file_t *f, uint32_t n)
{
    if (n > u->files_cap) n = u->files_cap;
    const bool same_card = u->have_files && vol == u->vol;
    /* In place, from the front: entry i may still be needed further on, so
     * what is known of the old ones moves with a swap. */
    for (uint32_t i = 0; i < n; i++) {
        upl_file_t e = { .num = f[i].num, .nonce = f[i].nonce, .length = f[i].length, .sum = f[i].sum, .closed = f[i].closed };
        if (same_card) {
            for (uint32_t k = i; k < u->n_files; k++) {
                if (!same_file(&u->files[k], &e)) continue;
                const upl_file_t old = u->files[k];
                u->files[k] = u->files[i];
                e.known = old.known;
                e.complete = old.complete;
                e.want = old.want;
                e.bad = old.bad;
                e.have = old.have;
                break;
            }
            if (i < u->n_files && !same_file(&u->files[i], &e) && u->n_files < u->files_cap) {
                u->files[u->n_files++] = u->files[i]; /* kept for a later i */
            }
        }
        u->files[i] = e;
    }
    u->n_files = n;
    u->vol = vol;
    u->have_files = true;
    u->greeted = false;
}

bool upl_grow(upl_t *u, uint32_t num, bool sum, uint32_t nonce, uint64_t length, bool closed)
{
    const upl_file_t k = { .num = num, .nonce = nonce, .sum = sum };
    upl_file_t *f = find(u, &k);
    if (f == NULL) return false;
    f->length = length;
    f->closed = closed;
    return true;
}

void upl_set_rate(upl_t *u, uint32_t rate) { u->cfg.rate = rate; }
void upl_pause(upl_t *u, bool on) { u->hold = on; }

/* ---- requests -------------------------------------------------------------- */

static bool put(char *out, size_t cap, uint32_t *n, const char *fmt, ...)
{
    va_list a;
    va_start(a, fmt);
    const int k = vsnprintf(out + *n, cap - *n, fmt, a);
    va_end(a);
    if (k < 0 || (size_t)k >= cap - *n) return false;
    *n += (uint32_t)k;
    return true;
}

/* The request over buf[0 .. body_n) goes out. */
static void start(upl_t *u, upl_rq_t rq, const char *method, const char *target, uint64_t now)
{
    uint8_t h[UPL_HASH];
    char body[UPL_HEX + 1u];
    const bool open = rq == UPL_RQ_SESSION;
    const char *session = open ? "" : u->session;
    const uint32_t count = open ? 0 : ++u->count;
    const upl_part_t p = { u->buf, u->body_n };
    u->io.sha256(&p, 1, h);
    upl_hex(h, sizeof h, body);
    upl_request_auth(u->io.sha256, open ? u->cfg.key : u->skey, method, target, u->unit, session, count, body, u->auth);
    u->hdr_n = 0;
    const bool ok =
        put(u->hdr, sizeof u->hdr, &u->hdr_n,
            "%s %s HTTP/1.1\r\nHost: %s:%u\r\nContent-Length: %" PRIu32 "\r\nX-Unit: %s\r\nX-Count: %" PRIu32 "\r\n",
            method, target, u->cfg.host, (unsigned)u->cfg.port, u->body_n, u->unit, count) &&
        (open || put(u->hdr, sizeof u->hdr, &u->hdr_n, "X-Session: %s\r\n", session)) &&
        put(u->hdr, sizeof u->hdr, &u->hdr_n, "X-Body-SHA256: %s\r\nX-Auth: %s\r\n\r\n", body, u->auth);
    u->rq = rq;
    u->sent = 0;
    u->requests++;
    u->t_progress = now;
    upl_http_start(&u->http, u->buf, u->cap);
    if (!ok) lost(u, "request too long", false, now); /* no host is that long */
    else to_state(u, UPL_SENDING, now);
}

static void ask_session(upl_t *u, uint64_t now)
{
    uint8_t r[16];
    u->io.random(u->io.ctx, r, sizeof r);
    upl_hex(r, sizeof r, u->nonce);
    u->body_n = (uint32_t)snprintf((char *)u->buf, u->cap, "{\"nonce\":\"%s\"}", u->nonce);
    start(u, UPL_RQ_SESSION, "POST", "/api/v1/session", now);
}

static void ask_hello(upl_t *u, uint64_t now)
{
    char id[UPL_ID_MAX];
    char *b = (char *)u->buf;
    uint32_t n = 0, left = (u->cap - 256u) / HELLO_ENTRY;
    put(b, u->cap, &n, "{\"firmware\":\"%s\",\"settings\":\"%s\",\"files\":[", u->firmware, u->settings);
    /* When not all fit: those the server has are left out, it asks for them
     * no more; then the oldest. */
    bool first = true;
    for (int done = 0; done < 2; done++) {
        for (uint32_t i = 0; i < u->n_files && left > 0; i++) {
            const upl_file_t *f = &u->files[i];
            if ((f->known && f->complete) != (done == 1)) continue;
            upl_file_id(u->vol, f, id);
            put(b, u->cap, &n, "%s{\"id\":\"%s\",\"length\":%" PRIu64 ",\"closed\":%s}", first ? "" : ",", id, f->length,
                f->closed ? "true" : "false");
            first = false;
            left--;
        }
    }
    put(b, u->cap, &n, "]}");
    u->body_n = n;
    u->greeted = true; /* unless the list changes meanwhile */
    start(u, UPL_RQ_HELLO, "POST", "/api/v1/hello", now);
}

static bool usable(const upl_file_t *f) { return f->known && !f->complete && f->bad < UPL_BAD_MAX && f->length > 0; }

/* Files to send as things are; the growing summary only when it is time. */
static bool wanted(const upl_t *u, const upl_file_t *f)
{
    if (!usable(f)) return false;
    if (!f->closed && (!f->sum || f->length <= f->have)) return false;
    return f->sum || f->want || u->cfg.all;
}

static const upl_file_t *pick(const upl_t *u, uint64_t now)
{
    const upl_file_t *best = NULL;
    int rank = 0; /* 3 summaries, 2 asked for, 1 the rest */
    for (uint32_t i = 0; i < u->n_files; i++) {
        const upl_file_t *f = &u->files[i];
        if (!wanted(u, f)) continue;
        if (!f->closed && f->have > 0 && now < u->t_tail && f->length - f->have < u->cap) continue;
        const int r = f->sum ? 3 : f->want ? 2 : 1;
        /* Newest summary first, else oldest log first: a full card deletes
         * the oldest. */
        if (best == NULL || r > rank || (r == rank && (r == 3 ? f->num > best->num : f->num < best->num))) {
            best = f;
            rank = r;
        }
    }
    return best;
}

/* The next chunk ends where the buffer's grid does, so that reads are whole
 * blocks again after an odd start. */
static void next_chunk(upl_t *u, const upl_file_t *f, uint64_t now)
{
    u->cur = *f;
    uint64_t n = u->cap - (uint32_t)(f->have % u->cap), left = f->length > f->have ? f->length - f->have : 0;
    if (n > left) n = left;
    u->body_n = (uint32_t)n;
    u->final = f->closed && f->have + n >= f->length;
    u->t_progress = now;
    to_state(u, UPL_READING, now);
}

static void refuse_file(upl_t *u, uint8_t points, const char *why)
{
    upl_file_t *f = find(u, &u->cur);
    if (f != NULL && f->bad < UPL_BAD_MAX) f->bad = (uint8_t)(f->bad + points);
    u->error = why;
}

static bool read_step(upl_t *u, uint64_t now)
{
    const int r = u->body_n == 0 ? 1 : u->io.read(u->io.ctx, u->vol, &u->cur, u->cur.have, u->buf, u->body_n);
    if (r == 0) {
        if (now - u->t_progress < S(UPL_REPLY_S)) return false;
    } else if (r > 0) {
        char id[UPL_ID_MAX], target[160], end[48] = "";
        upl_file_id(u->vol, &u->cur, id);
        if (u->final) snprintf(end, sizeof end, "&final=1&size=%" PRIu64, u->cur.length);
        snprintf(target, sizeof target, "/api/v1/file/%s?offset=%" PRIu64 "%s", id, u->cur.have, end);
        start(u, UPL_RQ_PUT, "PUT", target, now);
        return true;
    }
    refuse_file(u, UPL_BAD_REFUSED, "a file on the card cannot be read");
    to_state(u, UPL_READY, now);
    return true;
}

static bool ready_step(upl_t *u, uint64_t now)
{
    if (!u->session_open) {
        ask_session(u, now);
        return true;
    }
    if (!u->greeted || now >= u->t_hello + S(UPL_HELLO_S)) {
        u->t_hello = now;
        ask_hello(u, now);
        return true;
    }
    if (u->cfg.status_s > 0 && now >= u->t_status + S(u->cfg.status_s)) {
        u->t_status = now;
        const size_t n = u->io.status(u->io.ctx, (char *)u->buf, u->cap);
        if (n > 0) {
            u->body_n = (uint32_t)n;
            start(u, UPL_RQ_STATUS, "POST", "/api/v1/status", now);
            return true;
        }
    }
    if (u->hold || now < u->t_files || now < u->t_next_chunk) return false;
    const upl_file_t *f = pick(u, now);
    if (f == NULL) return false;
    next_chunk(u, f, now);
    return true;
}

static bool send_step(upl_t *u, uint64_t now)
{
    bool any = false;
    while (u->sent < u->hdr_n + u->body_n) {
        const bool h = u->sent < u->hdr_n;
        const void *p = h ? (const void *)&u->hdr[u->sent] : &u->buf[u->sent - u->hdr_n];
        const size_t n = h ? u->hdr_n - u->sent : u->body_n - (u->sent - u->hdr_n);
        const size_t k = u->io.send(u->io.ctx, p, n);
        if (k == 0) break;
        u->sent += (uint32_t)k;
        u->t_progress = now;
        any = true;
    }
    if (u->sent == u->hdr_n + u->body_n) to_state(u, UPL_REPLY, now);
    return any;
}

bool upl_tick(upl_t *u, uint64_t now)
{
    if (now >= u->t_rate + S(2)) {
        u->rate_now = (uint32_t)((u->bytes_sent - u->rate_mark) * 1000000u / (now - u->t_rate));
        u->rate_mark = u->bytes_sent;
        u->t_rate = now;
    }
    switch (u->st) {
    case UPL_OFF:
    case UPL_NO_NET:
        return false;
    case UPL_WAIT:
        if (now < u->retry_us) return false;
        to_state(u, UPL_CONNECTING, now);
        if (!u->io.connect(u->io.ctx, u->cfg.host, u->cfg.port)) lost(u, "cannot connect", false, now);
        return true;
    case UPL_CONNECTING:
        if (now - u->t_state >= S(UPL_CONNECT_S)) lost(u, "no answer to the connection", false, now);
        return false;
    case UPL_READY:
        return ready_step(u, now);
    case UPL_READING:
        return read_step(u, now);
    case UPL_SENDING:
        if (send_step(u, now)) return true;
        break;
    case UPL_REPLY:
        break;
    }
    if (now - u->t_progress >= S(UPL_REPLY_S)) lost(u, "no reply", false, now);
    return false;
}

void upl_on_connected(upl_t *u, uint64_t now)
{
    if (u->st == UPL_CONNECTING) to_state(u, UPL_READY, now);
}

void upl_on_closed(upl_t *u, const char *why, uint64_t now)
{
    if (u->st < UPL_CONNECTING) return;
    if ((u->st == UPL_READY || u->st == UPL_READING) && u->fails == 0 && u->session_open) renew(u, true, now);
    else lost(u, why, true, now);
}

/* ---- replies ---------------------------------------------------------------- */

static bool parse_hex32(const char *s, size_t n, uint32_t *out)
{
    uint32_t v = 0;
    for (size_t i = 0; i < n; i++) {
        const char c = s[i];
        if (c >= '0' && c <= '9') v = v << 4 | (uint32_t)(c - '0');
        else if (c >= 'a' && c <= 'f') v = v << 4 | (uint32_t)(c - 'a' + 10);
        else return false;
    }
    *out = v;
    return true;
}

/* The listed file with this id, or NULL. *hint: where to look first; the
 * server answers in our order. */
static upl_file_t *by_id(upl_t *u, upl_js_t v, uint32_t *hint)
{
    char s[UPL_ID_MAX], mine[UPL_ID_MAX];
    upl_file_t k = { 0 };
    uint32_t vol;
    if (!upl_js_str(v, s, sizeof s) || strlen(s) != 30u) return NULL;
    if (!parse_hex32(s, 8, &vol) || vol != u->vol || !parse_hex32(s + 9, 8, &k.nonce)) return NULL;
    k.sum = s[18] == 'S';
    for (int i = 21; i < 26; i++) {
        if (s[i] < '0' || s[i] > '9') return NULL;
        k.num = k.num * 10u + (uint32_t)(s[i] - '0');
    }
    upl_file_id(vol, &k, mine);
    if (strcmp(mine, s) != 0) return NULL;
    for (uint32_t i = 0; i < u->n_files; i++) {
        const uint32_t at = (*hint + i) % u->n_files;
        if (same_file(&u->files[at], &k)) {
            *hint = at + 1u;
            return &u->files[at];
        }
    }
    return NULL;
}

static bool got_session(upl_t *u, upl_js_t doc)
{
    upl_js_t v;
    char nonce[33];
    if (!upl_js_get(doc, "session", &v) || !upl_js_str(v, u->session, sizeof u->session) || strlen(u->session) != 32u) return false;
    if (!upl_js_get(doc, "nonce", &v) || !upl_js_str(v, nonce, sizeof nonce)) return false;
    upl_session_key(u->io.sha256, u->cfg.key, u->nonce, nonce, u->skey);
    u->count = 0;
    u->session_open = true;
    u->refused = false;
    return true;
}

static bool got_hello(upl_t *u, upl_js_t doc)
{
    upl_js_t list, e, v;
    uint32_t hint = 0;
    uint64_t n;
    if (!upl_js_get(doc, "files", &list)) return false;
    while (upl_js_each(&list, &e)) {
        upl_file_t *f = upl_js_get(e, "id", &v) ? by_id(u, v, &hint) : NULL;
        if (f == NULL || !upl_js_get(e, "length", &v) || !upl_js_u64(v, &n)) continue;
        f->have = n;
        f->known = true;
        f->complete = upl_js_get(e, "complete", &v) && upl_js_true(v);
    }
    for (uint32_t i = 0; i < u->n_files; i++) u->files[i].want = false;
    if (upl_js_get(doc, "want", &list)) {
        while (upl_js_each(&list, &e)) {
            upl_file_t *f = by_id(u, e, &hint);
            if (f != NULL) f->want = true;
        }
    }
    return true;
}

static bool got_chunk(upl_t *u, unsigned status, upl_js_t doc, uint64_t now)
{
    upl_js_t v;
    uint64_t len = 0;
    const bool has_len = upl_js_get(doc, "length", &v) && upl_js_u64(v, &len);
    const bool complete = upl_js_get(doc, "complete", &v) && upl_js_true(v);
    upl_file_t *f = find(u, &u->cur); /* NULL: gone from the card meanwhile */
    switch (status) {
    case 200:
        if (!has_len) return false;
        u->bytes_sent += u->body_n;
        if (u->cfg.rate > 0) u->t_next_chunk = now + (uint64_t)u->body_n * 1000000u / u->cfg.rate;
        if (complete) u->files_done++;
        if (f == NULL) return true;
        f->bad = 0;
        f->have = len;
        f->complete = complete;
        if (!f->closed && len >= f->length) u->t_tail = now + S(UPL_TAIL_S); /* caught up: the next part later */
        return true;
    case 409: /* it has another length: go on from there */
        if (!has_len) return false;
        if (f == NULL) return true;
        if (len == u->cur.have && !complete) refuse_file(u, UPL_BAD_REFUSED, "the server refuses a file");
        f->have = len;
        f->complete = complete;
        return true;
    case 422: /* not this file, or the whole is wrong: from the start */
        refuse_file(u, UPL_BAD_REFUSED, "the server found a file wrong");
        if (f != NULL) f->have = has_len ? len : 0;
        return true;
    case 507:
        u->error = "the server's disk is full";
        u->t_files = now + S(UPL_FULL_S);
        if (f != NULL && has_len) f->have = len;
        return true;
    case 400: /* most likely spoiled on the way */
        refuse_file(u, UPL_BAD_SPOILED, "the server did not understand a chunk");
        return true;
    default:
        refuse_file(u, UPL_BAD_REFUSED, "the server refuses a file");
        return true;
    }
}

static void reply_done(upl_t *u, uint64_t now)
{
    const upl_http_t *h = &u->http;
    const upl_rq_t rq = u->rq;
    uint8_t d[UPL_HASH];
    char body[UPL_HEX + 1u];
    upl_js_t doc;
    const upl_part_t p = { h->body, h->len };
    u->io.sha256(&p, 1, d);
    upl_hex(d, sizeof d, body);
    if (h->body_hash[0] == '\0' || !upl_same(body, h->body_hash, UPL_HEX) ||
        !upl_reply_ok(u->io.sha256, rq == UPL_RQ_SESSION ? u->cfg.key : u->skey, u->auth, h->status, body, h->auth)) {
        u->refused = rq == UPL_RQ_SESSION && h->status == 401;
        lost(u, u->refused ? "the server does not know this unit id and key"
                : h->status == 401 ? "the session ended"
                : h->status == 503 ? "the server is not ready" : "a reply that is not the server's", false, now);
        return;
    }
    if (h->status == 429) {
        u->t_next_chunk = now + S(1);
        if (rq == UPL_RQ_HELLO) u->greeted = false;
        if (rq == UPL_RQ_SESSION) {
            lost(u, "too many requests", false, now);
            return;
        }
    } else {
        bool ok = upl_js_parse((const char *)h->body, h->len, &doc);
        if (ok && rq == UPL_RQ_SESSION) ok = h->status == 200 && got_session(u, doc);
        else if (ok && rq == UPL_RQ_HELLO) ok = h->status == 200 && got_hello(u, doc);
        else if (ok && rq == UPL_RQ_PUT) ok = got_chunk(u, h->status, doc, now);
        if (!ok) {
            lost(u, "a reply not understood", false, now);
            return;
        }
        if (rq == UPL_RQ_STATUS && h->status != 200) u->error = "the server refuses the status";
    }
    u->rq = UPL_RQ_NONE;
    if (rq != UPL_RQ_SESSION) u->fails = 0;
    if (h->close) renew(u, false, now);
    else to_state(u, UPL_READY, now);
}

void upl_rx(upl_t *u, const uint8_t *p, size_t n, uint64_t now)
{
    if (n == 0 || u->st < UPL_CONNECTING) return;
    if (u->st != UPL_REPLY) {
        /* Bytes nobody asked for, or an answer before the request was out:
         * its body is still in the buffer the reply would go to. */
        lost(u, "the server broke a request off", false, now);
        return;
    }
    u->t_progress = now;
    const size_t k = upl_http_rx(&u->http, p, n);
    if (u->http.st == UPL_HTTP_BAD) {
        lost(u, "a reply that is not the server's", false, now);
    } else if (u->http.st == UPL_HTTP_DONE) {
        if (k < n) lost(u, "a reply that is not the server's", false, now);
        else reply_done(u, now);
    }
}

/* ---- status ------------------------------------------------------------------ */

void upl_status(const upl_t *u, upl_status_t *o)
{
    memset(o, 0, sizeof *o);
    for (uint32_t i = 0; i < u->n_files; i++) {
        const upl_file_t *f = &u->files[i];
        if (!wanted(u, f)) continue;
        /* The growing summary's next minute is not waited for. */
        if (!f->closed && f->have > 0 && f->length - f->have < u->cap) continue;
        o->files_left++;
        if (f->length > f->have) o->bytes_left += f->length - f->have;
    }
    o->connected = u->session_open;
    o->sending = u->st == UPL_READING || (u->rq == UPL_RQ_PUT && u->st >= UPL_SENDING);
    if (o->sending) {
        o->sum = u->cur.sum;
        o->num = u->cur.num;
        o->at = u->cur.have;
        o->length = u->cur.length;
    }
    o->error = u->error;
    o->rate_now = u->rate_now;
    o->bytes_sent = u->bytes_sent;
    o->files_done = u->files_done;
    o->losses = u->losses;
    o->state = u->st == UPL_OFF ? "off"
             : u->st == UPL_NO_NET ? "no network"
             : u->refused ? "key or unit id refused"
             : u->st == UPL_WAIT || (!u->session_open && u->fails > 0) ? "server not reachable"
             : !u->session_open ? "connecting"
             : u->files_cap > 0 && !u->have_files ? "no card"
             : o->files_left > 0 ? "sending" : "up to date";
}
