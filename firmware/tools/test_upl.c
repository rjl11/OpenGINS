/*
 * Host test for core/upl/ (the log upload's client) with a small log server
 * in the test: known answers from the server's own auth.py, the HTTP and JSON
 * readers on bad input, and uploads over a line that loses, cuts, spoils and
 * forges. The simulated clock makes every waiting time short.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "upl_client.h"

static int s_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); if (++s_fail > 20) exit(1); } } while (0)

/* ---- known answers --------------------------------------------------------- */

static void test_auth(void)
{
    uint8_t k[32], h[32];
    char a[65], s[65];
    static uint8_t b[256 * 300];
    for (int i = 0; i < 32; i++) k[i] = (uint8_t)i;
    for (size_t i = 0; i < sizeof b; i++) b[i] = (uint8_t)i;
    upl_sha256_soft(&(upl_part_t){ "abc", 3 }, 1, h);
    upl_hex(h, 32, s);
    CHECK(strcmp(s, "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad") == 0);
    upl_request_auth(upl_sha256_soft, k, "PUT", "/api/v1/file/1234abcd/5eed0001/LOG00012.BIN?offset=65536", "00001122aabbccdd",
                     "0123456789abcdef0123456789abcdef", 7, s, a);
    CHECK(strcmp(a, "a0e497525152b06edfd5c2d0c69dbf127e426b45062cf05b47b1c2c215cd8db4") == 0);
    upl_sha256_soft(NULL, 0, h);
    upl_hex(h, 32, s);
    static const char k_reply[] = "48aec57ce29046c4540a16372877450bedec411bcc7b9870a932c9373f686e53";
    CHECK(upl_reply_ok(upl_sha256_soft, k, a, 409, s, k_reply));
    CHECK(!upl_reply_ok(upl_sha256_soft, k, a, 200, s, k_reply));
    CHECK(!upl_reply_ok(upl_sha256_soft, k, a, 409, s, ""));
    upl_session_key(upl_sha256_soft, k, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb", h);
    upl_hex(h, 32, s);
    CHECK(strcmp(s, "9ad262e3c658c2a8616d28b4e70d3acacd40fbb622a714d8d8ab6ebaa6c455b0") == 0);
    for (size_t cut = 0; cut < 130; cut++) { /* the same in two parts */
        const upl_part_t p[2] = { { b, cut }, { b + cut, sizeof b - cut } };
        upl_sha256_soft(p, 2, h);
        upl_hex(h, 32, s);
        CHECK(strcmp(s, "f8b0585eb91f58c007a5634362c9f90d8543822c113f702523bc7b73408a9392") == 0);
    }
}

/* ---- replies and JSON ------------------------------------------------------- */

static upl_http_st_t http(const char *t, unsigned step, upl_http_t *h, uint8_t *body, uint32_t cap)
{
    upl_http_start(h, body, cap);
    for (size_t i = 0, n = strlen(t); i < n; i += step) {
        upl_http_rx(h, (const uint8_t *)t + i, n - i < step ? n - i : step);
    }
    return h->st;
}

static void test_http(void)
{
    upl_http_t h;
    uint8_t b[16];
    static const char k_ok[] = "HTTP/1.1 200 OK\r\nServer: x\r\ncontent-LENGTH: 5\r\nConnection: close\r\nX-Auth: short\r\n\r\nhello";
    for (unsigned step = 1; step < 90; step++) {
        CHECK(http(k_ok, step, &h, b, sizeof b) == UPL_HTTP_DONE);
        CHECK(h.status == 200 && h.len == 5 && memcmp(b, "hello", 5) == 0 && h.close && h.auth[0] == '\0');
    }
    CHECK(http("HTTP/1.1 100 Continue\r\n\r\nHTTP/1.1 409 Conflict\r\nContent-Length: 0\r\n\r\n", 7, &h, b, sizeof b) == UPL_HTTP_DONE && h.status == 409);
    static const char *const k_bad[] = {
        "HTTP/1.1 200 OK\r\n\r\n", "HTTP/1.1 200 OK\r\nContent-Length: 17\r\n\r\n", "HTTP/1.1 200 OK\r\nContent-Length: -1\r\n\r\n",
        "HTTP/1.1 200 OK\r\nContent-Length: 5\r\nContent-Length: 6\r\n\r\n", "HTTP/1.1 20\r\n", "HTTP/1.", "SSH-2.0-x\r\n", "\r\n",
        "HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\nContent-Length: 1\r\n\r\n", "HTTP/1.1 999 X\r\n", "HTTP/1.1 200 OK\r\nContent-Length: 99999999999999999999\r\n\r\n",
    };
    for (size_t i = 0; i < sizeof k_bad / sizeof k_bad[0]; i++) CHECK(http(k_bad[i], 3, &h, b, sizeof b) != UPL_HTTP_DONE);
    /* endless header */
    upl_http_start(&h, b, sizeof b);
    for (int i = 0; i < 1000; i++) upl_http_rx(&h, (const uint8_t *)"X: yyyyyyyyyyyyyy\r\n", 19);
    CHECK(h.st == UPL_HTTP_BAD);
}

static void test_json(void)
{
    upl_js_t d, v, e;
    uint64_t n;
    char s[8];
    static const char t[] = " {\"a\" : [ {\"x\":\"}]\\\"\"} , 12, \"hi\"], \"b\":{\"a\":5}, \"n\":18446744073709551615 , \"c\":true,\"e\":[]} ";
    CHECK(upl_js_parse(t, sizeof t - 1, &d));
    CHECK(upl_js_get(d, "a", &v) && upl_js_each(&v, &e) && *e.p == '{');
    CHECK(upl_js_each(&v, &e) && upl_js_u64(e, &n) && n == 12);
    CHECK(upl_js_each(&v, &e) && upl_js_str(e, s, sizeof s) && strcmp(s, "hi") == 0 && !upl_js_str(e, s, 2));
    CHECK(!upl_js_each(&v, &e));
    CHECK(upl_js_get(d, "b", &v) && upl_js_get(v, "a", &e) && upl_js_u64(e, &n) && n == 5);
    CHECK(upl_js_get(d, "c", &v) && upl_js_true(v) && !upl_js_get(d, "x", &v));
    CHECK(upl_js_get(d, "n", &v) && !upl_js_u64(v, &n));
    CHECK(upl_js_get(d, "e", &v) && !upl_js_each(&v, &e));
    /* Cut anywhere or with any byte changed: no reading outside (the
     * sanitizers and the exact allocation would tell). */
    for (size_t k = 0; k < 40000; k++) {
        const size_t len = k < sizeof t - 1 ? k : sizeof t - 1;
        char *c = malloc(len ? len : 1);
        memcpy(c, t, len);
        if (k >= sizeof t) c[rand() % len] = (char)"{}[]\",:\\ 1x"[rand() % 11];
        if (upl_js_parse(c, len, &d)) {
            if (upl_js_get(d, "a", &v)) while (upl_js_each(&v, &e)) upl_js_get(e, "x", &(upl_js_t){ 0 });
            upl_js_get(d, "zz", &v);
        }
        free(c);
    }
}

/* ---- a server ---------------------------------------------------------------- */

#define NF 12
typedef struct {
    upl_file_t card;
    uint8_t *data;      /* on the card */
    uint8_t *got;       /* on the server */
    uint64_t len;
    bool complete, want;
} item_t;
static item_t s_it[NF];
static int s_nf;
static uint32_t s_vol = 0x1234abcd;
static uint8_t s_key[32], s_skey[32];
static uint64_t s_now;
static upl_t s_u;
static upl_file_t s_tab[NF];
static uint8_t s_buf[4096];

static bool s_open;             /* the connection */
static bool s_connect_pending;
static uint8_t s_in[8192];      /* the request as it came */
static size_t s_in_n;
static uint8_t s_out[8192];     /* the reply on its way */
static size_t s_out_n;
static uint32_t s_last_count, s_sessions, s_hellos, s_statuses, s_puts;
static bool s_have_session;
static int s_force;             /* answer PUTs with this status, once */
static bool s_down;
static double s_share;          /* of the exchanges that go wrong */
static uint32_t s_forged_seen;

static double rnd(void) { return rand() / (RAND_MAX + 1.0); }

static void reply(const uint8_t key[32], const char *auth, unsigned status, const char *body, bool close)
{
    uint8_t h[32], m[32];
    char hash[65], st[8], ra[65];
    upl_sha256_soft(&(upl_part_t){ body, strlen(body) }, 1, h);
    upl_hex(h, 32, hash);
    snprintf(st, sizeof st, "%u", status);
    const char *const l[] = { "OG1-REP", auth, st, hash };
    upl_mac(upl_sha256_soft, key, l, 4, m);
    upl_hex(m, 32, ra);
    s_out_n = (size_t)snprintf((char *)s_out, sizeof s_out, "HTTP/1.1 %u X\r\nContent-Length: %zu\r\n%sX-Body-Sha256: %s\r\nX-Auth: %s\r\n\r\n%s",
                               status, strlen(body), close ? "Connection: close\r\n" : "", hash, ra, body);
}
static const char *hdr(const char *name)
{
    static char v[5][200];
    static int k;
    char *o = v[k = (k + 1) % 5], pat[40];
    snprintf(pat, sizeof pat, "\r\n%s: ", name);
    const char *p = strstr((char *)s_in, pat);
    o[0] = '\0';
    if (p) sscanf(p + strlen(pat), "%199[^\r]", o);
    return o;
}

static item_t *item(const char *id)
{
    char mine[UPL_ID_MAX];
    for (int i = 0; i < s_nf; i++) {
        upl_file_id(s_vol, &s_it[i].card, mine);
        if (strncmp(id, mine, 30) == 0) return &s_it[i];
    }
    return NULL;
}

static void serve(void)
{
    char method[8], target[200], a[65], hash[65], b[8192];
    s_in[s_in_n] = 0;
    const char *end = strstr((char *)s_in, "\r\n\r\n");
    if (!end) return;
    const size_t head = (size_t)(end + 4 - (char *)s_in), n = (size_t)atoi(hdr("Content-Length"));
    if (s_in_n < head + n) return;
    CHECK(s_in_n == head + n); /* one request at a time */
    const uint8_t *body = s_in + head;
    sscanf((char *)s_in, "%7s %199s", method, target);
    const bool ses = strcmp(target, "/api/v1/session") == 0;
    const uint32_t count = (uint32_t)atoi(hdr("X-Count"));
    const uint8_t *key = ses ? s_key : s_skey;
    CHECK(strcmp(hdr("Host"), "logs.lan:8080") == 0);
    upl_request_auth(upl_sha256_soft, key, method, target, "00001122aabbccdd", hdr("X-Session"), count, hdr("X-Body-SHA256"), a);
    if (strcmp(a, hdr("X-Auth")) != 0 || (!ses && (!s_have_session || count <= s_last_count))) {
        s_out_n = (size_t)sprintf((char *)s_out, "HTTP/1.1 401 Unauthorized\r\nContent-Length: 0\r\n\r\n");
        s_in_n = 0;
        return;
    }
    uint8_t h[32];
    upl_sha256_soft(&(upl_part_t){ body, n }, 1, h);
    upl_hex(h, 32, hash);
    if (!ses) s_last_count = count;
    if (strcmp(hash, hdr("X-Body-SHA256")) != 0) {
        reply(key, a, 400, "{\"error\":\"body does not match its hash\"}", false);
    } else if (ses) {
        char nonce[33];
        CHECK(sscanf((const char *)body, "{\"nonce\":\"%32[0-9a-f]\"}", nonce) == 1);
        reply(s_key, a, 200, "{\"session\":\"0123456789abcdef0123456789abcdef\",\"nonce\":\"bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb\"}", false);
        upl_session_key(upl_sha256_soft, s_key, nonce, "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb", s_skey);
        s_have_session = true;
        s_last_count = 0;
        s_sessions++;
    } else if (strcmp(target, "/api/v1/hello") == 0) {
        size_t k = (size_t)sprintf(b, "{\"files\":[");
        upl_js_t d, l, e, v;
        char id[UPL_ID_MAX];
        s_hellos++;
        CHECK(upl_js_parse((const char *)body, n, &d) && upl_js_get(d, "files", &l));
        for (int first = 1; upl_js_each(&l, &e); first = 0) {
            CHECK(upl_js_get(e, "id", &v) && upl_js_str(v, id, sizeof id));
            const item_t *it = item(id);
            CHECK(it != NULL);
            if (it) k += (size_t)sprintf(b + k, "%s{\"id\":\"%s\",\"length\":%llu,\"complete\":%s}", first ? "" : ",", id, (unsigned long long)it->len, it->complete ? "true" : "false");
        }
        k += (size_t)sprintf(b + k, "],\"want\":[");
        for (int i = 0, first = 1; i < s_nf; i++) {
            if (!s_it[i].want || s_it[i].complete) continue;
            upl_file_id(s_vol, &s_it[i].card, id);
            k += (size_t)sprintf(b + k, "%s\"%s\"", first ? "" : ",", id);
            first = 0;
        }
        sprintf(b + k, "],\"cmd\":null}");
        reply(key, a, 200, b, false);
    } else if (strcmp(target, "/api/v1/status") == 0) {
        s_statuses++;
        CHECK(n == 7 && memcmp(body, "{\"a\":1}", 7) == 0);
        reply(key, a, 200, "{\"cmd\":null}", s_statuses % 5 == 0); /* closes now and then */
    } else {
        unsigned long long off = 0, size = 0;
        CHECK(strcmp(method, "PUT") == 0 && strncmp(target, "/api/v1/file/", 13) == 0);
        item_t *it = item(target + 13);
        const bool final = sscanf(strchr(target, '?'), "?offset=%llu&final=1&size=%llu", &off, &size) == 2;
        s_puts++;
        CHECK(it != NULL);
        if (!it) return;
        if (s_force) {
            sprintf(b, "{\"error\":\"x\",\"length\":%llu}", s_force == 422 ? 0ull : (unsigned long long)it->len);
            if (s_force == 422) it->len = 0;
            reply(key, a, (unsigned)s_force, b, false);
            s_force = 0;
        } else if (it->complete || off != it->len) {
            sprintf(b, "{\"length\":%llu,\"complete\":%s,\"sha256\":null}", (unsigned long long)it->len, it->complete ? "true" : "false");
            reply(key, a, 409, b, false);
        } else {
            CHECK(n == 0 ? final : off + n <= it->card.length);
            memcpy(it->got + off, body, n);
            it->len += n;
            if (final && it->len != size) {
                it->len = 0;
                reply(key, a, 422, "{\"error\":\"size\",\"length\":0}", false);
            } else {
                it->complete = final;
                sprintf(b, "{\"length\":%llu,\"complete\":%s}", (unsigned long long)it->len, final ? "true" : "false");
                reply(key, a, 200, b, false);
            }
        }
    }
    s_in_n = 0;
}

/* ---- the platform --------------------------------------------------------------- */

static bool io_connect(void *c, const char *host, uint16_t port)
{
    (void)c;
    CHECK(!s_open && !s_connect_pending && strcmp(host, "logs.lan") == 0 && port == 8080);
    s_connect_pending = true;
    return true;
}
static size_t io_send(void *c, const void *p, size_t n)
{
    (void)c;
    CHECK(s_open);
    if (n > 700) n = 1 + (size_t)rand() % 700;
    if (rnd() < 0.2) return 0;
    CHECK(s_in_n + n < sizeof s_in);
    memcpy(s_in + s_in_n, p, n);
    s_in_n += n;
    return n;
}
static void io_close(void *c)
{
    (void)c;
    s_open = s_connect_pending = false;
    s_in_n = s_out_n = 0;
}
static bool s_card_bad;
static int io_read(void *c, uint32_t vol, const upl_file_t *f, uint64_t off, uint8_t *buf, uint32_t n)
{
    (void)c;
    CHECK(vol == s_vol);
    if (rnd() < 0.3) return 0;
    if (s_card_bad) return -1;
    for (int i = 0; i < s_nf; i++) {
        if (s_it[i].card.num == f->num && s_it[i].card.sum == f->sum) {
            CHECK(off + n <= s_it[i].card.length);
            memcpy(buf, s_it[i].data + off, n);
            return 1;
        }
    }
    return -1;
}
static size_t io_status(void *c, char *out, size_t cap) { (void)c; return (size_t)snprintf(out, cap, "{\"a\":1}"); }
static void io_random(void *c, uint8_t *o, size_t n) { (void)c; while (n--) *o++ = (uint8_t)rand(); }

static void step(void)
{
    s_now += 1000;
    if (s_connect_pending && rnd() < 0.3) {
        s_connect_pending = false;
        if (s_down) {
            upl_on_closed(&s_u, "refused", s_now);
        } else {
            s_open = true;
            upl_on_connected(&s_u, s_now);
        }
    }
    upl_tick(&s_u, s_now);
    if (!s_open) return;
    if (s_down) {
        io_close(NULL);
        upl_on_closed(&s_u, "gone", s_now);
        return;
    }
    if (s_in_n > 0 && s_out_n == 0) {
        const size_t before = s_in_n;
        if (rnd() < s_share / 20) { /* cut somewhere in the request */
            io_close(NULL);
            upl_on_closed(&s_u, "cut", s_now);
            return;
        }
        if (s_u.st == UPL_REPLY && rnd() < s_share) s_in[rand() % before] ^= 1; /* spoiled */
        if (s_u.st == UPL_REPLY && memchr(s_in, 0, before - s_u.body_n) == NULL) {
            /* a spoiled header may confuse this test's server: only the length matters */
            const char *l = strstr((char *)s_in, "\r\nContent-Length: ");
            if (l && atoi(l + 18) == (int)s_u.body_n && strstr((char *)s_in, "\r\nHost: logs.lan:8080\r\n") && strncmp(strchr((char *)s_in, ' '), " /api/v1/", 9) == 0) serve();
            else s_in_n = 0;
        }
        if (s_out_n > 0 && rnd() < s_share) {
            switch (rand() % 3) {
            case 0: /* the reply is lost, the server has acted */
                io_close(NULL);
                upl_on_closed(&s_u, "lost", s_now);
                return;
            case 1: s_out[rand() % s_out_n] ^= 1; break;
            default: /* forged: everything is there, says somebody */
                s_forged_seen++;
                s_out_n = (size_t)sprintf((char *)s_out, "HTTP/1.1 200 OK\r\nContent-Length: 32\r\nX-Body-SHA256: "
                    "0000000000000000000000000000000000000000000000000000000000000000\r\nX-Auth: "
                    "0000000000000000000000000000000000000000000000000000000000000000\r\n\r\n{\"length\":999999,\"complete\":true}");
            }
        }
    }
    if (s_out_n > 0) {
        size_t n = 1 + (size_t)rand() % 300;
        uint8_t t[300];
        if (n > s_out_n) n = s_out_n;
        memcpy(t, s_out, n);
        memmove(s_out, s_out + n, s_out_n - n);
        s_out_n -= n;
        upl_rx(&s_u, t, n, s_now);
    }
}
static void run(double s) { for (const uint64_t e = s_now + (uint64_t)(s * 1e6); s_now < e;) step(); }

static void add(uint32_t num, bool sum, uint64_t len, bool closed)
{
    item_t *i = &s_it[s_nf++];
    *i = (item_t){ .card = { .num = num, .nonce = (uint32_t)rand(), .length = len, .sum = sum, .closed = closed } };
    i->data = malloc(100000);
    i->got = calloc(1, 100000);
    for (int k = 0; k < 100000; k++) i->data[k] = (uint8_t)rand();
}
static void tell(void)
{
    upl_file_t f[NF];
    for (int i = 0; i < s_nf; i++) f[i] = s_it[i].card;
    upl_set_files(&s_u, s_vol, f, (uint32_t)s_nf);
}
static bool whole(int i) { return s_it[i].complete && s_it[i].len == s_it[i].card.length && memcmp(s_it[i].data, s_it[i].got, s_it[i].len) == 0; }
static upl_cfg_t s_cfg = { .on = true, .host = "logs.lan", .port = 8080, .status_s = 10 };
static void begin(void)
{
    static const upl_io_t io = { NULL, io_connect, io_send, io_close, io_read, io_status, io_random, NULL };
    io_close(NULL);
    for (int i = 0; i < s_nf; i++) {
        free(s_it[i].data);
        free(s_it[i].got);
    }
    s_nf = 0;
    s_have_session = false;
    s_share = 0;
    s_sessions = s_hellos = s_statuses = s_puts = 0;
    memset(s_key, 0x55, sizeof s_key);
    memcpy(s_cfg.key, s_key, sizeof s_key);
    upl_init(&s_u, &io, "00001122aabbccdd", "v1 \"x\\", s_buf, sizeof s_buf, s_tab, NF);
}

static void test_upload(void)
{
    upl_status_t st;
    begin();
    add(3, false, 30000, true);
    add(3, true, 5120, false); /* being written */
    add(2, true, 4096, true);
    add(2, false, 12288, true);
    add(1, true, 512, true);
    add(1, false, 8192, true);
    s_cfg.all = false;
    tell();
    upl_configure(&s_u, &s_cfg, "00", s_now);
    run(5);
    upl_status(&s_u, &st);
    CHECK(strcmp(st.state, "no network") == 0 && s_sessions == 0);
    upl_set_net(&s_u, true, s_now);
    run(20);
    /* Summaries whole, the growing one as far as it is; no logs. */
    CHECK(whole(2) && whole(4) && s_it[1].len == 5120 && !s_it[1].complete);
    CHECK(s_it[0].len == 0 && s_it[3].len == 0 && s_it[5].len == 0);
    upl_status(&s_u, &st);
    CHECK(strcmp(st.state, "up to date") == 0 && st.connected && st.files_left == 0 && s_sessions == 1);
    CHECK(s_statuses >= 2);
    /* The server asks for a log: sent after the next hello. */
    s_it[3].want = true;
    run(70);
    CHECK(whole(3) && s_it[0].len == 0);
    /* The summary grows, and is closed with nothing new. */
    s_it[1].card.length = 6656;
    CHECK(upl_grow(&s_u, 3, true, s_it[1].card.nonce, 6656, false));
    upl_status(&s_u, &st);
    CHECK(strcmp(st.state, "up to date") == 0);
    run(70);
    CHECK(s_it[1].len == 6656 && !s_it[1].complete);
    CHECK(upl_grow(&s_u, 3, true, s_it[1].card.nonce, 6656, true));
    run(5);
    CHECK(whole(1));
    CHECK(!upl_grow(&s_u, 9, true, 1, 1, true));
    /* All logs, paused for a while. */
    s_cfg.all = true;
    upl_pause(&s_u, true);
    upl_configure(&s_u, &s_cfg, "00", s_now);
    run(10);
    CHECK(s_it[5].len == 0 && s_it[0].len == 0);
    upl_pause(&s_u, false);
    run(10);
    for (int i = 0; i < s_nf; i++) CHECK(whole(i));
    /* The server lost everything: sent again. */
    for (int i = 0; i < s_nf; i++) s_it[i].len = 0, s_it[i].complete = false;
    run(80);
    for (int i = 0; i < s_nf; i++) CHECK(whole(i));
    /* It goes away for 10 minutes. */
    s_down = true;
    s_it[0].complete = false;
    s_it[0].len = 100; /* an odd length it kept */
    run(600);
    upl_status(&s_u, &st);
    CHECK(strcmp(st.state, "server not reachable") == 0 && !st.connected && st.error[0] != '\0');
    const uint32_t losses = st.losses;
    CHECK(losses > 8 && losses < 25); /* and does not hammer it */
    s_down = false;
    run(70);
    CHECK(whole(0));
    /* Off: nothing more, the connection closed. */
    s_cfg.on = false;
    upl_configure(&s_u, &s_cfg, "00", s_now);
    CHECK(!s_open);
    const uint32_t n = s_hellos;
    run(100);
    CHECK(s_hellos == n);
    s_cfg.on = true;
}

static void test_refusals(void)
{
    upl_status_t st;
    begin();
    add(1, false, 9000, true);
    s_cfg.all = true;
    tell();
    s_force = 422;
    upl_configure(&s_u, &s_cfg, "00", s_now);
    upl_set_net(&s_u, true, s_now);
    run(5);
    CHECK(whole(0));
    /* A file refused again and again is left alone, the next one is not. */
    s_it[0].complete = false;
    s_it[0].len = 0;
    add(2, false, 5000, true);
    s_vol++;
    tell(); /* another card */
    s_puts = 0;
    for (int i = 0; i < 20000 && s_puts < 3; i++) {
        s_force = 422;
        step();
    }
    s_force = 0;
    run(120);
    CHECK(!s_it[0].complete && whole(1) && s_puts <= 6);
    /* Server's disk full: files wait 10 min, the status goes on. */
    begin();
    add(1, false, 9000, true);
    tell();
    s_force = 507;
    upl_configure(&s_u, &s_cfg, "00", s_now);
    upl_set_net(&s_u, true, s_now);
    run(300);
    CHECK(s_puts == 1 && s_statuses >= 25);
    run(400);
    CHECK(whole(0));
    /* Longer on the server than here: from the start. */
    s_it[0].complete = false;
    s_it[0].len = 9500;
    run(70);
    CHECK(whole(0));
    /* An unreadable card: no endless loop, the rest works. */
    s_it[0].complete = false;
    s_it[0].len = 0;
    s_card_bad = true;
    run(80);
    s_card_bad = false;
    upl_status(&s_u, &st);
    CHECK(s_it[0].len == 0 && strcmp(st.state, "up to date") == 0 && strstr(st.error, "card") != NULL);
    /* The wrong key. */
    s_key[0] ^= 1;
    s_have_session = false;
    run(300);
    upl_status(&s_u, &st);
    CHECK(strcmp(st.state, "key or unit id refused") == 0);
    s_key[0] ^= 1;
    run(120);
    upl_status(&s_u, &st);
    CHECK(strcmp(st.state, "up to date") == 0);
}

static void test_bad_line(void)
{
    for (int seed = 0; seed < 60; seed++) {
        srand((unsigned)seed + 1);
        begin();
        for (int i = 0; i < NF / 2; i++) {
            add((uint32_t)(NF / 2 - i), false, 512u * (1u + (uint32_t)rand() % 60u), true);
            add((uint32_t)(NF / 2 - i), true, 512u * (1u + (uint32_t)rand() % 20u), true);
        }
        s_cfg.all = true;
        tell();
        s_share = 0.2;
        upl_configure(&s_u, &s_cfg, "00", s_now);
        upl_set_net(&s_u, true, s_now);
        bool all = false;
        for (int k = 0; k < 200 && !all; k++) {
            run(10);
            if (k == 2) tell(); /* the card is read again in between */
            all = true;
            for (int i = 0; i < s_nf; i++) {
                all = all && whole(i);
                for (uint32_t j = 0; j < s_u.n_files; j++) { /* never believes more than there is */
                    if (s_u.files[j].num == s_it[i].card.num && s_u.files[j].sum == s_it[i].card.sum && s_u.files[j].complete) CHECK(s_it[i].complete);
                }
            }
        }
        CHECK(all);
    }
    CHECK(s_forged_seen > 100);
}

/* More files than one hello holds: those the server has are left out. */
static void test_many(void)
{
    static upl_file_t f[NF], t[NF];
    static uint8_t b[4096];
    static const upl_io_t io = { NULL, io_connect, io_send, io_close, io_read, io_status, io_random, NULL };
    begin();
    for (uint32_t i = 0; i < NF; i++) f[i] = (upl_file_t){ .num = NF - i, .length = 512, .closed = true };
    upl_init(&s_u, &io, "00001122aabbccdd", "v", b, 256 + 5 * 112, t, NF);
    upl_set_files(&s_u, s_vol, f, NF);
    t[1].known = t[1].complete = true;
    /* The list again, turned round and with one gone: what is known stays. */
    upl_file_t g[NF];
    for (int i = 0; i < NF - 1; i++) g[i] = f[NF - 1 - i];
    upl_set_files(&s_u, s_vol, g, NF - 1);
    int known = 0;
    for (int i = 0; i < NF - 1; i++) {
        CHECK(t[i].num == g[i].num);
        if (t[i].complete) {
            known++;
            CHECK(t[i].num == f[1].num);
        }
    }
    CHECK(known == 1);
    upl_set_files(&s_u, s_vol + 1, g, NF - 1);
    for (int i = 0; i < NF - 1; i++) CHECK(!t[i].known);
}

int main(void)
{
    test_auth();
    test_http();
    test_json();
    test_upload();
    test_refusals();
    test_bad_line();
    test_many();
    if (s_fail == 0) printf("ok: upl\n");
    return s_fail != 0;
}
