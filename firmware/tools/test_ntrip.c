/*
 * Host test for core/ntrip_proto.c (the NTRIP client's protocol, after
 * AgOpenWeb's client: plans/ntrip-client.md).
 *
 *   gcc -O2 -Wall -Wextra -I firmware/core firmware/tools/test_ntrip.c firmware/core/ntrip_proto.c -lm -o temp/test_ntrip && temp/test_ntrip
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ntrip_proto.h"

static int s_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

#define S(x) ((uint64_t)(x) * 1000000u)
#define MS(x) ((uint64_t)(x) * 1000u)

/* ---- a fake transport ---------------------------------------------------------- */

typedef struct {
    int connects, closes;
    bool connect_ok;
    char host[64];
    unsigned port;
    char sent[4096];
    size_t sent_n;
    uint8_t body[8192];
    size_t body_n;
    size_t body_cap;        /* most the body takes per call (backpressure) */
    bool have_gga;
} fake_t;

static bool f_connect(void *c, const char *host, uint16_t port)
{
    fake_t *f = c;
    f->connects++;
    snprintf(f->host, sizeof f->host, "%s", host);
    f->port = port;
    return f->connect_ok;
}
static bool f_send(void *c, const void *d, size_t n)
{
    fake_t *f = c;
    if (f->sent_n + n >= sizeof f->sent) return false;
    memcpy(f->sent + f->sent_n, d, n);
    f->sent_n += n;
    f->sent[f->sent_n] = '\0';
    return true;
}
static void f_close(void *c) { ((fake_t *)c)->closes++; }
static size_t f_body(void *c, const uint8_t *d, size_t n)
{
    fake_t *f = c;
    if (n > f->body_cap) n = f->body_cap;
    if (f->body_n + n > sizeof f->body) n = sizeof f->body - f->body_n;
    memcpy(f->body + f->body_n, d, n);
    f->body_n += n;
    return n;
}
static bool f_gga(void *c, char *out, size_t cap)
{
    fake_t *f = c;
    if (!f->have_gga) return false;
    snprintf(out, cap, "$GPGGA,TEST*00");
    return true;
}

static ntrip_t s;
static fake_t F;

static void cfg_default(ntrip_cfg_t *c)
{
    memset(c, 0, sizeof *c);
    snprintf(c->host, sizeof c->host, "caster.example");
    c->port = 2101;
    snprintf(c->mount, sizeof c->mount, "MOUNT1");
    snprintf(c->user, sizeof c->user, "user");
    snprintf(c->pass, sizeof c->pass, "pass");
    c->gga_s = 10;
    c->agent = "OpenGINS/test";
}

static void setup(const ntrip_cfg_t *c, uint64_t now)
{
    memset(&F, 0, sizeof F);
    F.connect_ok = true;
    F.body_cap = (size_t)-1;
    ntrip_io_t io = { &F, f_connect, f_send, f_close, f_body, f_gga };
    ntrip_init(&s, &io);
    ntrip_set_net(&s, true, now);
    ntrip_configure(&s, c, true, now);
}

static void rx_str(const char *t, uint64_t now) { ntrip_rx(&s, (const uint8_t *)t, strlen(t), now); }

/* ---- pieces -------------------------------------------------------------------- */

static void test_base64(void)
{
    char o[64];
    ntrip_base64((const uint8_t *)"user:pass", 9, o, sizeof o);
    CHECK(strcmp(o, "dXNlcjpwYXNz") == 0);
    ntrip_base64((const uint8_t *)"a", 1, o, sizeof o);
    CHECK(strcmp(o, "YQ==") == 0);
    ntrip_base64((const uint8_t *)"ab", 2, o, sizeof o);
    CHECK(strcmp(o, "YWI=") == 0);
    CHECK(ntrip_base64((const uint8_t *)"abc", 3, o, 4) == 0); /* needs 5 */
}

static void test_request(void)
{
    ntrip_cfg_t c;
    cfg_default(&c);
    char r[NTRIP_REQ_MAX];
    size_t n = ntrip_build_request(&c, 2, "$GPGGA,X*00", r, sizeof r);
    CHECK(n == strlen(r));
    CHECK(strcmp(r, "GET /MOUNT1 HTTP/1.1\r\n"
                    "Host: caster.example:2101\r\n"
                    "Ntrip-Version: Ntrip/2.0\r\n"
                    "User-Agent: NTRIP OpenGINS/test\r\n"
                    "Authorization: Basic dXNlcjpwYXNz\r\n"
                    "Ntrip-GGA: $GPGGA,X*00\r\n"
                    "Connection: close\r\n\r\n") == 0);
    /* 1.0: no Host, no Ntrip-Version, no GGA header, no Connection. */
    ntrip_build_request(&c, 1, "$GPGGA,X*00", r, sizeof r);
    CHECK(strcmp(r, "GET /MOUNT1 HTTP/1.0\r\n"
                    "User-Agent: NTRIP OpenGINS/test\r\n"
                    "Authorization: Basic dXNlcjpwYXNz\r\n\r\n") == 0);
    /* No login, port 80, a mount point to escape. */
    c.user[0] = c.pass[0] = '\0';
    c.port = 80;
    snprintf(c.mount, sizeof c.mount, "A B/ö");
    ntrip_build_request(&c, 2, NULL, r, sizeof r);
    CHECK(strncmp(r, "GET /A%20B%2F%C3%B6 HTTP/1.1\r\nHost: caster.example\r\n", 51) == 0);
    CHECK(strstr(r, "Authorization") == NULL);
    CHECK(strstr(r, "Ntrip-GGA") == NULL);
    /* Too small. */
    CHECK(ntrip_build_request(&c, 2, NULL, r, 20) == 0);
}

static ntrip_reply_t cls(const char *reply_text)
{
    size_t hl, bo;
    size_t n = strlen(reply_text);
    if (!ntrip_header_end((const uint8_t *)reply_text, n, &hl, &bo)) {
        hl = n;
        bo = n;
    }
    return ntrip_classify(reply_text, hl, (const uint8_t *)reply_text + bo, n - bo);
}

static void test_header_end(void)
{
    size_t hl, bo;
    const char *a = "HTTP/1.1 200 OK\r\nX: y\r\n\r\n\xD3\x00";
    CHECK(ntrip_header_end((const uint8_t *)a, 26, &hl, &bo));
    CHECK(hl == 21 && bo == 25);
    /* ICY with one line break and the stream straight after (RTKBase). */
    const uint8_t icy[] = { 'I', 'C', 'Y', ' ', '2', '0', '0', ' ', 'O', 'K', '\r', '\n', 0xD3, 0x00 };
    CHECK(ntrip_header_end(icy, sizeof icy, &hl, &bo));
    CHECK(hl == 10 && bo == 12);
    /* ICY alone: not ended yet, but recognised as the line alone. */
    CHECK(!ntrip_header_end(icy, 12, &hl, &bo));
    CHECK(ntrip_icy_line_only(icy, 12));
    CHECK(!ntrip_icy_line_only(icy, 11));
    /* Bare LF line ends. */
    CHECK(ntrip_header_end((const uint8_t *)"ICY 200 OK\n\nxx", 14, &hl, &bo));
    CHECK(hl == 10 && bo == 12);
    CHECK(!ntrip_header_end((const uint8_t *)"HTTP/1.1 200 OK\r\nX: y\r\n", 24, &hl, &bo));
}

static void test_classify(void)
{
    ntrip_reply_t r;
    r = cls("ICY 200 OK\r\n\r\n");
    CHECK(r.cat == NTRIP_CAT_ACCEPTED);
    r = cls("HTTP/1.1 200 OK\r\nNtrip-Version: Ntrip/2.0\r\nTransfer-Encoding: chunked\r\n\r\n");
    CHECK(r.cat == NTRIP_CAT_ACCEPTED && r.chunked);
    r = cls("SOURCETABLE 200 OK\r\nServer: x\r\n\r\nSTR;A;B\r\n");
    CHECK(r.cat == NTRIP_CAT_MOUNT);
    r = cls("HTTP/1.1 200 OK\r\nContent-Type: gnss/sourcetable\r\n\r\n");
    CHECK(r.cat == NTRIP_CAT_MOUNT);
    r = cls("ICY 200 OK\r\n\r\nSTR;MP;x");
    CHECK(r.cat == NTRIP_CAT_MOUNT);
    r = cls("HTTP/1.1 200 OK\r\nContent-Type: text/html\r\n\r\n<html>");
    CHECK(r.cat == NTRIP_CAT_NOT_UNDERSTOOD && !r.v2_not_understood);
    r = cls("HTTP/1.1 401 Unauthorized\r\n\r\n");
    CHECK(r.cat == NTRIP_CAT_LOGIN);
    r = cls("HTTP/1.1 404 Not Found\r\n\r\n");
    CHECK(r.cat == NTRIP_CAT_MOUNT);
    r = cls("HTTP/1.1 503 Service Unavailable\r\n\r\n");
    CHECK(r.cat == NTRIP_CAT_BUSY);
    r = cls("ERROR - Bad Password\r\n\r\n");
    CHECK(r.cat == NTRIP_CAT_LOGIN);
    r = cls("ERROR - Mount Point Taken or Invalid\r\n\r\n");
    CHECK(r.cat == NTRIP_CAT_MOUNT);
    r = cls("HTTP/1.0 400 Bad Request\r\n\r\n");
    CHECK(r.cat == NTRIP_CAT_NOT_UNDERSTOOD && r.v2_not_understood);
    r = cls("HTTP/1.1 400 Bad Request\r\n\r\nPlease use your e-mail address as the user name");
    CHECK(r.cat == NTRIP_CAT_LOGIN);
    r = cls("HTTP/1.1 403 Forbidden\r\n\r\nToo many connections");
    CHECK(r.cat == NTRIP_CAT_BUSY);
    r = cls("HTTP/1.1 505 HTTP Version Not Supported\r\n\r\n");
    CHECK(r.cat == NTRIP_CAT_NOT_UNDERSTOOD && r.v2_not_understood);
    r = cls("SSH-2.0-OpenSSH\r\n\r\n");
    CHECK(r.cat == NTRIP_CAT_NOT_UNDERSTOOD && r.v2_not_understood);
    r = cls("\r\n\r\n");
    CHECK(r.cat == NTRIP_CAT_NOT_UNDERSTOOD);
}

/* ---- chunked ------------------------------------------------------------------- */

typedef struct { uint8_t b[256]; size_t n, cap; } sink_t;
static size_t sink_out(void *ctx, const uint8_t *d, size_t n)
{
    sink_t *k = ctx;
    if (n > k->cap) n = k->cap;
    memcpy(k->b + k->n, d, n);
    k->n += n;
    return n;
}

static void test_chunked(void)
{
    const char *in = "5\r\nhello\r\n6;ext=1\r\n world\r\n0\r\n\r\n";
    const size_t n = strlen(in);
    /* Split at every offset into two feeds. */
    for (size_t cut = 0; cut <= n; cut++) {
        ntrip_chunk_t c;
        ntrip_chunk_init(&c);
        sink_t k = { .cap = 256 };
        size_t a = ntrip_chunk_feed(&c, (const uint8_t *)in, cut, sink_out, &k);
        size_t b = ntrip_chunk_feed(&c, (const uint8_t *)in + cut, n - cut, sink_out, &k);
        CHECK(a == cut && b == n - cut);
        CHECK(k.n == 11 && memcmp(k.b, "hello world", 11) == 0);
        CHECK(!c.broken);
    }
    /* Backpressure: a sink that takes 2 bytes a call. */
    {
        ntrip_chunk_t c;
        ntrip_chunk_init(&c);
        sink_t k = { .cap = 2 };
        size_t off = 0;
        for (int i = 0; i < 50 && off < n; i++) {
            k.cap = k.n + 2;
            off += ntrip_chunk_feed(&c, (const uint8_t *)in + off, n - off, sink_out, &k);
            k.cap = 2;
        }
        CHECK(k.n == 11 && memcmp(k.b, "hello world", 11) == 0);
    }
    /* Announced but not chunked: passed through. */
    {
        ntrip_chunk_t c;
        ntrip_chunk_init(&c);
        sink_t k = { .cap = 256 };
        const uint8_t raw[] = { 0xD3, 0x00, 0x13, 0x3E };
        CHECK(ntrip_chunk_feed(&c, raw, sizeof raw, sink_out, &k) == sizeof raw);
        CHECK(c.broken && k.n == 4 && memcmp(k.b, raw, 4) == 0);
    }
}

/* ---- GGA ----------------------------------------------------------------------- */

static unsigned nmea_cs(const char *s)
{
    unsigned x = 0;
    for (s++; *s && *s != '*'; s++) x ^= (unsigned char)*s;
    return x;
}

static void test_gga(void)
{
    char g[NTRIP_GGA_MAX];
    size_t n = ntrip_gga_format(g, sizeof g, 12 * 3600 + 34 * 60 + 56.789, 59.5, 17.25, 4, 23, 0.7f, 25.4, 22.1f);
    CHECK(n == strlen(g));
    static const char want[] = "$GPGGA,123456.79,5930.00000,N,01715.00000,E,4,23,0.7,25.4,M,22.1,M,,*";
    CHECK(strncmp(g, want, sizeof want - 1) == 0);
    unsigned cs = (unsigned)strtoul(strchr(g, '*') + 1, NULL, 16);
    CHECK(cs == nmea_cs(g));
    /* South / west, minutes that round up to a whole degree. */
    ntrip_gga_format(g, sizeof g, 0.0, -33.9999999999, -70.5, 1, 7, 1.2f, 500.0, 30.0f);
    CHECK(strstr(g, ",3400.00000,S,07030.00000,W,1,07,") != NULL);
    CHECK(ntrip_gga_format(g, 10, 0, 0, 0, 1, 1, 1, 0, 0) == 0);
}

/* ---- the session ------------------------------------------------------------ */

static void test_session_v2(void)
{
    ntrip_cfg_t c;
    cfg_default(&c);
    setup(&c, S(100));
    F.have_gga = true;
    CHECK(s.st.state == NTRIP_ST_CONNECTING && F.connects == 1);
    CHECK(strcmp(F.host, "caster.example") == 0 && F.port == 2101);
    ntrip_on_connected(&s, S(100) + MS(50));
    CHECK(s.st.state == NTRIP_ST_HEADER);
    CHECK(strstr(F.sent, "HTTP/1.1") != NULL && strstr(F.sent, "Ntrip-GGA: $GPGGA,TEST*00") != NULL);
    /* The reply and the first body bytes in one read. */
    const char *hdr = "HTTP/1.1 200 OK\r\nNtrip-Version: Ntrip/2.0\r\n\r\n";
    uint8_t buf[128];
    size_t hn = strlen(hdr);
    memcpy(buf, hdr, hn);
    const uint8_t body[] = { 0xD3, 0x00, 0x02, 0x3E, 0xD0, 1, 2, 3 };
    memcpy(buf + hn, body, sizeof body);
    size_t k = ntrip_rx(&s, buf, hn + sizeof body, S(100) + MS(100));
    CHECK(k == hn + sizeof body);
    CHECK(s.st.state == NTRIP_ST_STREAM && s.st.version == 2);
    CHECK(F.body_n == sizeof body && memcmp(F.body, body, sizeof body) == 0);
    ntrip_note_frame(&s);
    CHECK(s.version_ok == 2 && s.st.attempts == 0);
    /* GGA every 10 s. */
    ntrip_rx(&s, body, sizeof body, S(105));
    F.sent_n = 0;
    F.sent[0] = '\0';
    ntrip_tick(&s, S(110) + MS(100));
    CHECK(strcmp(F.sent, "$GPGGA,TEST*00\r\n") == 0);
    /* Data keeps it alive; 10 s of silence is a lost stream, then backoff. */
    ntrip_rx(&s, body, sizeof body, S(115));
    ntrip_tick(&s, S(124));
    CHECK(s.st.state == NTRIP_ST_STREAM);
    ntrip_tick(&s, S(125));
    CHECK(s.st.state == NTRIP_ST_WAIT && s.st.last_cat == NTRIP_CAT_LOST && F.closes == 1);
    CHECK(s.st.retry_at_us == S(126));
    ntrip_tick(&s, S(126));
    CHECK(s.st.state == NTRIP_ST_CONNECTING && F.connects == 2);
}

static void test_backoff_and_final(void)
{
    ntrip_cfg_t c;
    cfg_default(&c);
    setup(&c, 0);
    uint64_t t = S(1);
    const uint8_t expect[] = { 1, 2, 4, 8, 15, 15 };
    for (unsigned i = 0; i < sizeof expect; i++) {
        CHECK(s.st.state == NTRIP_ST_CONNECTING);
        ntrip_on_closed(&s, NTRIP_NET_REFUSED, t);
        CHECK(s.st.state == NTRIP_ST_WAIT && s.st.last_cat == NTRIP_CAT_UNREACHABLE);
        CHECK(s.st.retry_at_us == t + S(expect[i]));
        t = s.st.retry_at_us;
        ntrip_tick(&s, t);
    }
    /* Connect timeout. */
    uint64_t t0 = t;
    ntrip_tick(&s, t0 + S(9));
    CHECK(s.st.state == NTRIP_ST_CONNECTING);
    ntrip_tick(&s, t0 + S(10));
    CHECK(s.st.state == NTRIP_ST_WAIT);
    ntrip_tick(&s, s.st.retry_at_us);
    /* A refused login is final: no more attempts. */
    ntrip_on_connected(&s, t0 + S(30));
    int connects = F.connects;
    rx_str("HTTP/1.1 401 Unauthorized\r\n\r\n", t0 + S(31));
    CHECK(s.st.state == NTRIP_ST_GAVE_UP && s.st.last_cat == NTRIP_CAT_LOGIN);
    CHECK(strcmp(s.st.first_line, "HTTP/1.1 401 Unauthorized") == 0);
    ntrip_tick(&s, t0 + S(1000));
    CHECK(s.st.state == NTRIP_ST_GAVE_UP && F.connects == connects);
    /* Saving the settings again (changed) starts over. */
    snprintf(c.pass, sizeof c.pass, "right");
    ntrip_configure(&s, &c, true, t0 + S(1001));
    CHECK(s.st.state == NTRIP_ST_CONNECTING && F.connects == connects + 1);
    /* Unchanged: nothing happens. */
    ntrip_configure(&s, &c, true, t0 + S(1002));
    CHECK(F.connects == connects + 1);
    /* Off. */
    ntrip_configure(&s, &c, false, t0 + S(1003));
    CHECK(s.st.state == NTRIP_ST_OFF);
}

static void test_v1_retry(void)
{
    ntrip_cfg_t c;
    cfg_default(&c);
    setup(&c, 0);
    F.have_gga = true;
    ntrip_on_connected(&s, MS(10));
    rx_str("HTTP/1.0 400 Bad Request\r\n\r\n", MS(20));
    /* Straight to a 1.0 attempt. */
    CHECK(s.st.state == NTRIP_ST_CONNECTING && s.st.version == 1 && F.connects == 2 && F.closes == 1);
    F.sent_n = 0;
    F.sent[0] = '\0';
    ntrip_on_connected(&s, MS(30));
    CHECK(strncmp(F.sent, "GET /MOUNT1 HTTP/1.0\r\n", 22) == 0);
    F.sent_n = 0;
    F.sent[0] = '\0';
    rx_str("ICY 200 OK\r\n\r\n", MS(40));
    CHECK(s.st.state == NTRIP_ST_STREAM);
    /* 1.0: the GGA right after the reply. */
    CHECK(strcmp(F.sent, "$GPGGA,TEST*00\r\n") == 0);
    ntrip_note_frame(&s);
    CHECK(s.version_ok == 1);
    /* Closed by the caster: lost, and the reconnect starts with 1.0. */
    ntrip_on_closed(&s, NTRIP_NET_CLOSED, S(5));
    CHECK(s.st.state == NTRIP_ST_WAIT && s.st.last_cat == NTRIP_CAT_LOST);
    ntrip_tick(&s, S(6));
    CHECK(s.st.state == NTRIP_ST_CONNECTING && s.st.version == 1);

    /* A 1.0 retry that fails the same way is an ordinary failure. */
    setup(&c, 0);
    ntrip_on_connected(&s, MS(10));
    rx_str("HTTP/1.0 400 Bad Request\r\n\r\n", MS(20));
    ntrip_on_connected(&s, MS(30));
    rx_str("HTTP/1.0 400 Bad Request\r\n\r\n", MS(40));
    CHECK(s.st.state == NTRIP_ST_WAIT && s.st.last_cat == NTRIP_CAT_NOT_UNDERSTOOD);
}

static void test_icy_grace_and_split(void)
{
    ntrip_cfg_t c;
    cfg_default(&c);
    setup(&c, 0);
    ntrip_on_connected(&s, MS(10));
    /* RTKLIB: "ICY 200 OK\r\n" alone, then a pause. */
    rx_str("ICY 200", MS(20));
    rx_str(" OK\r\n", MS(30));
    ntrip_tick(&s, MS(270));
    CHECK(s.st.state == NTRIP_ST_HEADER);
    ntrip_tick(&s, MS(280));
    CHECK(s.st.state == NTRIP_ST_STREAM);

    /* The header split across reads, with the body behind it held back by
     * a body that takes 3 bytes a call. */
    setup(&c, 0);
    F.body_cap = 3;
    ntrip_on_connected(&s, MS(10));
    rx_str("HTTP/1.1 2", MS(20));
    rx_str("00 OK\r\n", MS(21));
    uint8_t rest[] = { '\r', '\n', 0xD3, 0, 4, 1, 2, 3, 4, 5, 6, 7 };
    size_t k = ntrip_rx(&s, rest, sizeof rest, MS(22));
    CHECK(k == sizeof rest); /* the header buffer took it all */
    CHECK(s.st.state == NTRIP_ST_STREAM && F.body_n == 3);
    /* New bytes wait until the held ones are through. */
    uint8_t more[] = { 9, 9 };
    CHECK(ntrip_rx(&s, more, 2, MS(23)) == 0);
    CHECK(F.body_n == 6);
    ntrip_tick(&s, MS(24));
    CHECK(F.body_n == 9);
    CHECK(ntrip_rx(&s, more, 2, MS(25)) == 2);
    CHECK(F.body_n == 12 && F.body[10] == 9 && F.body[11] == 9);

    /* A chunked stream through the session. */
    setup(&c, 0);
    ntrip_on_connected(&s, MS(10));
    rx_str("HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n3\r\nabc\r\n", MS(20));
    rx_str("2\r\nde\r\n", MS(30));
    CHECK(s.st.state == NTRIP_ST_STREAM && s.st.chunked);
    CHECK(F.body_n == 5 && memcmp(F.body, "abcde", 5) == 0);
}

static void test_failures(void)
{
    ntrip_cfg_t c;
    cfg_default(&c);
    /* Header timeout. */
    setup(&c, 0);
    ntrip_on_connected(&s, S(1));
    ntrip_tick(&s, S(16));
    CHECK(s.st.state == NTRIP_ST_WAIT && s.st.last_cat == NTRIP_CAT_UNREACHABLE);
    /* Closed without answering. */
    setup(&c, 0);
    ntrip_on_connected(&s, S(1));
    ntrip_on_closed(&s, NTRIP_NET_CLOSED, S(2));
    CHECK(s.st.state == NTRIP_ST_WAIT && s.st.last_cat == NTRIP_CAT_UNREACHABLE);
    /* Accepted, closed before any corrections. */
    setup(&c, 0);
    ntrip_on_connected(&s, S(1));
    rx_str("ICY 200 OK\r\n\r\n", S(1));
    ntrip_on_closed(&s, NTRIP_NET_CLOSED, S(2));
    CHECK(s.st.last_cat == NTRIP_CAT_NO_CORR);
    /* Accepted, nothing comes: no corrections after 10 s. */
    setup(&c, 0);
    ntrip_on_connected(&s, S(1));
    rx_str("ICY 200 OK\r\n\r\n", S(1));
    ntrip_tick(&s, S(11));
    CHECK(s.st.state == NTRIP_ST_WAIT && s.st.last_cat == NTRIP_CAT_NO_CORR);
    /* A header that never ends. */
    setup(&c, 0);
    ntrip_on_connected(&s, S(1));
    char junk[600];
    memset(junk, 'x', sizeof junk);
    ntrip_rx(&s, (const uint8_t *)junk, sizeof junk, S(1));
    CHECK(s.st.state == NTRIP_ST_HEADER);
    ntrip_rx(&s, (const uint8_t *)junk, sizeof junk, S(1));
    CHECK(s.st.state == NTRIP_ST_WAIT && s.st.last_cat == NTRIP_CAT_NOT_UNDERSTOOD);
    /* DNS failure names the host. */
    setup(&c, 0);
    ntrip_on_closed(&s, NTRIP_NET_DNS, S(1));
    CHECK(strstr(s.st.message, "caster.example") != NULL);
    /* The transport cannot start. */
    memset(&F, 0, sizeof F);
    ntrip_io_t io = { &F, f_connect, f_send, f_close, f_body, f_gga };
    ntrip_init(&s, &io);
    ntrip_set_net(&s, true, 0);
    ntrip_configure(&s, &c, true, 0);
    CHECK(s.st.state == NTRIP_ST_WAIT && s.st.last_cat == NTRIP_CAT_NO_NETWORK);
}

static void test_net_and_raw(void)
{
    ntrip_cfg_t c;
    cfg_default(&c);
    memset(&F, 0, sizeof F);
    F.connect_ok = true;
    F.body_cap = (size_t)-1;
    ntrip_io_t io = { &F, f_connect, f_send, f_close, f_body, f_gga };
    ntrip_init(&s, &io);
    /* Configured before the network is up: waits. */
    ntrip_configure(&s, &c, true, 0);
    CHECK(s.st.state == NTRIP_ST_NO_NET && F.connects == 0);
    ntrip_set_net(&s, true, S(1));
    CHECK(s.st.state == NTRIP_ST_CONNECTING && F.connects == 1);
    ntrip_on_connected(&s, S(1));
    ntrip_set_net(&s, false, S(2));
    CHECK(s.st.state == NTRIP_ST_NO_NET && F.closes == 1);
    ntrip_tick(&s, S(100));
    CHECK(s.st.state == NTRIP_ST_NO_NET && F.connects == 1);
    /* Empty host: off. */
    c.host[0] = '\0';
    ntrip_configure(&s, &c, true, S(101));
    CHECK(s.st.state == NTRIP_ST_OFF);

    /* Raw TCP: no request, the body from the first byte, no GGA. */
    cfg_default(&c);
    c.raw_tcp = true;
    setup(&c, 0);
    F.have_gga = true;
    ntrip_on_connected(&s, S(1));
    CHECK(s.st.state == NTRIP_ST_STREAM && F.sent_n == 0 && s.st.version == 0);
    const uint8_t b[] = { 0xD3, 0, 1, 2 };
    CHECK(ntrip_rx(&s, b, 4, S(2)) == 4 && F.body_n == 4);
    ntrip_tick(&s, S(11));
    CHECK(F.sent_n == 0 && s.st.state == NTRIP_ST_STREAM);
}

int main(void)
{
    test_base64();
    test_request();
    test_header_end();
    test_classify();
    test_chunked();
    test_gga();
    test_session_v2();
    test_backoff_and_final();
    test_v1_retry();
    test_icy_grace_and_split();
    test_failures();
    test_net_and_raw();
    if (s_fail) {
        printf("test_ntrip: %d FAILED\n", s_fail);
        return 1;
    }
    printf("test_ntrip: all passed\n");
    return 0;
}
