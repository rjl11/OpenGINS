#include "upl_http.h"

#include <string.h>

static char lower(char c) { return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c; }

/* The value of header `name` (lower case) when the line is that one. */
static const char *header(const char *line, const char *name)
{
    size_t i = 0;
    for (; name[i] != '\0'; i++) {
        if (lower(line[i]) != name[i]) return NULL;
    }
    if (line[i] != ':') return NULL;
    for (i++; line[i] == ' ' || line[i] == '\t'; i++) {}
    return &line[i];
}

static bool number(const char *s, uint64_t max, uint64_t *out)
{
    uint64_t v = 0;
    if (*s < '0' || *s > '9') return false;
    for (; *s >= '0' && *s <= '9'; s++) {
        v = v * 10u + (uint64_t)(*s - '0');
        if (v > max) return false;
    }
    *out = v;
    return *s == '\0';
}

void upl_http_start(upl_http_t *h, uint8_t *body, uint32_t cap)
{
    memset(h, 0, sizeof *h);
    h->body = body;
    h->cap = cap;
    h->first = true;
}

static void hex_field(const char *v, char out[UPL_HEX + 1u])
{
    if (strlen(v) == UPL_HEX) memcpy(out, v, UPL_HEX + 1u);
}

static bool line_done(upl_http_t *h)
{
    uint64_t n;
    const char *v;
    while (h->line_n > 0 && (h->line[h->line_n - 1] == '\r' || h->line[h->line_n - 1] == ' ')) h->line_n--;
    h->line[h->line_n] = '\0';
    const bool empty = h->line_n == 0;
    h->line_n = 0;
    if (h->first) {
        /* "HTTP/1.1 200 OK" */
        if (strncmp(h->line, "HTTP/1.", 7) != 0 || h->line[7] == '\0' || h->line[8] != ' ') return false;
        h->line[12] = '\0';
        if (!number(&h->line[9], 599, &n) || n < 100) return false;
        h->status = (unsigned)n;
        h->first = false;
        return true;
    }
    if (empty) {
        if (h->status < 200) { /* 100 Continue and the like: the reply follows */
            uint8_t *b = h->body;
            const uint32_t cap = h->cap, bytes = h->hdr_bytes;
            upl_http_start(h, b, cap);
            h->hdr_bytes = bytes;
            return true;
        }
        if (!h->has_len) return false;
        h->st = h->len > 0 ? UPL_HTTP_BODY : UPL_HTTP_DONE;
        return true;
    }
    if ((v = header(h->line, "content-length")) != NULL) {
        if (h->has_len || !number(v, h->cap, &n)) return false;
        h->has_len = true;
        h->len = (uint32_t)n;
    } else if (header(h->line, "transfer-encoding") != NULL) {
        return false;
    } else if ((v = header(h->line, "connection")) != NULL) {
        h->close = lower(v[0]) == 'c';
    } else if ((v = header(h->line, "x-body-sha256")) != NULL) {
        hex_field(v, h->body_hash);
    } else if ((v = header(h->line, "x-auth")) != NULL) {
        hex_field(v, h->auth);
    }
    return true;
}

size_t upl_http_rx(upl_http_t *h, const uint8_t *p, size_t n)
{
    size_t i = 0;
    while (i < n && h->st == UPL_HTTP_HEADER) {
        const char c = (char)p[i++];
        if (++h->hdr_bytes > UPL_HDR_MAX) {
            h->st = UPL_HTTP_BAD;
        } else if (c == '\n') {
            if (!line_done(h)) h->st = UPL_HTTP_BAD;
        } else if (h->line_n < UPL_HDR_LINE - 1u) {
            h->line[h->line_n++] = c;
        }
    }
    if (h->st == UPL_HTTP_BODY && i < n) {
        size_t k = h->len - h->got;
        if (k > n - i) k = n - i;
        memcpy(&h->body[h->got], &p[i], k);
        h->got += (uint32_t)k;
        i += k;
        if (h->got == h->len) h->st = UPL_HTTP_DONE;
    }
    return i;
}

/* ---- JSON ---------------------------------------------------------------- */

static const char *space(const char *p, const char *e)
{
    while (p < e && (*p == ' ' || *p == '\n' || *p == '\r' || *p == '\t')) p++;
    return p;
}

/* The end of the string that starts at p, or NULL. */
static const char *skip_string(const char *p, const char *e)
{
    for (p++; p < e; p++) {
        if (*p == '\\') p++;
        else if (*p == '"') return p + 1;
    }
    return NULL;
}

/* The end of the value at p, or NULL. Brackets are only counted. */
static const char *skip_value(const char *p, const char *e)
{
    int depth = 0;
    if (p >= e) return NULL;
    do {
        if (p >= e) return NULL;
        if (*p == '"') {
            if ((p = skip_string(p, e)) == NULL) return NULL;
        } else if (*p == '{' || *p == '[') {
            depth++;
            p++;
        } else if (*p == '}' || *p == ']') {
            if (depth == 0) return NULL;
            depth--;
            p++;
        } else if (depth > 0) {
            p++;
        } else {
            const char *s = p;
            while (p < e && *p != ',' && *p != '}' && *p != ']' && *p != ' ' && *p != '\n' && *p != '\r' && *p != '\t') p++;
            if (p == s) return NULL;
        }
    } while (depth > 0);
    return p;
}

bool upl_js_parse(const char *text, size_t n, upl_js_t *v)
{
    const char *e = text + n;
    v->p = space(text, e);
    v->end = skip_value(v->p, e);
    return v->end != NULL && space(v->end, e) == e;
}

bool upl_js_get(upl_js_t obj, const char *key, upl_js_t *v)
{
    const char *p = obj.p, *e = obj.end;
    const size_t k = strlen(key);
    if (p >= e || *p != '{') return false;
    for (p = space(p + 1, e); p < e && *p == '"'; p = space(p + 1, e)) {
        const char *name = p + 1, *ne = skip_string(p, e);
        if (ne == NULL) return false;
        p = space(ne, e);
        if (p >= e || *p != ':') return false;
        p = space(p + 1, e);
        const char *ve = skip_value(p, e);
        if (ve == NULL) return false;
        if ((size_t)(ne - 1 - name) == k && memcmp(name, key, k) == 0) {
            v->p = p;
            v->end = ve;
            return true;
        }
        p = space(ve, e);
        if (p >= e || *p != ',') return false;
    }
    return false;
}

bool upl_js_each(upl_js_t *it, upl_js_t *v)
{
    const char *p = it->p, *e = it->end;
    if (p >= e || (*p != '[' && *p != ',')) return false;
    p = space(p + 1, e);
    const char *ve = skip_value(p, e);
    if (ve == NULL) return false;
    v->p = p;
    v->end = ve;
    it->p = space(ve, e);
    return true;
}

bool upl_js_u64(upl_js_t v, uint64_t *out)
{
    uint64_t x = 0;
    if (v.p >= v.end) return false;
    for (const char *p = v.p; p < v.end; p++) {
        if (*p < '0' || *p > '9' || x > UINT64_MAX / 10u - 1u) return false;
        x = x * 10u + (uint64_t)(*p - '0');
    }
    *out = x;
    return true;
}

bool upl_js_true(upl_js_t v) { return v.end - v.p == 4 && memcmp(v.p, "true", 4) == 0; }

bool upl_js_str(upl_js_t v, char *out, size_t cap)
{
    if (v.end - v.p < 2 || *v.p != '"') return false;
    const size_t n = (size_t)(v.end - v.p) - 2u;
    if (n + 1u > cap || memchr(v.p + 1, '\\', n) != NULL) return false;
    memcpy(out, v.p + 1, n);
    out[n] = '\0';
    return true;
}
