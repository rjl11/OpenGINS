#include "jsonw.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/*
 * Bytes are appended directly; only jw_numg and the rare number outside the
 * fast path go through snprintf. Through vsnprintf for every key, comma and
 * string character, plus newlib's double formatting (soft-float on the M33),
 * /status.json took 3.3 ms to build (bench, 2026-12-04).
 */

void jw_init(jw_t *w, char *buf, size_t cap)
{
    w->buf = buf;
    w->cap = cap;
    w->len = 0;
    w->overflow = cap == 0;
    w->depth = 0;
    w->need_comma[0] = false;
    if (cap) {
        buf[0] = '\0';
    }
}

bool jw_ok(const jw_t *w) { return !w->overflow && w->depth == 0; }

/* Appends n bytes, keeping the text NUL-terminated; on overflow the text
 * stops where it was. */
static void out_n(jw_t *w, const char *s, size_t n)
{
    if (w->overflow) {
        return;
    }
    if (n >= w->cap - w->len) {
        w->overflow = true;
        w->buf[w->len] = '\0';
        return;
    }
    memcpy(w->buf + w->len, s, n);
    w->len += n;
    w->buf[w->len] = '\0';
}

static void out(jw_t *w, const char *s) { out_n(w, s, strlen(s)); }

static void out_c(jw_t *w, char c) { out_n(w, &c, 1); }

static void out_str(jw_t *w, const char *s)
{
    static const char k_hex[] = "0123456789abcdef";
    out_c(w, '"');
    while (s && *s) {
        /* The longest run that needs no escape goes in one piece. */
        const char *run = s;
        while (*s && *s != '"' && *s != '\\' && (unsigned char)*s >= 0x20) {
            s++;
        }
        out_n(w, run, (size_t)(s - run));
        if (!*s) {
            break;
        }
        unsigned char c = (unsigned char)*s++;
        if (c == '"' || c == '\\') {
            char e[2] = { '\\', (char)c };
            out_n(w, e, 2);
        } else {
            char e[6] = { '\\', 'u', '0', '0', k_hex[c >> 4], k_hex[c & 15] };
            out_n(w, e, 6);
        }
    }
    out_c(w, '"');
}

/* Decimal digits of v, at least min_digits of them (leading zeros). */
static void out_u64(jw_t *w, uint64_t v, int min_digits)
{
    char d[24];
    int n = 0;
    do {
        d[sizeof d - 1 - n++] = (char)('0' + v % 10u);
        v /= 10u;
    } while (v != 0 || n < min_digits);
    out_n(w, &d[sizeof d - n], (size_t)n);
}

static void prefix(jw_t *w, const char *key)
{
    if (w->need_comma[w->depth]) {
        out_c(w, ',');
    }
    w->need_comma[w->depth] = true;
    if (key) {
        out_str(w, key);
        out_c(w, ':');
    }
}

static void open_container(jw_t *w, const char *key, char c)
{
    prefix(w, key);
    out_c(w, c);
    if (w->depth + 1 < JW_MAX_DEPTH) {
        w->depth++;
        w->need_comma[w->depth] = false;
    } else {
        w->overflow = true;
    }
}

void jw_obj(jw_t *w, const char *key) { open_container(w, key, '{'); }
void jw_arr(jw_t *w, const char *key) { open_container(w, key, '['); }

void jw_end(jw_t *w, char close)
{
    out_c(w, close);
    if (w->depth > 0) {
        w->depth--;
    }
}

void jw_str(jw_t *w, const char *key, const char *v)
{
    prefix(w, key);
    out_str(w, v);
}

static void out_printf_num(jw_t *w, const char *fmt, int decimals, double v)
{
    char t[48];
    int n = decimals >= 0 ? snprintf(t, sizeof t, fmt, decimals, v) : snprintf(t, sizeof t, fmt, v);
    if (n < 0 || (size_t)n >= sizeof t) {
        out(w, "null");
    } else {
        out_n(w, t, (size_t)n);
    }
}

void jw_num(jw_t *w, const char *key, double v, int decimals)
{
    static const double k_pow10[] = { 1e0, 1e1, 1e2, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9 };
    prefix(w, key);
    if (!isfinite(v)) {
        out(w, "null");
        return;
    }
    if (decimals < 0) {
        decimals = 0;
    }
    /* Fixed point through an integer while v * 10^decimals stays below 1e12,
     * well inside a double's exact integers (2^53), else printf. The same digits as
     * "%.*f" except, rarely, the last one, by one unit, where the product's own
     * rounding lands on a half (host test test_jsonw.c). */
    double a = fabs(v);
    if (decimals <= 9 && a * k_pow10[decimals] < 1e12) {
        double r = a * k_pow10[decimals];
        uint64_t i = (uint64_t)r; /* floor, r >= 0 */
        double frac = r - (double)i;
        if (frac > 0.5 || (frac == 0.5 && (i & 1u))) {
            i++; /* an exact half to even, as printf */
        }
        uint64_t p = (uint64_t)k_pow10[decimals];
        if (signbit(v)) {
            out_c(w, '-'); /* as printf: -0.00 for a small negative */
        }
        out_u64(w, i / p, 1);
        if (decimals > 0) {
            out_c(w, '.');
            out_u64(w, i % p, decimals);
        }
        return;
    }
    out_printf_num(w, "%.*f", decimals, v);
}

void jw_numg(jw_t *w, const char *key, double v)
{
    prefix(w, key);
    if (isfinite(v)) {
        out_printf_num(w, "%g", -1, v);
    } else {
        out(w, "null");
    }
}

void jw_int(jw_t *w, const char *key, long long v)
{
    prefix(w, key);
    if (v < 0) {
        out_c(w, '-');
        out_u64(w, (uint64_t)0 - (uint64_t)v, 1);
    } else {
        out_u64(w, (uint64_t)v, 1);
    }
}

void jw_bool(jw_t *w, const char *key, bool v)
{
    prefix(w, key);
    out(w, v ? "true" : "false");
}

void jw_null(jw_t *w, const char *key)
{
    prefix(w, key);
    out(w, "null");
}
