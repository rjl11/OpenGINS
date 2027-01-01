/*
 * The little HTTP/1.1 and JSON the log upload needs: a reply's header taken
 * in pieces as they come, and reading values out of the server's JSON.
 * Platform-free, no heap, never writes past what it is given.
 */
#ifndef UPL_HTTP_H
#define UPL_HTTP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "upl_auth.h"

#define UPL_HDR_LINE 160u  /* longer header lines are cut: none we read is */
#define UPL_HDR_MAX  8192u /* a longer header is not our server's          */

typedef enum { UPL_HTTP_HEADER, UPL_HTTP_BODY, UPL_HTTP_DONE, UPL_HTTP_BAD } upl_http_st_t;

typedef struct {
    upl_http_st_t st;
    unsigned status;
    bool     close;                  /* the server closes after this one */
    bool     has_len;
    uint32_t len, got;               /* of the body */
    char     body_hash[UPL_HEX + 1u], auth[UPL_HEX + 1u]; /* "" = not there */
    uint8_t *body;
    uint32_t cap;
    uint32_t hdr_bytes;
    uint16_t line_n;
    bool     first;
    char     line[UPL_HDR_LINE];
} upl_http_t;

/* A reply is expected; its body goes to body[0 .. cap). */
void upl_http_start(upl_http_t *h, uint8_t *body, uint32_t cap);
/* Bytes from the connection: how many belonged to this reply. BAD: not a
 * reply we can use (no length, too long, not HTTP). */
size_t upl_http_rx(upl_http_t *h, const uint8_t *p, size_t n);

/* ---- JSON ---- A value is [p, end). */
typedef struct {
    const char *p, *end;
} upl_js_t;

/* The whole text as one value; false if it is not well formed as far as its
 * brackets and strings go. */
bool upl_js_parse(const char *text, size_t n, upl_js_t *v);
/* Member `key` of an object. */
bool upl_js_get(upl_js_t obj, const char *key, upl_js_t *v);
/* The first / next element: it.p moves on. Start with it = the array. */
bool upl_js_each(upl_js_t *it, upl_js_t *v);
bool upl_js_u64(upl_js_t v, uint64_t *out);
bool upl_js_true(upl_js_t v);
/* A string without escapes, into out with a NUL. */
bool upl_js_str(upl_js_t v, char *out, size_t cap);

#endif /* UPL_HTTP_H */
