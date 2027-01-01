/*
 * Keys and message authentication of the log upload (OpenGINS-server,
 * docs/protocol.md, "Authentication"): HMAC-SHA256 over the lines of a
 * request or reply. Platform-free. The hash itself is the platform's
 * (hardware, on most of them) or upl_sha256_soft().
 */
#ifndef UPL_AUTH_H
#define UPL_AUTH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define UPL_HASH    32u
#define UPL_HEX     (2u * UPL_HASH)   /* a hash in hex, without a NUL */

typedef struct {
    const void *p;
    size_t n;
} upl_part_t;

/* SHA-256 of the parts one after another. */
typedef void (*upl_sha256_fn)(const upl_part_t *parts, unsigned n, uint8_t out[UPL_HASH]);

void upl_sha256_soft(const upl_part_t *parts, unsigned n, uint8_t out[UPL_HASH]);

/* Lower-case hex and a NUL: 2n + 1 bytes. */
void upl_hex(const uint8_t *b, size_t n, char *out);

/* HMAC-SHA256 with a 32-byte key over up to UPL_LINES lines joined by \n. */
#define UPL_LINES 8u
void upl_mac(upl_sha256_fn sha, const uint8_t key[UPL_HASH], const char *const *lines, unsigned n, uint8_t out[UPL_HASH]);

/* X-Auth of a request. session "" while there is none. */
void upl_request_auth(upl_sha256_fn sha, const uint8_t key[UPL_HASH], const char *method, const char *target,
                      const char *unit, const char *session, uint32_t count, const char *body_hash, char out[UPL_HEX + 1u]);

/* True when a reply is the server's: auth is what it must be for this
 * request, status and body hash (all hex, as in the headers). */
bool upl_reply_ok(upl_sha256_fn sha, const uint8_t key[UPL_HASH], const char *request_auth, unsigned status,
                  const char *body_hash, const char *auth);

/* The session's key from the unit's key and both nonces. */
void upl_session_key(upl_sha256_fn sha, const uint8_t key[UPL_HASH], const char *unit_nonce, const char *server_nonce,
                     uint8_t out[UPL_HASH]);

/* Takes the same time wherever the first difference is. */
bool upl_same(const void *a, const void *b, size_t n);

#endif /* UPL_AUTH_H */
