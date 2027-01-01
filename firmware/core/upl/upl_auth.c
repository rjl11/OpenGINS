#include "upl_auth.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

/* ---- SHA-256 (FIPS 180-4) ------------------------------------------------ */

typedef struct {
    uint32_t h[8];
    uint8_t buf[64];
    uint32_t fill;
    uint64_t total;
} sha_t;

static const uint32_t k_sha[64] = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
};

static uint32_t ror(uint32_t x, unsigned n) { return x >> n | x << (32u - n); }

static void sha_block(uint32_t h[8], const uint8_t *p)
{
    uint32_t w[64], s[8];
    for (int i = 0; i < 16; i++, p += 4) {
        w[i] = (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
    }
    for (int i = 16; i < 64; i++) {
        const uint32_t a = w[i - 15], b = w[i - 2];
        w[i] = w[i - 16] + (ror(a, 7) ^ ror(a, 18) ^ a >> 3) + w[i - 7] + (ror(b, 17) ^ ror(b, 19) ^ b >> 10);
    }
    memcpy(s, h, sizeof s);
    for (int i = 0; i < 64; i++) {
        const uint32_t t1 = s[7] + (ror(s[4], 6) ^ ror(s[4], 11) ^ ror(s[4], 25)) + ((s[4] & s[5]) ^ (~s[4] & s[6])) + k_sha[i] + w[i];
        const uint32_t t2 = (ror(s[0], 2) ^ ror(s[0], 13) ^ ror(s[0], 22)) + ((s[0] & s[1]) ^ (s[0] & s[2]) ^ (s[1] & s[2]));
        memmove(&s[1], &s[0], 7 * sizeof s[0]);
        s[4] += t1;
        s[0] = t1 + t2;
    }
    for (int i = 0; i < 8; i++) h[i] += s[i];
}

static void sha_add(sha_t *c, const uint8_t *p, size_t n)
{
    c->total += n;
    while (n > 0) {
        if (c->fill == 0 && n >= 64) {
            sha_block(c->h, p);
            p += 64;
            n -= 64;
            continue;
        }
        size_t k = 64u - c->fill;
        if (k > n) k = n;
        memcpy(&c->buf[c->fill], p, k);
        c->fill += (uint32_t)k;
        p += k;
        n -= k;
        if (c->fill == 64) {
            sha_block(c->h, c->buf);
            c->fill = 0;
        }
    }
}

void upl_sha256_soft(const upl_part_t *parts, unsigned n, uint8_t out[UPL_HASH])
{
    sha_t c = { .h = { 0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19 } };
    for (unsigned i = 0; i < n; i++) sha_add(&c, parts[i].p, parts[i].n);
    const uint64_t bits = c.total * 8u;
    uint8_t end[72] = { 0x80 };
    const size_t pad = (c.fill < 56 ? 56u : 120u) - c.fill;
    for (int i = 0; i < 8; i++) end[pad + (size_t)i] = (uint8_t)(bits >> (56 - 8 * i));
    sha_add(&c, end, pad + 8);
    for (int i = 0; i < 32; i++) out[i] = (uint8_t)(c.h[i / 4] >> (24 - 8 * (i % 4)));
}

/* ---- HMAC and the protocol's messages ------------------------------------ */

void upl_hex(const uint8_t *b, size_t n, char *out)
{
    static const char k[] = "0123456789abcdef";
    for (size_t i = 0; i < n; i++) {
        out[2 * i] = k[b[i] >> 4];
        out[2 * i + 1] = k[b[i] & 15];
    }
    out[2 * n] = '\0';
}

void upl_mac(upl_sha256_fn sha, const uint8_t key[UPL_HASH], const char *const *lines, unsigned n, uint8_t out[UPL_HASH])
{
    uint8_t pad[64], in[UPL_HASH];
    upl_part_t p[2u * UPL_LINES];
    unsigned k = 0;
    if (n > UPL_LINES) n = UPL_LINES;
    memset(pad, 0x36, sizeof pad);
    for (unsigned i = 0; i < UPL_HASH; i++) pad[i] ^= key[i];
    p[k++] = (upl_part_t){ pad, sizeof pad };
    for (unsigned i = 0; i < n; i++) {
        if (i) p[k++] = (upl_part_t){ "\n", 1 };
        p[k++] = (upl_part_t){ lines[i], strlen(lines[i]) };
    }
    sha(p, k, in);
    for (unsigned i = 0; i < sizeof pad; i++) pad[i] ^= 0x36 ^ 0x5c;
    p[0] = (upl_part_t){ pad, sizeof pad };
    p[1] = (upl_part_t){ in, sizeof in };
    sha(p, 2, out);
}

void upl_request_auth(upl_sha256_fn sha, const uint8_t key[UPL_HASH], const char *method, const char *target,
                      const char *unit, const char *session, uint32_t count, const char *body_hash, char out[UPL_HEX + 1u])
{
    char n[12];
    uint8_t m[UPL_HASH];
    snprintf(n, sizeof n, "%" PRIu32, count);
    const char *const l[] = { "OG1-REQ", method, target, unit, session, n, body_hash };
    upl_mac(sha, key, l, 7, m);
    upl_hex(m, sizeof m, out);
}

bool upl_reply_ok(upl_sha256_fn sha, const uint8_t key[UPL_HASH], const char *request_auth, unsigned status,
                  const char *body_hash, const char *auth)
{
    char s[12], want[UPL_HEX + 1u];
    uint8_t m[UPL_HASH];
    if (strlen(auth) != UPL_HEX) return false;
    snprintf(s, sizeof s, "%u", status);
    const char *const l[] = { "OG1-REP", request_auth, s, body_hash };
    upl_mac(sha, key, l, 4, m);
    upl_hex(m, sizeof m, want);
    return upl_same(want, auth, UPL_HEX);
}

void upl_session_key(upl_sha256_fn sha, const uint8_t key[UPL_HASH], const char *unit_nonce, const char *server_nonce,
                     uint8_t out[UPL_HASH])
{
    const char *const l[] = { "OG1-SES", unit_nonce, server_nonce };
    upl_mac(sha, key, l, 3, out);
}

bool upl_same(const void *a, const void *b, size_t n)
{
    const volatile uint8_t *x = a, *y = b;
    uint8_t d = 0;
    for (size_t i = 0; i < n; i++) d |= (uint8_t)(x[i] ^ y[i]);
    return d == 0;
}
