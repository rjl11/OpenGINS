#include "dns_query.h"

#include <string.h>

#define HDR_LEN     12u
#define TYPE_A      1u
#define CLASS_IN    1u
#define RCODE_NXDOMAIN 3u

static uint16_t be16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }

bool dns_parse_ipv4(const char *s, uint8_t ip[4])
{
    if (s == NULL) return false;
    for (int i = 0; i < 4; i++) {
        unsigned v = 0, digits = 0;
        while (*s >= '0' && *s <= '9') {
            v = v * 10u + (unsigned)(*s - '0');
            if (++digits > 3 || v > 255u) return false;
            s++;
        }
        if (digits == 0) return false;
        ip[i] = (uint8_t)v;
        if (i < 3) {
            if (*s != '.') return false;
            s++;
        }
    }
    return *s == '\0';
}

size_t dns_build_a_query(uint8_t *buf, size_t cap, uint16_t id, const char *name)
{
    size_t nlen = name != NULL ? strlen(name) : 0;
    if (nlen > 0 && name[nlen - 1] == '.') nlen--; /* a fully qualified name */
    if (nlen == 0 || nlen > DNS_NAME_MAX || name[nlen - 1] == '.') return 0;
    const size_t total = HDR_LEN + nlen + 2u + 4u; /* first length byte, root byte, type, class */
    if (cap < total) return 0;

    memset(buf, 0, HDR_LEN);
    buf[0] = (uint8_t)(id >> 8);
    buf[1] = (uint8_t)id;
    buf[2] = 0x01; /* RD: recursion desired */
    buf[5] = 1;    /* QDCOUNT */

    size_t o = HDR_LEN;
    size_t i = 0;
    while (i < nlen) {
        size_t j = i;
        while (j < nlen && name[j] != '.') j++;
        const size_t lab = j - i;
        if (lab == 0 || lab > 63u) return 0;
        buf[o++] = (uint8_t)lab;
        memcpy(buf + o, name + i, lab);
        o += lab;
        i = j + 1; /* past the dot (or the end) */
    }
    buf[o++] = 0;
    buf[o++] = 0;
    buf[o++] = TYPE_A;
    buf[o++] = 0;
    buf[o++] = CLASS_IN;
    return o;
}

/* Past a name at msg[o]: labels ending in a zero byte or a compression
 * pointer. Returns the offset after it, or 0 if it runs out or is bad. */
static size_t skip_name(const uint8_t *msg, size_t len, size_t o)
{
    for (unsigned n = 0; n < 128u; n++) {
        if (o >= len) return 0;
        const uint8_t b = msg[o];
        if (b == 0) return o + 1u;
        if ((b & 0xC0u) == 0xC0u) return o + 2u <= len ? o + 2u : 0; /* pointer: the name ends here */
        if (b & 0xC0u) return 0; /* 0x40 / 0x80: reserved label types */
        o += 1u + b;
    }
    return 0;
}

dns_rc_t dns_parse_a_reply(const uint8_t *msg, size_t len, uint16_t id, uint8_t ip[4])
{
    if (msg == NULL || len < HDR_LEN) return DNS_E_FORMAT;
    if (be16(msg) != id) return DNS_E_FORMAT;
    if (!(msg[2] & 0x80u)) return DNS_E_FORMAT;          /* QR: not a response */
    if (((msg[2] >> 3) & 0x0Fu) != 0) return DNS_E_FORMAT; /* opcode QUERY only */
    const unsigned rcode = msg[3] & 0x0Fu;
    if (rcode == RCODE_NXDOMAIN) return DNS_E_NXDOMAIN;
    if (rcode != 0) return DNS_E_SERVER;
    const bool tc = (msg[2] & 0x02u) != 0;
    const unsigned qd = be16(msg + 4), an = be16(msg + 6);

    size_t o = HDR_LEN;
    for (unsigned q = 0; q < qd; q++) {
        o = skip_name(msg, len, o);
        if (o == 0 || o + 4u > len) return tc ? DNS_E_TRUNC : DNS_E_FORMAT;
        o += 4u; /* QTYPE, QCLASS */
    }
    for (unsigned a = 0; a < an; a++) {
        o = skip_name(msg, len, o);
        if (o == 0 || o + 10u > len) return tc ? DNS_E_TRUNC : DNS_E_FORMAT;
        const uint16_t type = be16(msg + o), cls = be16(msg + o + 2u), rdlen = be16(msg + o + 8u);
        o += 10u;
        if (o + rdlen > len) return tc ? DNS_E_TRUNC : DNS_E_FORMAT;
        if (type == TYPE_A && cls == CLASS_IN && rdlen == 4u) {
            memcpy(ip, msg + o, 4);
            return DNS_OK;
        }
        o += rdlen; /* a CNAME or anything else */
    }
    return tc ? DNS_E_TRUNC : DNS_E_NO_A;
}

const char *dns_rc_name(dns_rc_t rc)
{
    switch (rc) {
    case DNS_OK:         return "ok";
    case DNS_E_FORMAT:   return "bad reply";
    case DNS_E_NXDOMAIN: return "no such name";
    case DNS_E_SERVER:   return "server error";
    case DNS_E_NO_A:     return "no IPv4 address";
    case DNS_E_TRUNC:    return "reply truncated";
    default:             return "?";
    }
}
