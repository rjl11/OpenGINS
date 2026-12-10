/*
 * Host test for core/dns_query.c (the A-record query and reply of the NTRIP
 * client over the W5500's own sockets).
 *
 *   gcc -O2 -Wall -Wextra -I firmware/core firmware/tools/test_dns_query.c firmware/core/dns_query.c -o temp/test_dns_query && temp/test_dns_query
 */
#include <stdio.h>
#include <string.h>

#include "dns_query.h"

static int s_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

static void test_ipv4(void)
{
    uint8_t ip[4];
    CHECK(dns_parse_ipv4("192.168.5.1", ip) && ip[0] == 192 && ip[1] == 168 && ip[2] == 5 && ip[3] == 1);
    CHECK(dns_parse_ipv4("0.0.0.0", ip) && ip[0] == 0 && ip[3] == 0);
    CHECK(dns_parse_ipv4("255.255.255.255", ip) && ip[3] == 255);
    CHECK(!dns_parse_ipv4("256.1.1.1", ip));
    CHECK(!dns_parse_ipv4("1.2.3", ip));
    CHECK(!dns_parse_ipv4("1.2.3.4.", ip));
    CHECK(!dns_parse_ipv4("1.2.3.4.5", ip));
    CHECK(!dns_parse_ipv4("1..3.4", ip));
    CHECK(!dns_parse_ipv4("0001.2.3.4", ip));
    CHECK(!dns_parse_ipv4("rtk2go.com", ip));
    CHECK(!dns_parse_ipv4("1.2.3.4a", ip));
    CHECK(!dns_parse_ipv4("", ip));
    CHECK(!dns_parse_ipv4(NULL, ip));
}

static void test_query(void)
{
    uint8_t q[DNS_QUERY_MAX];
    size_t n = dns_build_a_query(q, sizeof q, 0x1234, "rtk2go.com");
    const uint8_t want[] = {
        0x12, 0x34, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        6, 'r', 't', 'k', '2', 'g', 'o', 3, 'c', 'o', 'm', 0,
        0x00, 0x01, 0x00, 0x01,
    };
    CHECK(n == sizeof want && memcmp(q, want, n) == 0);
    /* A trailing dot is the same name. */
    CHECK(dns_build_a_query(q, sizeof q, 0x1234, "rtk2go.com.") == sizeof want && memcmp(q, want, n) == 0);
    /* A single label. */
    CHECK(dns_build_a_query(q, sizeof q, 1, "rock") == 12u + 6u + 4u);
    /* Refused: empty, empty labels, a 64-character label, too small a buffer. */
    CHECK(dns_build_a_query(q, sizeof q, 1, "") == 0);
    CHECK(dns_build_a_query(q, sizeof q, 1, ".") == 0);
    CHECK(dns_build_a_query(q, sizeof q, 1, "a..b") == 0);
    CHECK(dns_build_a_query(q, sizeof q, 1, ".a") == 0);
    CHECK(dns_build_a_query(q, sizeof q, 1, "a..") == 0);
    CHECK(dns_build_a_query(q, sizeof q, 1, NULL) == 0);
    char lab[80];
    memset(lab, 'x', 64);
    strcpy(lab + 64, ".com");
    CHECK(dns_build_a_query(q, sizeof q, 1, lab) == 0);
    strcpy(lab + 63, ".com"); /* 63 characters: allowed */
    CHECK(dns_build_a_query(q, sizeof q, 1, lab) > 0);
    CHECK(dns_build_a_query(q, sizeof want - 1, 0x1234, "rtk2go.com") == 0);
    CHECK(dns_build_a_query(q, sizeof want, 0x1234, "rtk2go.com") == sizeof want);
    /* The longest name: 253 characters in labels of 63. */
    char longname[300];
    size_t o = 0;
    for (int k = 0; k < 4; k++) {
        size_t l = k < 3 ? 63 : 61;
        memset(longname + o, 'a', l);
        o += l;
        if (k < 3) longname[o++] = '.';
    }
    longname[o] = '\0';
    CHECK(o == DNS_NAME_MAX);
    CHECK(dns_build_a_query(q, sizeof q, 1, longname) == DNS_QUERY_MAX);
    longname[o] = 'a';
    longname[o + 1] = '\0';
    CHECK(dns_build_a_query(q, sizeof q, 1, longname) == 0);
}

/* A reply to "caster.example.net": a CNAME to "ntrip.example.net", then
 * its A record, both names compressed against the question. */
static const uint8_t k_reply[] = {
    0xBE, 0xEF, 0x81, 0x80, 0x00, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00,
    /* question at 12: caster.example.net A IN */
    6, 'c', 'a', 's', 't', 'e', 'r', 7, 'e', 'x', 'a', 'm', 'p', 'l', 'e', 3, 'n', 'e', 't', 0,
    0x00, 0x01, 0x00, 0x01,
    /* answer 1: pointer to 12, CNAME IN, TTL 300, rdlen 8: "ntrip" + pointer to example.net (offset 19) */
    0xC0, 0x0C, 0x00, 0x05, 0x00, 0x01, 0x00, 0x00, 0x01, 0x2C, 0x00, 0x08,
    5, 'n', 't', 'r', 'i', 'p', 0xC0, 0x13,
    /* answer 2: pointer to the CNAME's target, A IN, TTL 60, 3.23.52.207 */
    0xC0, 0x30, 0x00, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x3C, 0x00, 0x04,
    3, 23, 52, 207,
};

static void test_reply(void)
{
    uint8_t ip[4] = { 0 };
    uint8_t m[sizeof k_reply];
    CHECK(dns_parse_a_reply(k_reply, sizeof k_reply, 0xBEEF, ip) == DNS_OK);
    CHECK(ip[0] == 3 && ip[1] == 23 && ip[2] == 52 && ip[3] == 207);

    /* Wrong id, not a response, too short, cut anywhere. */
    CHECK(dns_parse_a_reply(k_reply, sizeof k_reply, 0xBEEE, ip) == DNS_E_FORMAT);
    memcpy(m, k_reply, sizeof m);
    m[2] &= 0x7F;
    CHECK(dns_parse_a_reply(m, sizeof m, 0xBEEF, ip) == DNS_E_FORMAT);
    CHECK(dns_parse_a_reply(k_reply, 11, 0xBEEF, ip) == DNS_E_FORMAT);
    for (size_t cut = 12; cut < sizeof k_reply; cut++) {
        CHECK(dns_parse_a_reply(k_reply, cut, 0xBEEF, ip) == DNS_E_FORMAT);
    }

    /* RCODEs. */
    memcpy(m, k_reply, sizeof m);
    m[3] = 0x83;
    CHECK(dns_parse_a_reply(m, sizeof m, 0xBEEF, ip) == DNS_E_NXDOMAIN);
    m[3] = 0x82;
    CHECK(dns_parse_a_reply(m, sizeof m, 0xBEEF, ip) == DNS_E_SERVER);
    m[3] = 0x85;
    CHECK(dns_parse_a_reply(m, sizeof m, 0xBEEF, ip) == DNS_E_SERVER);

    /* Only the CNAME: no A record; truncated: TRUNC. */
    memcpy(m, k_reply, sizeof m);
    m[7] = 1;
    CHECK(dns_parse_a_reply(m, sizeof m, 0xBEEF, ip) == DNS_E_NO_A);
    m[2] |= 0x02;
    CHECK(dns_parse_a_reply(m, sizeof m, 0xBEEF, ip) == DNS_E_TRUNC);
    memcpy(m, k_reply, sizeof m);
    m[2] |= 0x02;
    CHECK(dns_parse_a_reply(m, sizeof k_reply - 4, 0xBEEF, ip) == DNS_E_TRUNC);
    /* TC set, but the A record came whole: taken. */
    CHECK(dns_parse_a_reply(m, sizeof m, 0xBEEF, ip) == DNS_OK);

    /* An A record of the wrong length is skipped, not copied. */
    memcpy(m, k_reply, sizeof m);
    m[sizeof m - 5] = 3; /* rdlen 4 -> 3 */
    CHECK(dns_parse_a_reply(m, sizeof m, 0xBEEF, ip) == DNS_E_NO_A);

    /* A reserved label type, and a label running past the end. */
    memcpy(m, k_reply, sizeof m);
    m[12] = 0x46;
    CHECK(dns_parse_a_reply(m, sizeof m, 0xBEEF, ip) == DNS_E_FORMAT);
    m[12] = 63;
    CHECK(dns_parse_a_reply(m, 40, 0xBEEF, ip) == DNS_E_FORMAT);

    /* No question section at all (allowed), one A answer with a full name. */
    const uint8_t bare[] = {
        0x00, 0x07, 0x84, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00,
        4, 'r', 'o', 'c', 'k', 0, 0x00, 0x01, 0x00, 0x01, 0, 0, 0, 10, 0x00, 0x04, 192, 168, 1, 7,
    };
    CHECK(dns_parse_a_reply(bare, sizeof bare, 7, ip) == DNS_OK && ip[0] == 192 && ip[3] == 7);
    /* A class other than IN is skipped. */
    memcpy(m, bare, sizeof bare);
    m[21] = 3;
    CHECK(dns_parse_a_reply(m, sizeof bare, 7, ip) == DNS_E_NO_A);

    /* The query round trip: our own query, turned into an empty answer. */
    uint8_t q[DNS_QUERY_MAX];
    size_t n = dns_build_a_query(q, sizeof q, 0x55AA, "base.local");
    q[2] |= 0x80;
    CHECK(dns_parse_a_reply(q, n, 0x55AA, ip) == DNS_E_NO_A);

    CHECK(strcmp(dns_rc_name(DNS_E_NXDOMAIN), "no such name") == 0);
}

int main(void)
{
    test_ipv4();
    test_query();
    test_reply();
    if (s_fail) {
        printf("test_dns_query: %d failure(s)\n", s_fail);
        return 1;
    }
    printf("test_dns_query: ok\n");
    return 0;
}
