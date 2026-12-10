/*
 * A minimal DNS client's messages: one A-record query and its answer
 * (RFC 1035, sections 4.1 and 4.1.4 for name compression). Used by the
 * NTRIP client over the W5500's own sockets, which have no resolver
 * (plans/ntrip-client.md, Phase 3). Platform-free: the app sends the query
 * on a UDP socket to the configured server's port 53 and hands the reply
 * back. Host test: firmware/tools/test_dns_query.c.
 */
#ifndef DNS_QUERY_H
#define DNS_QUERY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define DNS_PORT        53u
#define DNS_NAME_MAX    253u  /* a full name without the trailing dot   */
#define DNS_QUERY_MAX   (12u + DNS_NAME_MAX + 2u + 4u)
#define DNS_REPLY_MAX   512u  /* the classic UDP limit (RFC 1035, 4.2.1) */

typedef enum {
    DNS_OK = 0,
    DNS_E_FORMAT   = -1,  /* not a reply to our query, or malformed      */
    DNS_E_NXDOMAIN = -2,  /* the name does not exist (RCODE 3)          */
    DNS_E_SERVER   = -3,  /* another RCODE (server failure, refused)    */
    DNS_E_NO_A     = -4,  /* the name exists, no A record in the answer */
    DNS_E_TRUNC    = -5,  /* TC set and no A record in what came        */
} dns_rc_t;

/* "a.b.c.d" with each part 0-255, nothing else. */
bool dns_parse_ipv4(const char *s, uint8_t ip[4]);

/* A standard recursive query for name's A record (IN) with transaction id
 * id into buf. Returns its length, or 0 if the name is empty, too long,
 * has an empty or 64+ character label, or buf is too small. */
size_t dns_build_a_query(uint8_t *buf, size_t cap, uint16_t id, const char *name);

/* The first A record (IN, 4 bytes) of the answer section of reply msg to
 * the query with id; CNAMEs before it are skipped. The question is not
 * compared with the name: the id ties the reply to the query. */
dns_rc_t dns_parse_a_reply(const uint8_t *msg, size_t len, uint16_t id, uint8_t ip[4]);

const char *dns_rc_name(dns_rc_t rc);

#endif /* DNS_QUERY_H */
