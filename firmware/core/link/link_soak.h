/* Phase 0 soak traffic for the link (plans/coprocessor-split.md,
 * "Verification" 1): a generator and a checker of numbered test messages
 * whose length and bytes follow from their number, so the receiver checks
 * every byte without a copy of what was sent. Used by the host test and by
 * both bench firmwares. Platform-free C11.
 */
#ifndef LINK_SOAK_H
#define LINK_SOAK_H

#include <stdbool.h>
#include <stdint.h>

#include "link.h"
#include "link_msg.h"

/* A paced sender of test messages on one reliable stream and as datagrams. */
typedef struct {
    uint32_t rel_rate;     /* bytes/s on the reliable stream, 0 = off          */
    uint32_t dg_rate_hz;   /* datagrams/s, 0 = off                             */
    uint16_t max_len;      /* longest test message (<= LINK_MSG_MAX)           */
    uint8_t  stream;
    uint32_t rel_seq;
    uint32_t dg_seq;
    int64_t  rel_tokens;   /* bytes the pace allows now                        */
    uint64_t last_us;
    uint64_t dg_next_us;
    uint32_t rel_sent_bytes;
    uint32_t rel_blocked;  /* times link_send() refused (window, credit)       */
    uint32_t dg_refused;
} link_soak_tx_t;

typedef struct {
    uint32_t rel_next;
    uint32_t dg_next;
    bool     dg_started;
    link_test_report_t r;
} link_soak_rx_t;

void link_soak_tx_init(link_soak_tx_t *t, uint8_t stream, uint32_t rel_rate,
                       uint32_t dg_rate_hz, uint16_t max_len);

/* Sends what the pace allows. Call from the main loop. */
void link_soak_tx_poll(link_soak_tx_t *t, link_t *l, uint64_t now_us);

/* Both ends restart their sequence at a new peer session. */
void link_soak_tx_reset(link_soak_tx_t *t);
void link_soak_rx_reset(link_soak_rx_t *r);

/* Checks a LINK_MSG_TEST_DATA message. */
void link_soak_rx_msg(link_soak_rx_t *r, const link_msg_t *m);

/* The test message number seq: its length (<= max_len) and its bytes. */
uint16_t link_soak_make(uint32_t seq, uint16_t max_len, uint8_t *buf);

#endif
