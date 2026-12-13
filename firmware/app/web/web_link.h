/*
 * The main unit's view of the network coprocessor (web_link.c, APP_ROLE=main),
 * for the USB status and /status.json. web.h covers the rest.
 */
#ifndef WEB_LINK_H
#define WEB_LINK_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool        up;
    bool        proto_match;
    const char *co_fw;          /* "" before the coprocessor's HELLO */
    uint32_t    co_resets;      /* by the link's watchdog             */
    uint32_t    sessions;       /* coprocessor sessions seen          */
    uint32_t    docs_sent;
    uint32_t    posts;
    uint32_t    co_post_timeouts;
    uint32_t    rx_crc_err;
    uint32_t    tx_retx_frames;
    uint32_t    tx_wire_bytes;
    uint32_t    rx_wire_bytes;
} web_link_status_t;

void web_link_get_status(web_link_status_t *s, uint64_t now_us);

#endif
