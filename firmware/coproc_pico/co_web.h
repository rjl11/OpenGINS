/*
 * The coprocessor's web service, Phase 1 (plans/coprocessor-split.md): Wi-Fi
 * station / AP and the pages from app/web/web.c (built with WEB_COPROC),
 * the documents from the main unit over the link, POSTs forwarded to it,
 * the network settings cached in this board's flash, and CO_STATUS.
 *
 * - Documents: a page fetching one sends DOC_GET (at most once a second per
 *   document); the main unit then sends it whenever it changes for the next
 *   5 s. Without the main unit for MAIN_SILENT_US, /status.json says so.
 * - POST: the body goes as SETTINGS_POST; the browser waits until the
 *   main unit's POST_REPLY, or POST_TIMEOUT_US.
 * - SETTINGS_NET: kept in flash; when it differs from what this boot runs,
 *   the coprocessor saves it and restarts (the main unit's copy wins).
 */
#ifndef CO_WEB_H
#define CO_WEB_H

#include <stdbool.h>
#include <stdint.h>

#include "link.h"

typedef struct {
    bool     web_ok;
    bool     from_flash;       /* the network settings came from the cache */
    uint8_t  main_docs;        /* bit per document received this session */
    uint32_t docs_rx;
    uint32_t doc_gets;
    uint32_t posts;
    uint32_t post_timeouts;
    uint32_t net_saves;
} co_web_status_t;

/* Starts Wi-Fi and httpd (blocks a few hundred ms: call before the link). */
void co_web_init(void);

/* Messages and events from the link (link_co.c's callbacks pass them on). */
void co_web_on_msg(const link_msg_t *m);
void co_web_on_peer_new(void);

void co_web_poll(link_t *l, uint64_t now_us);

void co_web_get_status(co_web_status_t *s);

#endif
