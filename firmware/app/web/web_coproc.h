/*
 * web.c's additions for the network coprocessor (built with WEB_COPROC=1 in
 * firmware/coproc_pico; plans/coprocessor-split.md, Phase 1). There the
 * documents are copies from the main unit (web_set_doc() as usual) and a
 * POST is answered by the main unit over the link, some milliseconds later.
 */
#ifndef WEB_COPROC_H
#define WEB_COPROC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "web/web.h"

/* Called (lwIP context) each time a page fetches doc: the coprocessor asks
 * the main unit to keep it fresh. Must only set a flag. */
void web_set_doc_hook(void (*fn)(web_doc_t doc));

/* A POST's URI and body (lwIP context; both stay valid until
 * web_post_reply()). Must only note them for the main loop. One POST at a
 * time: others get 400 until the reply. */
typedef void (*web_post_async_fn)(const char *uri, const char *body, size_t len);
void web_set_post_async(web_post_async_fn fn);

/* The reply (JSON, at most 256 bytes) for the POST waiting. Main loop. */
void web_post_reply(const char *json, size_t len);

/* A POST waits for its reply. */
bool web_post_waiting(void);

/* An upload passed on elsewhere (Phase 4: the main unit's UF2, POST uri):
 * the body is handed to data() (lwIP context) with the TCP window opened
 * only by web_upload_recved() (main loop) as the bytes leave; finished()
 * (lwIP context) when httpd is done with it, the reply then following by
 * web_post_reply() as for a forwarded POST. begin() false: 400. */
typedef struct {
    bool (*begin)(void *conn, int content_len);
    void (*data)(void *conn, const void *d, size_t n);
    void (*finished)(void *conn);
} web_upload_fwd_t;
void web_set_upload_fwd(const char *uri, const web_upload_fwd_t *f);
void web_upload_recved(void *conn, uint32_t n);

#endif
