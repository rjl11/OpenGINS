/*
 * web.h on the main unit of the split (plans/coprocessor-split.md, Phase 1):
 * the network coprocessor serves the pages, and this file is its end of the
 * link. Built for APP_ROLE=main in place of web.c.
 *
 * - Documents: none is kept here (Phase 5 RAM trim). A document goes
 *   (LINK_MSG_DOC in pieces on the DOC stream) when a page asked for it
 *   within the last DOC_WANTED_US (DOC_GET), or when the coprocessor doesn't
 *   have it yet this session, and the coprocessor serves its copy. The one
 *   WEB_DOC_MAX buffer is both web_json_scratch() and the transfer buffer:
 *   web_doc_begin() lets a builder in only while no transfer is running and
 *   the document is wanted, and web_set_doc() starts the transfer from it.
 *   A document that changed while it couldn't go is out of date, and its
 *   source (web_set_doc_source()) builds it again when it can.
 * - POST: the body comes as SETTINGS_POST pieces; the handler runs in the
 *   main loop (as on the plain Pico 2 before) and its reply goes back as
 *   POST_REPLY.
 * - The network settings (web_config_t) go as SETTINGS_NET at every new
 *   session; web_get_info() is the coprocessor's CO_STATUS.
 * - web_poll() runs the link (link_main.h). The other services' messages
 *   (NTRIP, Bluetooth, UDP: svc_link.c) pass through here.
 */
#include <stdio.h>
#include <string.h>

#include "link_blob.h"
#include "link_main.h"
#include "link_msg.h"
#include "pico/time.h"
#include "app_config.h"
#include "svc_link.h"
#if APP_OTA
#include "ota_link.h"
#endif
#include "web/web.h"
#include "web/web_link.h"

#define DOC_WANTED_US  5000000u
#define CO_STATUS_MAX_AGE_US 3000000u
#define POST_REPLY_MAX 256u
#define POST_URI_MAX   32u

static web_config_t s_cfg;
static bool s_started;
static web_post_fn s_post_fn;

static bool s_doc_dirty[WEB_DOC_COUNT];      /* the coprocessor's copy is out of date */
static bool s_doc_sent[WEB_DOC_COUNT];       /* this session */
static uint64_t s_doc_wanted_until[WEB_DOC_COUNT];
static void (*s_doc_source[WEB_DOC_COUNT])(void);
static char s_doc_tx_buf[WEB_DOC_MAX];       /* the scratch and the transfer */
static bool s_doc_tx_busy;
static link_blob_tx_t s_doc_tx;
static uint32_t s_docs_sent;

static uint8_t s_post_buf[POST_URI_MAX + 1u + WEB_POST_MAX + 1u];
static link_blob_rx_t s_post_rx;
static bool s_post_pending;
static uint8_t s_post_id;
static uint8_t s_reply[1u + POST_REPLY_MAX];
static uint16_t s_reply_len;                   /* 0: none waiting to go */
static uint32_t s_posts;

static link_co_net_t s_co;
static uint64_t s_co_at;
static bool s_co_valid;
static bool s_net_due;

static void on_msg(void *ctx, const link_msg_t *m)
{
    (void)ctx;
#if APP_OTA
    if (m->type == LINK_MSG_OTA_BEGIN || m->type == LINK_MSG_OTA_DATA || m->type == LINK_MSG_OTA_END) {
        ota_link_on_msg(m); /* frozen: whatever the coprocessor's message set */
        return;
    }
#endif
    if (!link_proto_match(link_main_link())) {
        return; /* another message set: only the update gets through */
    }
    switch (m->type) {
    case LINK_MSG_DOC_GET:
        if (m->len >= 1 && m->data[0] < WEB_DOC_COUNT) {
            unsigned d = m->data[0];
            if ((int64_t)(s_doc_wanted_until[d] - m->rx_us) <= 0) {
                s_doc_dirty[d] = true; /* newly wanted: a fresh copy at once */
            }
            s_doc_wanted_until[d] = m->rx_us + DOC_WANTED_US;
        }
        break;
    case LINK_MSG_SETTINGS_POST:
        if (s_post_pending) {
            break; /* one at a time; the coprocessor waits for the reply */
        }
        if (link_blob_rx_piece(&s_post_rx, m->data, m->len) == 1) {
            s_post_buf[s_post_rx.total] = 0;
            s_post_id = s_post_rx.id;
            s_post_pending = true;
        }
        break;
    case LINK_MSG_CO_STATUS:
        if (m->len == sizeof s_co) {
            memcpy(&s_co, m->data, sizeof s_co);
            s_co.ssid[sizeof s_co.ssid - 1u] = 0;
            s_co_at = m->rx_us;
            s_co_valid = true;
        }
        break;
    default:
        svc_link_on_msg(m);
        break;
    }
}

static void on_event(void *ctx, link_event_t ev)
{
    (void)ctx;
    if (ev != LINK_EV_PEER_NEW) {
        return;
    }
    link_blob_tx_cancel(&s_doc_tx);
    s_doc_tx_busy = false;
    for (int d = 0; d < WEB_DOC_COUNT; d++) {
        s_doc_sent[d] = false;
        s_doc_dirty[d] = true;
    }
    link_blob_rx_init(&s_post_rx, s_post_buf, (uint16_t)(sizeof s_post_buf - 1u));
    s_post_pending = false;
    s_reply_len = 0;
    s_co_valid = false;
    s_net_due = true;
    svc_link_on_peer_new();
#if APP_OTA
    ota_link_on_peer_new();
#endif
}

bool web_init(const web_config_t *cfg)
{
    s_cfg = *cfg;
    link_blob_rx_init(&s_post_rx, s_post_buf, (uint16_t)(sizeof s_post_buf - 1u));
    for (int d = 0; d < WEB_DOC_COUNT; d++) {
        s_doc_dirty[d] = true;
    }
    s_started = link_main_init(on_msg, on_event, NULL);
    printf("[web] pages on the network coprocessor, link %s\n", s_started ? "started" : "FAILED");
    return s_started;
}

static void copy_str(char *dst, size_t cap, const char *src)
{
    memset(dst, 0, cap);
    if (src) {
        strncpy(dst, src, cap - 1u);
    }
}

static void send_net(link_t *l)
{
    link_settings_net_t n;
    memset(&n, 0, sizeof n);
    n.wifi_mode = (uint8_t)s_cfg.mode;
    n.ap_fallback_s = (uint16_t)s_cfg.ap_fallback_s;
    n.console_port = s_cfg.console_port;
    copy_str(n.ssid, sizeof n.ssid, s_cfg.ssid);
    copy_str(n.password, sizeof n.password, s_cfg.password);
    copy_str(n.ap_ssid, sizeof n.ap_ssid, s_cfg.ap_ssid);
    copy_str(n.hostname, sizeof n.hostname, s_cfg.hostname);
    if (link_send(l, LINK_ST_CONTROL, LINK_MSG_SETTINGS_NET, &n, sizeof n)) {
        s_net_due = false;
    }
}

static bool doc_wanted(unsigned d, uint64_t now)
{
    return (int64_t)(s_doc_wanted_until[d] - now) > 0 || !s_doc_sent[d];
}

/* The transfer buffer is free and the link can take a document. */
static bool doc_slot_free(void)
{
    return s_started && !s_doc_tx_busy && link_ready(link_main_link()) &&
           link_proto_match(link_main_link());
}

static void docs_poll(link_t *l, uint64_t now)
{
    if (s_doc_tx_busy) {
        if (!link_blob_tx_poll(&s_doc_tx, l)) {
            return; /* still sending */
        }
        s_doc_tx_busy = false;
    }
    for (unsigned d = 0; d < WEB_DOC_COUNT; d++) {
        if (s_doc_dirty[d] && doc_wanted(d, now) && s_doc_source[d] != NULL) {
            s_doc_dirty[d] = false; /* set again if the build can't go */
            s_doc_source[d]();      /* builds, then web_set_doc() starts it */
            return;
        }
    }
}

static void post_poll(link_t *l)
{
    if (s_post_pending && s_reply_len == 0) {
        const char *uri = (const char *)s_post_buf;
        size_t ulen = strnlen(uri, s_post_rx.total);
        size_t rlen = 0;
        s_reply[0] = s_post_id;
        if (ulen >= s_post_rx.total || s_post_fn == NULL) {
            static const char k_bad[] = "{\"ok\":false,\"error\":\"bad request over the link\"}";
            memcpy(s_reply + 1, k_bad, sizeof k_bad - 1u);
            rlen = sizeof k_bad - 1u;
        } else {
            const char *body = uri + ulen + 1u;
            size_t blen = s_post_rx.total - ulen - 1u;
            s_post_fn(uri, body, blen, (char *)s_reply + 1, POST_REPLY_MAX, &rlen);
        }
        s_reply_len = (uint16_t)(1u + (rlen > POST_REPLY_MAX ? POST_REPLY_MAX : rlen));
        s_posts++;
    }
    if (s_reply_len > 0 && link_send(l, LINK_ST_CONTROL, LINK_MSG_POST_REPLY, s_reply, s_reply_len)) {
        s_reply_len = 0;
        s_post_pending = false;
    }
}

void web_poll(uint64_t now)
{
    if (!s_started) {
        return;
    }
    link_t *l = link_main_link();
    if (link_ready(l)) {
        if (s_net_due) {
            send_net(l);
        }
        post_poll(l);
        docs_poll(l, now);
    }
    svc_link_poll(l, now);
#if APP_OTA
    ota_link_poll(l);
#endif
    link_main_poll(now);
}

/* The transfer buffer: write into it only after web_doc_begin() said yes. */
char *web_json_scratch(void) { return s_doc_tx_buf; }

bool web_doc_begin(web_doc_t doc)
{
    if ((unsigned)doc >= WEB_DOC_COUNT) {
        return false;
    }
    if (doc_slot_free() && doc_wanted(doc, time_us_64())) {
        return true;
    }
    s_doc_dirty[doc] = true; /* the source builds it when it can go */
    return false;
}

void web_set_doc_source(web_doc_t doc, void (*build)(void))
{
    if ((unsigned)doc < WEB_DOC_COUNT) {
        s_doc_source[doc] = build;
    }
}

void web_set_doc(web_doc_t doc, const char *json, size_t len)
{
    if ((unsigned)doc >= WEB_DOC_COUNT) {
        return;
    }
    if (len > WEB_DOC_MAX) {
        static const char k_err[] = "{\"error\":\"JSON longer than WEB_DOC_MAX\"}";
        json = k_err;
        len = sizeof k_err - 1u;
    }
    if (!doc_slot_free()) {
        s_doc_dirty[doc] = true; /* the scratch is in flight: never copy over it */
        return;
    }
    if (json != s_doc_tx_buf) {
        memmove(s_doc_tx_buf, json, len);
    }
    link_blob_tx_start(&s_doc_tx, LINK_MSG_DOC, LINK_ST_DOC, (uint8_t)doc, s_doc_tx_buf, (uint16_t)len);
    s_doc_tx_busy = true;
    s_doc_dirty[doc] = false;
    s_doc_sent[doc] = true;
    s_docs_sent++;
    link_blob_tx_poll(&s_doc_tx, link_main_link());
}

void web_set_post_handler(web_post_fn fn) { s_post_fn = fn; }

/* The POST handler runs in the main loop here: nothing to lock. */
void web_locked(void (*fn)(void *), void *arg) { fn(arg); }

static bool co_fresh(void)
{
    return s_co_valid && link_peer_up(link_main_link(), time_us_64()) &&
           time_us_64() - s_co_at < CO_STATUS_MAX_AGE_US;
}

void web_get_info(web_info_t *out)
{
    memset(out, 0, sizeof *out);
    if (!co_fresh()) {
        out->state = WEB_WIFI_OFF;
        return;
    }
    out->state = (web_wifi_state_t)s_co.wifi_state;
    out->link_status = s_co.link_status;
    out->ip = s_co.ip;
    out->rssi_dbm = s_co.rssi_dbm;
    out->ap_clients = s_co.ap_clients;
    out->joins = s_co.joins;
    out->drops = s_co.drops;
    out->retry_in_s = s_co.retry_in_s;
    out->http_busy = s_co.http_busy;
}

const char *web_state_name(web_wifi_state_t s)
{
    switch (s) {
    case WEB_WIFI_OFF:        return "off";
    case WEB_WIFI_JOINING:    return "joining";
    case WEB_WIFI_UP:         return "up";
    case WEB_WIFI_WAIT_RETRY: return "retry";
    case WEB_WIFI_AP:         return "ap";
    default:                  return "?";
    }
}

const char *web_ssid(void)
{
    return co_fresh() ? s_co.ssid : (s_cfg.ssid ? s_cfg.ssid : "");
}

void web_link_get_status(web_link_status_t *s, uint64_t now_us)
{
    link_main_status_t ms;
    link_main_get_status(&ms, now_us);
    const link_t *l = link_main_link();
    const link_hello_t *h = link_peer_hello(l);
    s->up = ms.up;
    s->proto_match = ms.proto_match;
    s->co_fw = h ? h->fw : "";
    s->co_resets = ms.co_resets;
    s->sessions = l->st.peer_new;
    s->docs_sent = s_docs_sent;
    s->posts = s_posts;
    s->co_post_timeouts = s_co_valid ? s_co.post_timeouts : 0;
    s->rx_crc_err = l->st.rx_crc_err;
    s->tx_retx_frames = l->st.tx_retx_frames;
    s->tx_wire_bytes = l->st.tx_wire_bytes;
    s->rx_wire_bytes = l->st.rx_wire_bytes;
}
