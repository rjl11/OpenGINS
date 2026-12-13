#include "co_web.h"

#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "flash_rec.h"
#include "hardware/watchdog.h"
#include "link_blob.h"
#include "link_msg.h"
#include "pico/time.h"
#include "web/web.h"
#include "web/web_coproc.h"

#define DOC_GET_GAP_US    1000000u
#define POST_TIMEOUT_US   3000000u
#define MAIN_SILENT_US    3000000u
#define STATUS_PERIOD_US  1000000u
#define REBOOT_DELAY_US   500000u
#define NET_MAGIC         0x4E455443u /* "NETC" */
#define NET_VERSION       1u

static link_settings_net_t s_net;      /* what this boot runs */
static web_config_t s_cfg;
static flash_rec_t s_rec;
static co_web_status_t s_st;

/* Documents from the main unit, one assembly buffer each. */
static uint8_t s_doc_buf[WEB_DOC_COUNT][WEB_DOC_MAX];
static link_blob_rx_t s_doc_rx[WEB_DOC_COUNT];
static volatile uint8_t s_doc_asked;   /* bits, set by the page hook */
static uint64_t s_doc_get_at[WEB_DOC_COUNT];
static bool s_silent_doc;              /* /status.json says the main is silent */

/* The POST out with the main unit. */
static volatile bool s_post_new;
static const char *s_post_uri, *s_post_body;
static size_t s_post_len;
static uint8_t s_post_blob[32 + 1 + WEB_POST_MAX];
static link_blob_tx_t s_post_tx;
static uint8_t s_post_id;
static bool s_post_out;
static uint64_t s_post_at;

static uint64_t s_status_at;
static uint64_t s_reboot_at;

/* ---- lwIP context: flags only ----------------------------------------- */

static void doc_hook(web_doc_t doc) { s_doc_asked |= (uint8_t)(1u << doc); }

static void post_async(const char *uri, const char *body, size_t len)
{
    s_post_uri = uri;
    s_post_body = body;
    s_post_len = len;
    s_post_new = true;
}

/* ---- settings cache ------------------------------------------------------ */

static void defaults(link_settings_net_t *n)
{
    memset(n, 0, sizeof *n);
    n->wifi_mode = WEB_NET_AUTO;
    n->ap_fallback_s = APP_WIFI_AP_FALLBACK_S;
    strncpy(n->ssid, COPROC_WIFI_SSID, sizeof n->ssid - 1u);
    strncpy(n->password, COPROC_WIFI_PASSWORD, sizeof n->password - 1u);
    strncpy(n->ap_ssid, APP_WIFI_AP_SSID, sizeof n->ap_ssid - 1u);
    strncpy(n->hostname, APP_WEB_HOSTNAME, sizeof n->hostname - 1u);
}

static void terminate(link_settings_net_t *n)
{
    n->ssid[sizeof n->ssid - 1u] = 0;
    n->password[sizeof n->password - 1u] = 0;
    n->ap_ssid[sizeof n->ap_ssid - 1u] = 0;
    n->hostname[sizeof n->hostname - 1u] = 0;
}

void co_web_init(void)
{
    flash_rec_init(&s_rec, FLASH_REC_SETTINGS, NET_MAGIC, NET_VERSION, sizeof s_net);
    s_st.from_flash = flash_rec_load(&s_rec, &s_net);
    if (!s_st.from_flash) {
        defaults(&s_net);
    }
    terminate(&s_net);
    s_cfg = (web_config_t){
        .mode = (web_net_mode_t)s_net.wifi_mode,
        .ssid = s_net.ssid,
        .password = s_net.password,
        .ap_ssid = s_net.ap_ssid[0] ? s_net.ap_ssid : APP_WIFI_AP_SSID,
        .ap_fallback_s = s_net.ap_fallback_s,
        .hostname = s_net.hostname[0] ? s_net.hostname : APP_WEB_HOSTNAME,
        .console_port = s_net.console_port,
    };
    for (int d = 0; d < WEB_DOC_COUNT; d++) {
        link_blob_rx_init(&s_doc_rx[d], s_doc_buf[d], WEB_DOC_MAX);
    }
    web_set_doc_hook(doc_hook);
    web_set_post_async(post_async);
    printf("[co] network settings from %s: %s \"%s\"\n", s_st.from_flash ? "flash" : "build",
           s_cfg.mode == WEB_NET_AP ? "AP" : "station", s_cfg.ssid);
    s_st.web_ok = web_init(&s_cfg);
}

static void on_settings_net(const link_msg_t *m)
{
    if (m->len != sizeof(link_settings_net_t)) {
        return;
    }
    link_settings_net_t n;
    memcpy(&n, m->data, sizeof n);
    terminate(&n);
    if (memcmp(&n, &s_net, sizeof n) == 0) {
        return;
    }
    if (flash_rec_save(&s_rec, &n) == 0) {
        s_st.net_saves++;
        printf("[co] new network settings from the main unit: saved, restarting\n");
        s_reboot_at = time_us_64() + REBOOT_DELAY_US;
    } else {
        printf("[co] new network settings: flash write failed\n");
    }
}

/* ---- link messages ------------------------------------------------------ */

void co_web_on_msg(const link_msg_t *m)
{
    switch (m->type) {
    case LINK_MSG_DOC: {
        int d = link_blob_piece_id(m->data, m->len);
        if (d < 0 || d >= WEB_DOC_COUNT) {
            break;
        }
        if (link_blob_rx_piece(&s_doc_rx[d], m->data, m->len) == 1) {
            web_set_doc((web_doc_t)d, (const char *)s_doc_buf[d], s_doc_rx[d].total);
            s_st.main_docs |= (uint8_t)(1u << d);
            s_st.docs_rx++;
            if (d == WEB_DOC_STATUS) {
                s_silent_doc = false;
            }
        }
        break;
    }
    case LINK_MSG_POST_REPLY:
        if (s_post_out && m->len >= 1 && m->data[0] == s_post_id) {
            web_post_reply((const char *)m->data + 1, m->len - 1u);
            s_post_out = false;
        }
        break;
    case LINK_MSG_SETTINGS_NET:
        on_settings_net(m);
        break;
    default:
        break;
    }
}

void co_web_on_peer_new(void)
{
    s_st.main_docs = 0;
    link_blob_tx_cancel(&s_post_tx);
    if (s_post_out) {
        static const char k_lost[] = "{\"ok\":false,\"error\":\"main unit restarted\"}";
        web_post_reply(k_lost, sizeof k_lost - 1u);
        s_post_out = false;
    }
}

/* ---- main loop ---------------------------------------------------------- */

static void send_status(link_t *l)
{
    web_info_t wi;
    web_get_info(&wi);
    link_co_net_t c;
    memset(&c, 0, sizeof c);
    c.wifi_state = (uint8_t)wi.state;
    c.link_status = (int8_t)wi.link_status;
    c.main_docs = s_st.main_docs;
    c.ip = wi.ip;
    c.rssi_dbm = wi.rssi_dbm;
    c.ap_clients = wi.ap_clients;
    c.joins = wi.joins;
    c.drops = wi.drops;
    c.retry_in_s = wi.retry_in_s;
    c.http_busy = wi.http_busy;
    c.posts = s_st.posts;
    c.post_timeouts = s_st.post_timeouts;
    strncpy(c.ssid, web_ssid(), sizeof c.ssid - 1u);
    link_send_dgram(l, LINK_MSG_CO_STATUS, &c, sizeof c);
}

static void post_poll(link_t *l, uint64_t now)
{
    if (s_post_new) {
        s_post_new = false;
        size_t ulen = strlen(s_post_uri);
        size_t blen = s_post_len;
        if (ulen > 32u) ulen = 32u;
        if (blen > WEB_POST_MAX) blen = WEB_POST_MAX;
        memcpy(s_post_blob, s_post_uri, ulen);
        s_post_blob[ulen] = 0;
        memcpy(s_post_blob + ulen + 1u, s_post_body, blen);
        s_post_id++;
        link_blob_tx_start(&s_post_tx, LINK_MSG_SETTINGS_POST, LINK_ST_CONTROL, s_post_id,
                           s_post_blob, (uint16_t)(ulen + 1u + blen));
        s_post_out = true;
        s_post_at = now;
        s_st.posts++;
        if (!link_ready(l)) {
            link_blob_tx_cancel(&s_post_tx); /* answered by the timeout */
        }
    }
    if (link_ready(l)) {
        link_blob_tx_poll(&s_post_tx, l);
    }
    if (s_post_out && now - s_post_at > POST_TIMEOUT_US) {
        static const char k_to[] = "{\"ok\":false,\"error\":\"main unit not responding\"}";
        link_blob_tx_cancel(&s_post_tx);
        web_post_reply(k_to, sizeof k_to - 1u);
        s_post_out = false;
        s_st.post_timeouts++;
    }
}

static void docs_poll(link_t *l, uint64_t now)
{
    uint8_t asked = s_doc_asked;
    for (int d = 0; d < WEB_DOC_COUNT; d++) {
        if ((asked & (1u << d)) && now - s_doc_get_at[d] >= DOC_GET_GAP_US && link_ready(l)) {
            uint8_t b = (uint8_t)d;
            if (link_send_dgram(l, LINK_MSG_DOC_GET, &b, 1)) {
                s_doc_get_at[d] = now;
                s_doc_asked &= (uint8_t)~(1u << d);
                s_st.doc_gets++;
            }
        }
    }
    /* The main unit silent: say so on the status page rather than show an
     * old copy as if it were live. */
    bool silent = !link_peer_up(l, now) && now > MAIN_SILENT_US &&
                  now - l->last_rx_us > MAIN_SILENT_US;
    /* Another message set on the main unit (one board updated, not the
     * other): only the update gets through (co_ota.h). */
    bool mismatch = link_peer_hello(l) != NULL && !link_proto_match(l);
    if ((silent || mismatch) && !s_silent_doc) {
        static const char k_silent[] =
            "{\"error\":\"main unit not responding\",\"link\":{\"up\":false}}";
        static const char k_mismatch[] =
            "{\"error\":\"main unit and coprocessor run different link protocols: update the other "
            "board (POST /update for the main unit, /update_co for the coprocessor)\",\"link\":{\"up\":true}}";
        if (mismatch) {
            web_set_doc(WEB_DOC_STATUS, k_mismatch, sizeof k_mismatch - 1u);
        } else {
            web_set_doc(WEB_DOC_STATUS, k_silent, sizeof k_silent - 1u);
        }
        s_st.main_docs &= (uint8_t)~(1u << WEB_DOC_STATUS);
        s_silent_doc = true;
    }
}

void co_web_poll(link_t *l, uint64_t now)
{
    web_poll(now);
    post_poll(l, now);
    docs_poll(l, now);
    if (now - s_status_at >= STATUS_PERIOD_US) {
        s_status_at = now;
        send_status(l);
    }
    if (s_reboot_at && (int64_t)(now - s_reboot_at) >= 0) {
        watchdog_reboot(0, 0, 0);
        for (;;) {
            tight_loop_contents();
        }
    }
}

void co_web_get_status(co_web_status_t *s) { *s = s_st; }
