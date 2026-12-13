#include "web/web.h"

#include <stdio.h>
#include <string.h>

#include "pico/time.h"

#include "lwip/apps/fs.h"
#include "lwip/apps/httpd.h"
#include "lwip/apps/mdns.h"
#include "lwip/netif.h"

#include "app_config.h"

#if APP_OTA
#include "ota.h" /* POST /update */
#endif

/* WEB_COPROC: built into the network coprocessor (firmware/coproc_pico,
 * plans/coprocessor-split.md), where the documents come from the main unit
 * over the link and a POST is answered by it later (web_coproc.h). */
#ifndef WEB_COPROC
#define WEB_COPROC 0
#endif
#if WEB_COPROC
#include "web/web_coproc.h"
#endif

#if APP_BOARD_HAS_WIFI
/* Pico 2 W: lwIP on the CYW43439, run in the background by
 * pico_cyw43_arch_lwip_threadsafe_background, so shared data is taken under
 * its lock. */
#include "pico/cyw43_arch.h"

#include "dhcpserver.h"
#include "radio.h"
#include "dnsserver.h"
#define WEB_LOCK()   cyw43_arch_lwip_begin()
#define WEB_UNLOCK() cyw43_arch_lwip_end()
#else
/* Plain Pico 2: lwIP on the W5500 (app/eth_netif.h), polled from the main
 * loop, so httpd and the POST handler run in the main loop too: no lock. */
#include "eth_netif.h"
#define WEB_LOCK()   ((void)0)
#define WEB_UNLOCK() ((void)0)
#endif

#define POLL_PERIOD_US      50000u
#define JOIN_TIMEOUT_US     30000000u  /* association plus DHCP */
#define RETRY_FIRST_US      5000000u
#define RETRY_MAX_US        30000000u
#define RSSI_PERIOD_US      2000000u
#define LED_BLINK_US        500000u
#define LED_BLINK_AP_US     125000u

#define JSON_MAX            WEB_DOC_MAX
#define JSON_SLOTS          3          /* concurrent JSON transfers */
#define POST_REPLY_URI      "/post_reply.json"
#define POST_REPLY_MAX      256

static web_config_t s_cfg;
static bool s_started;
static web_info_t s_info;
static uint64_t s_next_poll;
#if APP_BOARD_HAS_WIFI
static uint64_t s_join_t0, s_retry_at, s_next_rssi, s_next_led;
static uint32_t s_backoff_us = RETRY_FIRST_US;
static bool s_led;
static uint64_t s_ap_deadline;     /* AUTO: start the AP if not joined by then */
static dhcp_server_t s_dhcp;
static dns_server_t s_dns;
#else
static bool s_mdns_eth;            /* mDNS added to the W5500's netif */
#endif

/* JSON documents: the main loop writes them under the lwIP lock; each request
 * gets its own copy, so a transfer in progress never sees a half-new text. */
static const char *const k_doc_uri[WEB_DOC_COUNT] = { "/status.json", "/config.json", "/calib.json" };
static char s_doc[WEB_DOC_COUNT][JSON_MAX];
static size_t s_doc_len[WEB_DOC_COUNT];
static char s_slot[JSON_SLOTS][JSON_MAX];
static bool s_slot_used[JSON_SLOTS];
static volatile uint32_t s_http_busy;

/* POST: one at a time; the reply is served as POST_REPLY_URI right after
 * httpd_post_finished() returns, in the same lwIP context. */
static web_post_fn s_post_fn;
static void *s_post_conn;
static char s_post_uri[32];
static char s_post_body[WEB_POST_MAX + 1];
static size_t s_post_len;
static bool s_post_overflow;
static char s_post_reply[POST_REPLY_MAX];
static size_t s_post_reply_len;

#if WEB_COPROC
/* The document hook, and the POST answered later: the reply file is
 * POST_REPLY_MAX bytes (the JSON padded with spaces, so its length is
 * known when the headers go), and httpd waits for it through lwIP's
 * delayed read (LWIP_HTTPD_FS_ASYNC_READ, coproc_pico/lwipopts.h). */
static void (*s_doc_hook)(web_doc_t doc);
static web_post_async_fn s_post_async_fn;
static const char *s_fwd_uri;
static const web_upload_fwd_t *s_fwd;
static void *volatile s_fwd_conn;
static volatile bool s_post_waiting;
static fs_wait_cb s_wait_cb;
static void *s_wait_arg;
#endif

#if APP_BOARD_HAS_WIFI
static struct netif *sta_netif(void) { return &cyw43_state.netif[CYW43_ITF_STA]; }
static struct netif *ap_netif(void) { return &cyw43_state.netif[CYW43_ITF_AP]; }
#endif

/* ---- httpd custom file (lwIP context) ----------------------------------- */

int fs_open_custom(struct fs_file *file, const char *name)
{
    const char *src = NULL;
    size_t len = 0;
    for (int d = 0; d < WEB_DOC_COUNT; d++) {
        if (strcmp(name, k_doc_uri[d]) == 0) {
            src = s_doc[d];
            len = s_doc_len[d];
#if WEB_COPROC
            if (s_doc_hook) {
                s_doc_hook((web_doc_t)d);
            }
#endif
        }
    }
#if WEB_COPROC
    if (s_post_async_fn && strcmp(name, POST_REPLY_URI) == 0) {
        memset(file, 0, sizeof *file);
        file->data = s_post_reply; /* filled in by web_post_reply() */
        file->len = POST_REPLY_MAX;
        file->index = POST_REPLY_MAX;
        return 1;
    }
#endif
    if (strcmp(name, POST_REPLY_URI) == 0) {
        src = s_post_reply;
        len = s_post_reply_len;
    }
    if (src == NULL) {
        return 0;
    }
    for (int i = 0; i < JSON_SLOTS; i++) {
        if (!s_slot_used[i]) {
            s_slot_used[i] = true;
            memcpy(s_slot[i], src, len);
            memset(file, 0, sizeof *file);
            file->data = s_slot[i];
            file->len = (int)len;
            file->index = (int)len;
            file->flags = 0; /* httpd adds the headers (Content-Type from .json) */
            return 1;
        }
    }
    s_http_busy++;
    return 0; /* answered with 404 */
}

/* ---- httpd POST (lwIP context) ------------------------------------------ */

err_t httpd_post_begin(void *connection, const char *uri, const char *http_request,
                       u16_t http_request_len, int content_len, char *response_uri,
                       u16_t response_uri_len, u8_t *post_auto_wnd)
{
    (void)http_request;
    (void)http_request_len;
    (void)response_uri;
    (void)response_uri_len;
#if WEB_COPROC
    if (s_fwd != NULL && strcmp(uri, s_fwd_uri) == 0) {
        if (s_post_waiting || s_fwd_conn != NULL || !s_fwd->begin(connection, content_len)) {
            return ERR_VAL;
        }
        s_fwd_conn = connection;
        *post_auto_wnd = 0; /* opened by web_upload_recved() */
        return ERR_OK;
    }
#endif
#if APP_OTA
    if (strcmp(uri, OTA_URI) == 0) {
        /* The UF2 is streamed into flash: no copy of the body here, and the
         * TCP window opens only as ota_poll() writes it. */
        if (!ota_post_begin(connection, content_len)) {
            return ERR_VAL; /* 400; the reason is in /status.json */
        }
        *post_auto_wnd = 0;
        return ERR_OK;
    }
#endif
#if WEB_COPROC
    if (s_post_waiting) {
        return ERR_VAL; /* the last POST's reply is still out with the main unit */
    }
    if (s_post_async_fn != NULL && s_post_fn == NULL && s_post_conn == NULL && content_len >= 0 &&
        content_len <= WEB_POST_MAX && strlen(uri) < sizeof s_post_uri) {
        s_post_conn = connection;
        snprintf(s_post_uri, sizeof s_post_uri, "%s", uri);
        s_post_len = 0;
        s_post_overflow = false;
        *post_auto_wnd = 1;
        return ERR_OK;
    }
#endif
    if (s_post_fn == NULL || s_post_conn != NULL || content_len < 0 ||
        content_len > WEB_POST_MAX || strlen(uri) >= sizeof s_post_uri) {
        return ERR_VAL; /* 400 */
    }
    s_post_conn = connection;
    snprintf(s_post_uri, sizeof s_post_uri, "%s", uri);
    s_post_len = 0;
    s_post_overflow = false;
    *post_auto_wnd = 1;
    return ERR_OK;
}

err_t httpd_post_receive_data(void *connection, struct pbuf *p)
{
#if WEB_COPROC
    if (connection == s_fwd_conn && connection != NULL) {
        for (const struct pbuf *q = p; q != NULL; q = q->next) {
            s_fwd->data(connection, q->payload, q->len);
        }
        pbuf_free(p);
        return ERR_OK;
    }
#endif
#if APP_OTA
    if (connection != s_post_conn) {
        for (const struct pbuf *q = p; q != NULL; q = q->next) {
            ota_post_data(connection, q->payload, q->len);
        }
    }
#endif
    if (connection == s_post_conn) {
        if (s_post_len + p->tot_len <= WEB_POST_MAX) {
            pbuf_copy_partial(p, s_post_body + s_post_len, p->tot_len, 0);
            s_post_len += p->tot_len;
        } else {
            s_post_overflow = true;
        }
    }
    pbuf_free(p);
    return ERR_OK;
}

void httpd_post_finished(void *connection, char *response_uri, u16_t response_uri_len)
{
#if WEB_COPROC
    if (connection == s_fwd_conn && connection != NULL) {
        s_fwd_conn = NULL;
        memset(s_post_reply, ' ', sizeof s_post_reply);
        s_post_waiting = true;
        s_fwd->finished(connection);
        snprintf(response_uri, response_uri_len, "%s", POST_REPLY_URI);
        return;
    }
    memset(s_post_reply, ' ', sizeof s_post_reply); /* the reply's fixed length */
#endif
#if APP_OTA
    if (ota_post_finished(connection, s_post_reply, sizeof s_post_reply, &s_post_reply_len)) {
        snprintf(response_uri, response_uri_len, "%s", POST_REPLY_URI);
        return;
    }
#endif
    if (connection != s_post_conn) {
        return; /* 404 */
    }
    s_post_conn = NULL;
    if (s_post_overflow) {
        static const char k_too_long[] = "{\"ok\":false,\"error\":\"request body too long\"}";
        memset(s_post_reply, ' ', sizeof s_post_reply); /* padding of the coprocessor's fixed length */
        memcpy(s_post_reply, k_too_long, sizeof k_too_long - 1);
        s_post_reply_len = sizeof k_too_long - 1;
#if WEB_COPROC
    } else if (s_post_async_fn != NULL) {
        s_post_body[s_post_len] = '\0';
        memset(s_post_reply, ' ', sizeof s_post_reply);
        s_post_waiting = true;
        s_post_async_fn(s_post_uri, s_post_body, s_post_len);
#endif
    } else {
        s_post_body[s_post_len] = '\0';
        s_post_reply_len = 0;
        s_post_fn(s_post_uri, s_post_body, s_post_len, s_post_reply, sizeof s_post_reply,
                  &s_post_reply_len);
    }
    snprintf(response_uri, response_uri_len, "%s", POST_REPLY_URI);
}

void web_set_post_handler(web_post_fn fn) { s_post_fn = fn; }

void web_locked(void (*fn)(void *), void *arg)
{
    if (s_started) {
        WEB_LOCK();
    }
    fn(arg);
    if (s_started) {
        WEB_UNLOCK();
    }
}

#if LWIP_HTTPD_FS_ASYNC_READ
u8_t fs_canread_custom(struct fs_file *file)
{
#if WEB_COPROC
    return !(file->data == s_post_reply && s_post_waiting);
#else
    (void)file;
    return 1;
#endif
}

u8_t fs_wait_read_custom(struct fs_file *file, fs_wait_cb callback_fn, void *callback_arg)
{
    (void)file;
#if WEB_COPROC
    s_wait_cb = callback_fn;
    s_wait_arg = callback_arg;
    return 1;
#else
    (void)callback_fn;
    (void)callback_arg;
    return 0;
#endif
}
#endif

#if WEB_COPROC
void web_set_doc_hook(void (*fn)(web_doc_t doc)) { s_doc_hook = fn; }

void web_set_post_async(web_post_async_fn fn) { s_post_async_fn = fn; }

void web_set_upload_fwd(const char *uri, const web_upload_fwd_t *f)
{
    s_fwd_uri = uri;
    s_fwd = f;
}

void web_upload_recved(void *conn, uint32_t n)
{
    WEB_LOCK();
    /* httpd may call httpd_post_finished() from inside, with the last bytes. */
    while (n > 0 && conn == s_fwd_conn) {
        u16_t k = n > 0xFFFFu ? 0xFFFFu : (u16_t)n;
        n -= k;
        httpd_post_data_recved(conn, k);
    }
    WEB_UNLOCK();
}

bool web_post_waiting(void) { return s_post_waiting; }

void web_post_reply(const char *json, size_t len)
{
    WEB_LOCK();
    if (s_post_waiting) {
        if (len > sizeof s_post_reply) {
            len = sizeof s_post_reply;
        }
        memset(s_post_reply, ' ', sizeof s_post_reply);
        memcpy(s_post_reply, json, len);
        s_post_waiting = false;
        fs_wait_cb cb = s_wait_cb;
        s_wait_cb = NULL;
        if (cb) {
            cb(s_wait_arg); /* httpd sends the headers and the reply now */
        }
    }
    WEB_UNLOCK();
}
#endif

void fs_close_custom(struct fs_file *file)
{
#if WEB_COPROC
    if (file->data == s_post_reply) {
        s_wait_cb = NULL; /* the browser went away */
        return;
    }
#endif
    for (int i = 0; i < JSON_SLOTS; i++) {
        if (file->data == s_slot[i]) {
            s_slot_used[i] = false;
        }
    }
}

/* ---- mDNS ----------------------------------------------------------------- */

static void mdns_txt(struct mdns_service *service, void *userdata)
{
    (void)userdata;
    mdns_resp_add_service_txtitem(service, "path=/", 6);
}

static void mdns_no_txt(struct mdns_service *service, void *userdata)
{
    (void)service;
    (void)userdata;
}

/* The web page and the network console (net_console.h) on one netif. The
 * console's record keeps the port of the boot. */
static void mdns_services(struct netif *nif)
{
    mdns_resp_add_service(nif, s_cfg.hostname, "_http", DNSSD_PROTO_TCP, 80, mdns_txt, NULL);
    if (s_cfg.console_port != 0) {
        mdns_resp_add_service(nif, s_cfg.hostname, "_opengins-console", DNSSD_PROTO_TCP, s_cfg.console_port,
                              mdns_no_txt, NULL);
    }
}

#if APP_BOARD_HAS_WIFI
/* ---- Station ------------------------------------------------------------- */

static void start_join(uint64_t now)
{
    const char *pw = (s_cfg.password && s_cfg.password[0]) ? s_cfg.password : NULL;
    uint32_t auth = pw ? CYW43_AUTH_WPA2_AES_PSK : CYW43_AUTH_OPEN;
    int rc = cyw43_arch_wifi_connect_async(s_cfg.ssid, pw, auth);
    printf("[web] joining %s (%s)%s\n", s_cfg.ssid, pw ? "WPA2" : "open",
           rc ? " - start failed" : "");
    s_info.state = WEB_WIFI_JOINING;
    s_join_t0 = now;
}

static void schedule_retry(uint64_t now, const char *why)
{
    cyw43_wifi_leave(&cyw43_state, CYW43_ITF_STA);
    s_info.drops++;
    s_info.ip = 0;
    s_info.state = WEB_WIFI_WAIT_RETRY;
    s_retry_at = now + s_backoff_us;
    printf("[web] %s, retry in %lu s\n", why, (unsigned long)(s_backoff_us / 1000000u));
    s_backoff_us *= 2;
    if (s_backoff_us > RETRY_MAX_US) {
        s_backoff_us = RETRY_MAX_US;
    }
}

static const char *link_name(int st)
{
    switch (st) {
    case CYW43_LINK_DOWN:    return "link down";
    case CYW43_LINK_JOIN:    return "joined";
    case CYW43_LINK_NOIP:    return "no IP";
    case CYW43_LINK_UP:      return "up";
    case CYW43_LINK_FAIL:    return "join failed";
    case CYW43_LINK_NONET:   return "network not found";
    case CYW43_LINK_BADAUTH: return "authentication failed";
    default:                 return "unknown";
    }
}

/* Open AP at 192.168.4.1 with DHCP, catch-all DNS and mDNS. Once it runs it
 * stays until reboot, so no station join moves its channel under connected
 * phones (plans/web-config-server.md, "Open access point"). */
static void start_ap(uint64_t now, const char *why)
{
    (void)now;
    if (s_info.state != WEB_WIFI_OFF) {
        cyw43_wifi_leave(&cyw43_state, CYW43_ITF_STA);
        cyw43_arch_disable_sta_mode();
    }
    cyw43_arch_enable_ap_mode(s_cfg.ap_ssid, NULL, CYW43_AUTH_OPEN);

    ip_addr_t ip, mask;
    ip_addr_set_ip4_u32(&ip, PP_HTONL(CYW43_DEFAULT_IP_AP_ADDRESS));
    ip_addr_set_ip4_u32(&mask, PP_HTONL(CYW43_DEFAULT_IP_MASK));
    cyw43_arch_lwip_begin();
    dhcp_server_init(&s_dhcp, ap_netif(), &ip, &mask);
    dns_server_init(&s_dns, ap_netif(), &ip);
    mdns_resp_add_netif(ap_netif(), s_cfg.hostname);
    mdns_services(ap_netif());
    cyw43_arch_lwip_end();

    s_info.state = WEB_WIFI_AP;
    s_info.ip = ip_addr_get_ip4_u32(&ip);
    printf("[web] %s: open AP \"%s\", http://192.168.4.1/ until reboot\n", why, s_cfg.ap_ssid);
}

bool web_init(const web_config_t *cfg)
{
    s_cfg = *cfg;
    if (!radio_init()) { /* shared with Bluetooth (radio.h) */
        printf("[web] CYW43439 init failed, running without Wi-Fi\n");
        return false;
    }

    cyw43_arch_lwip_begin();
    httpd_init();
    mdns_resp_init();
    cyw43_arch_lwip_end();
    for (int d = 0; d < WEB_DOC_COUNT; d++) {
        web_set_doc((web_doc_t)d, "{}", 2);
    }
    s_started = true;

    uint64_t now = time_us_64();
    if (s_cfg.mode == WEB_NET_AP) {
        start_ap(now, "AP mode set at build time");
        return true;
    }

    cyw43_arch_enable_sta_mode();
    cyw43_arch_lwip_begin();
    netif_set_hostname(sta_netif(), s_cfg.hostname);
    mdns_resp_add_netif(sta_netif(), s_cfg.hostname);
    mdns_services(sta_netif());
    cyw43_arch_lwip_end();

    s_ap_deadline = now + (uint64_t)s_cfg.ap_fallback_s * 1000000u;
    start_join(now);
    return true;
}

static void led_set(bool on)
{
    if (on != s_led) {
        s_led = on;
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, on);
    }
}

void web_poll(uint64_t now)
{
    if (!s_started || now < s_next_poll) {
        return;
    }
    s_next_poll = now + POLL_PERIOD_US;

    if (s_info.state == WEB_WIFI_AP) {
        if (now >= s_next_rssi) { /* reuse the 2 s timer for the client count */
            /* With macs == NULL the driver returns the maximum, not the
             * count, so it needs a buffer. */
            static uint8_t macs[10 * 6];
            int n = (int)(sizeof macs / 6);
            cyw43_wifi_ap_get_stas(&cyw43_state, &n, macs);
            s_info.ap_clients = (uint32_t)n;
            s_next_rssi = now + RSSI_PERIOD_US;
        }
        if (now >= s_next_led) { /* fast blink */
            led_set(!s_led);
            s_next_led = now + LED_BLINK_AP_US;
        }
        return;
    }

    /* AUTO: no station link since boot within the fallback time. A link that
     * came up once and dropped later keeps retrying the station. */
    if (s_cfg.mode == WEB_NET_AUTO && s_info.joins == 0 && now >= s_ap_deadline) {
        start_ap(now, "no station link");
        return;
    }

    int st = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
    s_info.link_status = st;

    switch (s_info.state) {
    case WEB_WIFI_JOINING:
        if (st == CYW43_LINK_UP) {
            cyw43_arch_lwip_begin();
            s_info.ip = netif_ip4_addr(sta_netif())->addr;
            mdns_resp_announce(sta_netif());
            cyw43_arch_lwip_end();
            /* No power save: the default (CYW43_PERFORMANCE_PM) dozes after
             * 200 ms without traffic and then holds frames until the next
             * AP beacon, which would stretch the front unit's first frames
             * and the clock sync's round trips (app/web/front_wifi.h).
             * Costs some current. */
            cyw43_wifi_pm(&cyw43_state, CYW43_NONE_PM);
            s_info.state = WEB_WIFI_UP;
            s_info.joins++;
            s_backoff_us = RETRY_FIRST_US;
            s_next_rssi = now;
            const uint8_t *b = (const uint8_t *)&s_info.ip;
            printf("[web] up: http://%u.%u.%u.%u/  (http://%s.local/)\n", b[0], b[1], b[2], b[3],
                   s_cfg.hostname);
        } else if (st < 0) {
            schedule_retry(now, link_name(st));
        } else if (now - s_join_t0 > JOIN_TIMEOUT_US) {
            schedule_retry(now, st == CYW43_LINK_NOIP ? "no DHCP answer" : "join timed out");
        }
        break;
    case WEB_WIFI_UP:
        if (st != CYW43_LINK_UP) {
            schedule_retry(now, link_name(st));
        } else if (now >= s_next_rssi) {
            int32_t rssi;
            if (cyw43_wifi_get_rssi(&cyw43_state, &rssi) == 0) {
                s_info.rssi_dbm = rssi;
            }
            s_next_rssi = now + RSSI_PERIOD_US;
        }
        break;
    case WEB_WIFI_WAIT_RETRY:
        if (now >= s_retry_at) {
            start_join(now);
        }
        break;
    default:
        break;
    }

    /* LED: solid with an IP, slow blink otherwise. */
    if (s_info.state == WEB_WIFI_UP) {
        led_set(true);
    } else if (now >= s_next_led) {
        led_set(!s_led);
        s_next_led = now + LED_BLINK_US;
    }
}

#else /* !APP_BOARD_HAS_WIFI: the page on the W5500 */

bool web_init(const web_config_t *cfg)
{
    s_cfg = *cfg;
    eth_netif_init(); /* lwip_init(), before httpd; eth.c adds the netif later */
    httpd_init();
    mdns_resp_init();
    for (int d = 0; d < WEB_DOC_COUNT; d++) {
        web_set_doc((web_doc_t)d, "{}", 2);
    }
    s_started = true;
    printf("[web] pages on Ethernet (lwIP on the W5500), port 80\n");
    return true;
}

void web_poll(uint64_t now)
{
    if (!s_started || now < s_next_poll) {
        return;
    }
    s_next_poll = now + POLL_PERIOD_US;
    struct netif *nif = eth_netif_get();
    if (nif != NULL && !s_mdns_eth) {
        /* Announced again by lwIP on link and address changes. */
        mdns_resp_add_netif(nif, s_cfg.hostname);
        mdns_services(nif);
        s_mdns_eth = true;
        printf("[web] mDNS %s.local on Ethernet\n", s_cfg.hostname);
    }
}

#endif /* APP_BOARD_HAS_WIFI */

bool web_doc_begin(web_doc_t doc)
{
    (void)doc;
    return true; /* the documents are kept here: build any time */
}

void web_set_doc_source(web_doc_t doc, void (*build)(void))
{
    (void)doc;
    (void)build;
}

char *web_json_scratch(void)
{
    static char s_scratch[JSON_MAX];
    return s_scratch;
}

void web_set_doc(web_doc_t doc, const char *json, size_t len)
{
    if ((unsigned)doc >= WEB_DOC_COUNT) {
        return;
    }
    if (len > JSON_MAX) {
        /* Never serve a cut-off document: the pages can't parse it and
         * freeze. Say so instead, so the limit gets raised. */
        static const char k_err[] = "{\"error\":\"JSON longer than WEB_DOC_MAX\"}";
        json = k_err;
        len = sizeof k_err - 1;
    }
    if (s_started) {
        WEB_LOCK();
    }
    memcpy(s_doc[doc], json, len);
    s_doc_len[doc] = len;
    if (s_started) {
        WEB_UNLOCK();
    }
}

void web_get_info(web_info_t *out)
{
    *out = s_info;
    out->http_busy = s_http_busy;
#if APP_BOARD_HAS_WIFI
    if (s_info.state == WEB_WIFI_WAIT_RETRY) {
        uint64_t now = time_us_64();
        out->retry_in_s = s_retry_at > now ? (uint32_t)((s_retry_at - now + 999999u) / 1000000u) : 0;
    }
#endif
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
#if APP_BOARD_HAS_WIFI
    return s_info.state == WEB_WIFI_AP ? s_cfg.ap_ssid : s_cfg.ssid;
#else
    return ""; /* no Wi-Fi on this board */
#endif
}
