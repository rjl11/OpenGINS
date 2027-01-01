/*
 * Wi-Fi station and web server (plans/web-config-server.md, Phase 2).
 *
 * Core 0 only. On a Pico 2 W lwIP runs in the background on the CYW43439
 * (pico_cyw43_arch_lwip_threadsafe_background); this module never blocks the
 * main loop except in web_init(). On a plain Pico 2 (APP_BOARD_HAS_WIFI 0)
 * the same pages are served over the W5500 by lwIP polled from the main
 * loop (app/eth_netif.h, plans/pico-variants-and-options.md); there is no
 * Wi-Fi state (WEB_WIFI_OFF, empty SSID) and the POST handler runs in the
 * main loop.
 *
 * Pages: / (index.html, compiled into flash) and /status.json, which serves
 * the last JSON text handed in with web_set_status_json().
 */
#ifndef WEB_H
#define WEB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    WEB_NET_AUTO = 0,     /* station; open AP if not joined within ap_fallback_s of boot */
    WEB_NET_STA,          /* station only, retry forever */
    WEB_NET_AP,           /* open AP only, from boot */
} web_net_mode_t;

typedef struct {
    web_net_mode_t mode;
    const char *ssid;     /* station network */
    const char *password; /* NULL or "" = open network */
    const char *ap_ssid;  /* open access point, 192.168.4.1 */
    uint32_t ap_fallback_s;
    const char *hostname; /* DHCP and mDNS name */
    uint16_t console_port; /* mDNS: the network console's _opengins-console._tcp (0 = none) */
} web_config_t;

typedef enum {
    WEB_WIFI_OFF = 0,     /* web_init() not called or failed */
    WEB_WIFI_JOINING,     /* associating or waiting for DHCP */
    WEB_WIFI_UP,          /* associated with an IP address */
    WEB_WIFI_WAIT_RETRY,  /* failed or link lost; next try at a backoff */
    WEB_WIFI_AP,          /* open access point; stays until reboot */
} web_wifi_state_t;

typedef struct {
    web_wifi_state_t state;
    int link_status;      /* last cyw43_tcpip_link_status() */
    uint32_t ip;          /* network byte order, 0 if none (AP: 192.168.4.1) */
    int32_t rssi_dbm;     /* valid when state is UP */
    uint32_t ap_clients;  /* AP: stations associated now */
    uint32_t joins;       /* times the link came up */
    uint32_t drops;       /* times it went down or a join failed */
    uint32_t retry_in_s;  /* WAIT_RETRY only */
    uint32_t http_busy;   /* /status.json requests refused, no free buffer */
} web_info_t;

/* The Wi-Fi station's address: by DHCP, or these (gw and dns 0.0.0.0 = none).
 * Only on a unit with APP_WIFI_STATIC (app_config.h): before web_init() and
 * again after every save; a change is applied to a running station. */
typedef struct {
    bool dhcp;
    uint8_t ip[4], mask[4], gw[4], dns[4];
} web_addr_t;
void web_set_address(const web_addr_t *a);

/* Brings up the CYW43439 (loads its firmware, a few hundred ms, blocking),
 * starts station mode, httpd and mDNS. Call before the sensor UARTs start, so
 * the blocking part costs no samples. Returns false if the chip didn't start;
 * the rest of the firmware runs on without Wi-Fi. */
bool web_init(const web_config_t *cfg);

/* The SSID in use: the station network, or the AP once it runs. */
const char *web_ssid(void);

/* Join / retry state machine, AP fallback and the LED. Call from the main
 * loop. */
void web_poll(uint64_t now_us);

/* JSON documents served from RAM. Each request gets its own copy, so a
 * transfer in progress never sees a half-new text. */
typedef enum {
    WEB_DOC_STATUS = 0,   /* /status.json */
    WEB_DOC_CONFIG,       /* /config.json */
    WEB_DOC_CALIB,        /* /calib.json (IMU calibration, calib.html) */
    WEB_DOC_COUNT
} web_doc_t;

/* Largest document. /status.json is about 3.1 KB with everything on (the
 * ground point's fields took it past the old 3072 on 2026-11-16, and the
 * cut-off text froze the pages). One buffer per doc and one per transfer
 * slot. 3.4 KB on 2026-11-25 with the UM980 running;
 * raised to 5 KB for the "front" object (front unit on Wi-Fi or Ethernet,
 * up to about 0.5 KB), 2026-11-27. Raised to 7 KB on 2026-12-05, when
 * it came near 5 KB after the "bt" object was added. Each step costs
 * seven buffers: these six and the one builder web_json_scratch() that
 * main.c (status, calib) and config_web.c share; 7 KB uses 49 KB of SRAM in
 * all on one board, one buffer on the main unit of the split (web_link.c). www/status.html has a copy (DOC_MAX) for its size meter: change both. */
#define WEB_DOC_MAX  7168

/* WEB_DOC_MAX bytes to build one document in before web_set_doc() copies it.
 * One buffer shared by every document's builder: main loop only, and one
 * document at a time (build, web_set_doc(), done). */
char *web_json_scratch(void);

/* The text served for doc until the next call. Copied. Main loop only. */
void web_set_doc(web_doc_t doc, const char *json, size_t len);

/* Before building doc in web_json_scratch(): false means not now (on the
 * main unit of the split, plans/coprocessor-split.md: the scratch is the
 * link's transfer buffer and still in use, or no page wants the document).
 * The document is then marked out of date, and its source (below) is
 * called to build it again once it can go. True on a one-board unit. */
bool web_doc_begin(web_doc_t doc);

/* The function that builds doc (in web_json_scratch(), then
 * web_set_doc()), for a later rebuild after web_doc_begin() said no. On the
 * main unit of the split every document needs one; a no-op elsewhere. */
void web_set_doc_source(web_doc_t doc, void (*build)(void));
static inline void web_set_status_json(const char *json, size_t len)
{
    web_set_doc(WEB_DOC_STATUS, json, len);
}

/* POST handler. Runs in lwIP context (core 0, background IRQ), so it must
 * not block or write flash: parse, validate, queue for the main loop, and
 * write a short JSON reply into reply (at most cap bytes, length in
 * *reply_len). The body is at most WEB_POST_MAX bytes. */
#define WEB_POST_MAX 1024
typedef void (*web_post_fn)(const char *uri, const char *body, size_t len, char *reply, size_t cap,
                            size_t *reply_len);
void web_set_post_handler(web_post_fn fn);

/* Run fn inside the lwIP lock, for data shared with a POST handler. */
void web_locked(void (*fn)(void *), void *arg);

void web_get_info(web_info_t *out);
const char *web_state_name(web_wifi_state_t s);

#endif /* WEB_H */
