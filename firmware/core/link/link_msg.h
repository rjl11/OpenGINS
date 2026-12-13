/* The application messages of the main unit <-> coprocessor link
 * (plans/coprocessor-split.md, "Frames and messages"). Both firmwares are
 * built from one commit; LINK_PROTO_VERSION changes with any message here,
 * and on a mismatch only HELLO, HEARTBEAT and OTA are served.
 *
 * Payloads are little-endian packed structs (both ends are little-endian:
 * RP2350, x86 for the host test).
 */
#ifndef LINK_MSG_H
#define LINK_MSG_H

#include <stdint.h>

#include "link.h"

#define LINK_PROTO_VERSION 7u

/* HELLO's board field. */
#define LINK_BOARD_PICO2    1u
#define LINK_BOARD_PICO2_W  2u
#define LINK_BOARD_HOST     0xFFu

/* Reliable streams (credits per stream). */
enum {
    LINK_ST_CONTROL = 0, /* settings, status, documents' requests          */
    LINK_ST_RTCM    = 1, /* RTCM into COM1, credits from the COM1 TX ring  */
    LINK_ST_DOC     = 2, /* page documents                                 */
    LINK_ST_CONSOLE = 3,
    LINK_ST_OTA     = 4,
    LINK_ST_SD      = 5,
    LINK_ST_TEST_A  = 6, /* Phase 0 soak: free running                     */
    LINK_ST_TEST_B  = 7, /* Phase 0 soak: paced by the receiver's credits  */
};

/* Message types (0x01..0x0F are the link's own, link.h). Those marked
 * "later" are reserved for the phases that use them. */
enum {
    LINK_MSG_SYNC          = 0x10, /* main -> co, dgram: link_sync_t              */
    LINK_MSG_PPS_STAMP     = 0x11, /* main -> co, dgram: link_pps_t               */
    LINK_MSG_TIME_REPORT   = 0x12, /* co -> main, dgram: link_time_report_t       */
    LINK_MSG_CO_STATUS     = 0x13, /* co -> main, dgram 1 Hz: link_co_net_t        */
    LINK_MSG_SETTINGS_NET  = 0x14, /* main -> co, CONTROL: link_settings_net_t    */
    LINK_MSG_SETTINGS_POST = 0x15, /* co -> main, CONTROL: link_blob piece, id =
                                    * the POST's number, bytes "uri\0body"       */
    LINK_MSG_DOC_GET       = 0x16, /* co -> main, dgram: u8 doc (web_doc_t), a
                                    * page asked for it                         */
    LINK_MSG_DOC           = 0x17, /* main -> co, DOC: link_blob piece, id = doc  */
    LINK_MSG_POST_REPLY    = 0x22, /* main -> co, CONTROL: u8 POST number, then
                                    * the JSON reply (no NUL)                   */
    LINK_MSG_NMEA_OUT      = 0x18, /* main -> co, dgram: link_nmea_hdr_t, then
                                    * the sentences (Phase 2)                   */
    LINK_MSG_UDP_TX        = 0x19, /* main -> co, dgram: link_udp_tx_t, then the
                                    * datagram (Phase 3: the front unit)       */
    LINK_MSG_UDP_RX        = 0x1A, /* co -> main, dgram: link_udp_rx_t, then the
                                    * datagram                                 */
    LINK_MSG_RTCM_IN       = 0x1B, /* co -> main, RTCM: u8 source (LINK_RTCM_*),
                                    * then RTCM bytes, whole frames in order
                                    * (a frame may span messages)              */
    LINK_MSG_CONSOLE       = 0x1C, /* both, CONSOLE: the network console's bytes */
    /* The update messages are FROZEN: their numbers and payloads never
     * change, and both ends take them whatever the peer's
     * LINK_PROTO_VERSION (all others are dropped on a mismatch), so a pair
     * on different message sets can still update each other (Phase 4). */
    LINK_MSG_OTA_BEGIN     = 0x1D, /* co -> main, CONTROL: u32 length of the UF2
                                    * for the main unit                        */
    LINK_MSG_OTA_DATA      = 0x1E, /* co -> main, OTA: the UF2's bytes in order */
    LINK_MSG_OTA_END       = 0x1F, /* co -> main, CONTROL, no payload: abort;
                                    * main -> co, CONTROL: the result JSON     */
    LINK_MSG_SD_READ       = 0x20, /* later */
    LINK_MSG_SD_DATA       = 0x21, /* later */
    LINK_MSG_SETTINGS_ALL  = 0x23, /* main -> co, CONTROL: link_blob piece, id 0,
                                    * the whole settings_t (core/settings.h);
                                    * dropped unless its size matches          */
    LINK_MSG_BT_START      = 0x24, /* main -> co, CONTROL: no payload: start
                                    * Bluetooth LE (the survey pole)           */
    LINK_MSG_FIX           = 0x25, /* main -> co, dgram: ntrip_fix_t (app/ntrip.h),
                                    * the GGA for the NTRIP caster              */
    LINK_MSG_NTRIP_STATUS  = 0x26, /* co -> main, dgram 1 Hz: ntrip_client_snap_t */
    LINK_MSG_BT_STATUS     = 0x27, /* co -> main, dgram 1 Hz: bt_status_t
                                    * (app/bt/bt_nus.h)                         */
    LINK_MSG_UDP_STAMP     = 0x28, /* co -> main, dgram: link_udp_stamp_t, when a
                                    * time request went out                     */
    LINK_MSG_CONSOLE_NEW   = 0x29, /* co -> main, CONTROL: a new console client  */
    LINK_MSG_CONSOLE_STATUS = 0x2A, /* co -> main, dgram 1 Hz:
                                    * link_console_status_t                     */
    LINK_MSG_GNSS_EPOCH    = 0x2B, /* main -> co, dgram, each nav epoch:
                                    * link_gnss_epoch_t, the second's label for
                                    * the coprocessor's NTP server               */
    LINK_MSG_NTP_STATUS    = 0x2C, /* co -> main, dgram 1 Hz: link_ntp_status_t */
    LINK_MSG_ETH_STATUS    = 0x2D, /* co -> main, dgram 1 Hz: eth_status_t
                                    * (app/eth.h), the coprocessor's W5500    */
    LINK_MSG_TEST_DATA     = 0x70, /* both, Phase 0 soak: link_soak.h             */
    LINK_MSG_TEST_REPORT   = 0x71, /* both, dgram: link_test_report_t             */
};

/* Sources of LINK_MSG_RTCM_IN, the main unit's rtcm_src.h sources. */
enum {
    LINK_RTCM_NTRIP = 0,
    LINK_RTCM_BT    = 1,
    LINK_RTCM_ETH   = 2, /* the W5500's RTCM socket (AgOpenWeb's NTRIP) */
    LINK_RTCM_SOURCES
};

/* LINK_MSG_NMEA_OUT: where the sentences go on the coprocessor. */
enum {
    LINK_NMEA_BT     = 1, /* bt_send(), one sentence                      */
    LINK_NMEA_BT_LOW = 2, /* bt_send_low(), one pass-through line         */
    LINK_NMEA_UDP    = 3, /* a UDP broadcast datagram to port             */
};
#define LINK_NMEA_SKIP 0x01u /* flags, BT_LOW: bt_send_low()'s skip           */
typedef struct __attribute__((packed)) {
    uint8_t  dest;
    uint8_t  flags;
    uint16_t port;
} link_nmea_hdr_t;

/* LINK_MSG_UDP_TX: to ip:port (0.0.0.0: the subnet broadcast of each
 * network up), from the front unit's port. LINK_UDP_STAMP: the datagram is
 * a flow_link time request with this seq; send back its send time. */
#define LINK_UDP_STAMP 0x01u
#define LINK_UDP_ETH   0x02u /* on the coprocessor's W5500, not Wi-Fi */
typedef struct __attribute__((packed)) {
    uint8_t  ip[4];
    uint16_t port;
    uint8_t  flags;
    uint8_t  rsv;
    uint32_t seq;
} link_udp_tx_t;

/* LINK_MSG_UDP_RX: a datagram to the front unit's port, stamped on arrival
 * in main-unit time (valid = 0: no time fit yet, use the arrival here). */
#define LINK_VIA_WIFI 0u
#define LINK_VIA_ETH  1u
typedef struct __attribute__((packed)) {
    uint64_t t_main_us;
    uint8_t  valid;
    uint8_t  via;        /* LINK_VIA_*: the network it came in on      */
    uint8_t  ip[4];
    uint16_t port;
} link_udp_rx_t;

typedef struct __attribute__((packed)) {
    uint32_t seq;
    uint8_t  valid;
    uint64_t t_main_us;
} link_udp_stamp_t;

/* LINK_MSG_CONSOLE_STATUS: net_console_status_t without its pointer. */
typedef struct __attribute__((packed)) {
    uint8_t  enabled, lwip, connected, rsv;
    uint16_t port, peer_port;
    uint8_t  peer[4];
    uint32_t connected_s, clients, replaced, bytes_out, bytes_in, out_per_s;
    char     via[12];
} link_console_status_t;

/* LINK_MSG_GNSS_EPOCH: gnss_time_epoch()'s inputs, the time of validity in
 * main-unit time. The coprocessor finds the PPS edge it names on its own
 * PPS input (plans/ntp-server.md, "Coprocessor"). */
#define LINK_EPOCH_FROM_PPS 0x01u
#define LINK_EPOCH_SOLUTION 0x02u
typedef struct __attribute__((packed)) {
    uint64_t t_valid_main_us;
    uint32_t tow_ms;
    uint16_t week;
    int8_t   leap_s;     /* -1: none                                   */
    uint8_t  flags;      /* LINK_EPOCH_*                               */
} link_gnss_epoch_t;

/* LINK_MSG_NTP_STATUS: the coprocessor's time model (gnss_time_status_t)
 * and NTP server counters. */
typedef struct __attribute__((packed)) {
    uint8_t  state;      /* gnss_time_state_t                          */
    uint8_t  server_on;
    uint8_t  have_rate;
    uint8_t  rsv;
    int32_t  edge_age_ms;
    int32_t  rate_ppb;
    uint32_t edges, run_intervals, run_breaks, anchors, steps, pps_only_s, disp_us, gps_week;
    uint32_t epochs, matched, unmatched;  /* LINK_MSG_GNSS_EPOCH in, paired with an edge or not */
    uint32_t requests, replies, unsynced, bad, kisses, capped, off;
    uint32_t datagrams, queue_full, send_errors;
} link_ntp_status_t;

/* The main unit raised the sync line at main_us (its port_time_us()). */
typedef struct __attribute__((packed)) {
    uint64_t main_us;
    uint32_t count;
} link_sync_t;

/* The receiver's PPS edge at main_us on the main unit. */
typedef struct __attribute__((packed)) {
    uint64_t main_us;
    uint32_t count;
} link_pps_t;

/* The coprocessor's fit of main-unit time against its own clock. */
typedef struct __attribute__((packed)) {
    uint32_t pairs;        /* sync edges used                                  */
    int64_t  offset_us;    /* main time - coprocessor time at the last edge    */
    int32_t  drift_ppb;    /* main clock rate - coprocessor clock rate         */
    uint32_t resid_rms_ns; /* the fit's residuals                              */
    uint32_t resid_max_ns;
    int32_t  pps_err_ns;   /* the coprocessor's PPS stamp mapped to main time,
                            * minus the main unit's own stamp of that edge     */
    uint32_t pps_count;
} link_time_report_t;

/* The network part of the settings (plans/coprocessor-split.md,
 * "Settings"): sent by the main unit at every new session; the coprocessor
 * caches it and comes up with it even when the main unit is silent. */
#define LINK_NET_SSID_MAX 32u
#define LINK_NET_PW_MAX   63u
#define LINK_NET_HOST_MAX 31u
typedef struct __attribute__((packed)) {
    uint8_t  wifi_mode;          /* web_net_mode_t                          */
    uint8_t  reserved;
    uint16_t ap_fallback_s;
    uint16_t console_port;       /* 0 = no network console                  */
    char     ssid[LINK_NET_SSID_MAX + 1];
    char     password[LINK_NET_PW_MAX + 1];
    char     ap_ssid[LINK_NET_SSID_MAX + 1];
    char     hostname[LINK_NET_HOST_MAX + 1];
} link_settings_net_t;

/* The coprocessor's network state for the main unit's status (web_info_t). */
typedef struct __attribute__((packed)) {
    uint8_t  wifi_state;         /* web_wifi_state_t                        */
    int8_t   link_status;        /* cyw43 link state                        */
    uint8_t  main_docs;          /* bit per document cached from the main   */
    uint8_t  reserved;
    uint32_t ip;                 /* network byte order                      */
    int32_t  rssi_dbm;
    uint32_t ap_clients;
    uint32_t joins;
    uint32_t drops;
    uint32_t retry_in_s;
    uint32_t http_busy;
    uint32_t posts;              /* POSTs forwarded                         */
    uint32_t post_timeouts;      /* POSTs the main unit didn't answer       */
    char     ssid[LINK_NET_SSID_MAX + 1];
} link_co_net_t;

/* A soak test end's receive counters, once a second. */
typedef struct __attribute__((packed)) {
    uint32_t rel_msgs;     /* reliable test messages verified                  */
    uint32_t rel_bytes;
    uint32_t rel_bad;      /* wrong sequence or content: must stay 0           */
    uint32_t dg_msgs;
    uint32_t dg_lost;      /* datagram sequence gaps                           */
    uint32_t dg_bad;
} link_test_report_t;

#endif
