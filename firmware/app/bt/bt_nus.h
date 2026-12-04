/*
 * Bluetooth LE link to SW Maps on Android (plans/rtcm-over-bluetooth.md):
 * the Nordic UART Service (NUS) on the CYW43439 through BTstack, started on
 * the survey pole. One phone at a time.
 *
 *  - TX (notify): NMEA out, $GNGGA, $GNRMC and $GNGST at 10 Hz from main.c
 *    (nmea_out.h) and the receiver's GSA and GSV at 1 Hz, queued whole
 *    lines with bt_send().
 *  - RX (write): RTCM in from SW Maps' NTRIP client, in arbitrary chunks.
 *    The BTstack callback (the cyw43_arch background interrupt on core 0)
 *    only copies them into a ring; bt_poll() puts them back into
 *    CRC-checked frames (rtcm_frame.h) and hands each to the rtcm_out
 *    callback, which passes it through the correction-source arbiter
 *    (rtcm_src.h, source "bluetooth") to the receiver's COM1, as eth.c does.
 *
 * Advertised as "OpenGINS-xxxx" (the last two bytes of the board ID), with
 * the NUS UUID in the scan response. No pairing or bonding is asked for.
 * Core 0 only; radio_init() (radio.h) must have succeeded first.
 */
#ifndef BT_NUS_H
#define BT_NUS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "eth.h" /* eth_rtcm_out_fn: the same RTCM callback as Ethernet's */

typedef struct {
    bool     running;          /* bt_init() succeeded                          */
    bool     connected;        /* a central is connected                       */
    bool     subscribed;       /* it turned TX notifications on: NMEA flows    */
    uint16_t mtu;              /* ATT MTU of the connection                    */
    uint32_t connections;      /* since boot                                   */
    char     name[16];         /* advertised name                              */
    uint32_t tx_lines;         /* NMEA sentences queued                        */
    uint32_t tx_dropped;       /* sentences dropped: the TX ring was full      */
    uint32_t tx_bytes;         /* bytes sent in notifications                  */
    uint32_t rx_bytes;         /* bytes written to RX                          */
    uint32_t rx_overflow;      /* RX bytes lost: the ring was full             */
    uint32_t rx_long_writes;   /* long writes (Prepare + Execute) put together */
    uint32_t rtcm_frames;      /* good frames                                  */
    uint32_t rtcm_crc_errors;
    uint32_t rtcm_forwarded;   /* queued for COM1                              */
    uint32_t rtcm_dropped;     /* not selected: another source is active       */
    uint32_t rtcm_refused;     /* selected, refused by the receiver            */
    unsigned rtcm_last_type;   /* message number of the last good frame        */
    int32_t  rtcm_age_ms;      /* since the last RX write, -1 = none yet       */
} bt_status_t;

/* Sets up BTstack (ATT server, NUS, advertising) and powers Bluetooth on.
 * rtcm_out gets every good RTCM frame. Returns false if the radio is not
 * running. */
bool bt_init(eth_rtcm_out_fn rtcm_out);

/* The RTCM ring into frames. Call from the main loop; true if it worked. */
bool bt_poll(uint64_t now);

/* A phone is connected with TX notifications on. */
bool bt_subscribed(void);

/* Queues one whole NMEA sentence for TX. False (and counted) if it does
 * not fit, or nobody is subscribed (not counted). */
bool bt_send(const char *line, size_t len);

void bt_get_status(bt_status_t *st, uint64_t now);

#endif
