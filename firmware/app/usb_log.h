/*
 * USB log mode: every sensor sample, the INSLIB output, the wheel-speed
 * edges and the optical-flow link, streamed as framed binary records on the
 * USB CDC port for field tests (plans/wheel-odometry-aiding.md, "Field
 * testing"). firmware/tools/field_log.py records and decodes it.
 *
 * Off at boot. A line "log on" sent to the USB port turns it on, "log off"
 * turns it off; it also goes off when the host drops DTR for 2 s. While it is
 * on, everything printf() writes (the 1 s status report, driver messages)
 * goes into TEXT records in the same stream, so nothing interleaves with the
 * binary data.
 *
 * The records and their frame are log_rec.h's (core/log_rec.c builds them
 * once for every sink); this log takes LOG_TYPES_USB, not the SD card's raw
 * records.
 *
 * The records go into a RAM ring and leave through the CDC port as fast as
 * the host takes them; when the ring is full, records are dropped and a
 * DROPPED record says how many bytes were lost.
 *
 * NMEA mode (the web setting nmea_usb, or the USB command "nmea on" /
 * "nmea off" until the next save or reboot): the port carries only NMEA
 * (the NMEA stream at settings_t.nmea_rate_hz, and the receiver's GSA and
 * GSV, e.g. for SW Maps on a phone on USB), whole sentences from
 * usb_log_nmea() through the same ring; printf output (the status report,
 * driver messages) is dropped meanwhile, so the phone gets a clean stream.
 * The log mode takes precedence while it is on.
 *
 * RTCM in: every byte read from the port also goes through an RTCM 3 framer
 * (rtcm_frame.h); each good frame goes to the rtcm_out callback (the
 * correction-source arbiter, source "usb"), as SW Maps sends its NTRIP
 * corrections down the same USB link. Text commands keep working; lines
 * with binary bytes, or while RTCM is arriving, are not answered as unknown.
 *
 * usb_log_text_apply() also routes printf into TEXT records while only the
 * SD log (sd_log.h) takes them.
 *
 * Both need the host to raise DTR: the SDK's stdio USB reads and writes only
 * then.
 *
 * The network console (net_console.h, plans/network-serial-port.md) is a
 * second end of the same stream: the same text (and, for a new client, what
 * the ring still holds of it, up to 16 KB: the ring is idle in text mode), the same log records and NMEA, the same commands and
 * RTCM in (its own framer, the same correction source "usb"). The mode is
 * one for both ends: "log on" from either turns the log on for both. Each
 * end has its own cursor on the ring (log_fan.h): a slow client skips whole
 * records (and gets a DROPPED record) instead of making USB drop. A client
 * that joins a running log, or sends "log on" again, gets a START record of
 * its own. The log goes off after 2 s with no host on either end.
 *
 * Core 0 only.
 */
#ifndef USB_LOG_H
#define USB_LOG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "eth.h" /* eth_rtcm_out_fn */

typedef struct {
    bool     on;
    uint32_t bytes_per_s;   /* sent to the host, last full second */
    uint32_t dropped_bytes; /* since log on                        */
    uint32_t dropped_recs;
    uint32_t ring_max;      /* highest ring fill since log on [bytes] */
    bool     nmea_on;       /* NMEA mode                               */
    uint32_t nmea_lines;    /* sentences queued in NMEA mode           */
    uint32_t nmea_dropped;  /* sentences dropped: the ring was full    */
    uint32_t rtcm_frames;   /* good RTCM frames read from the port     */
    uint32_t rtcm_crc_errors;
    uint32_t rtcm_forwarded;
    uint32_t rtcm_dropped;  /* not selected: another source is active  */
    uint32_t rtcm_refused;
    unsigned rtcm_last_type;
    int32_t  rtcm_age_ms;   /* since the last good frame, -1 = none    */
} usb_log_status_t;

/* The network console's end of the stream. */
typedef struct {
    uint32_t stream_skipped_bytes; /* log records / NMEA lines skipped: the client was slow */
    uint32_t stream_skipped_units;
    uint32_t text_dropped;         /* printf bytes from interrupts lost (their 256 B buffer) */
    uint32_t rtcm_frames, rtcm_crc_errors, rtcm_forwarded, rtcm_dropped, rtcm_refused;
} usb_log_net_status_t;

void usb_log_init(void);

/* Where RTCM frames read from the port go (NULL: dropped). */
void usb_log_set_rtcm(eth_rtcm_out_fn rtcm_out);

/* NMEA mode on or off (see above). */
void usb_log_set_nmea(bool on);
bool usb_log_nmea_on(void);

/* Queues one whole NMEA sentence (with its "\r\n") in NMEA mode; false if
 * the mode is off, the log is on, no host has DTR up, or the ring is full
 * (counted). */
bool usb_log_nmea(const char *line, size_t len);

/* Reads commands from the host, sends what the ring holds, flushes old
 * speed edges. Call on every main-loop pass. Returns true if it did work. */
bool usb_log_poll(uint64_t now);

bool usb_log_on(void);
void usb_log_status(usb_log_status_t *out, uint64_t now);
void usb_log_net_status(usb_log_net_status_t *out);

/* printf into TEXT records while some log sink takes them, on USB
 * otherwise (unless this log or NMEA mode is on). Call after a sink's types
 * change. */
void usb_log_text_apply(void);

#endif /* USB_LOG_H */
