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
 * Record frame (little-endian):
 *   0  u8   sync0  USB_LOG_SYNC0 (0xA7)
 *   1  u8   sync1  USB_LOG_SYNC1 (0x4C)
 *   2  u8   type   USB_LOG_*
 *   3  u8   len    payload bytes N
 *   4  N    payload
 *   4+N u16 crc    CRC-16/CCITT-FALSE over bytes 2 .. 3+N (flow_link_crc16)
 * Payloads are listed at the USB_LOG_* types below; field_log.py has the
 * same layouts. Times are time_us_64() on the Pico.
 *
 * GNSS time: time_us_64() restarts at 0 when the Pico reboots, so each
 * GNSS record carries both clocks (t_valid on the Pico clock from PPS, and
 * week / tow_ms), and once a second, on the PPS-tagged epoch at a whole
 * second, a TIME record gives the same pair with the leap seconds (GPS - UTC).
 * field_log.py decode maps every Pico time to GPS time from these, per log
 * session (each START), so logs from before and after a reboot line up.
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
 * Both need the host to raise DTR: the SDK's stdio USB reads and writes only
 * then.
 *
 * Core 0 only.
 */
#ifndef USB_LOG_H
#define USB_LOG_H

#include <stdbool.h>
#include <stdint.h>

#include "eth.h" /* eth_rtcm_out_fn */
#include "flow_io.h"
#include "nav_api.h"
#include "pulse_in.h"
#include "um980.h"

#define USB_LOG_SYNC0   0xA7u
#define USB_LOG_SYNC1   0x4Cu
#define USB_LOG_VERSION 3u /* 2: TIME record, 3: LIDAR record */

enum {
    USB_LOG_START       = 1,  /* u8 version, u64 t_us, u32 sys_hz, char name[]                     */
    USB_LOG_TEXT        = 2,  /* printf output                                                     */
    USB_LOG_IMU         = 3,  /* u64 t, f32 dt, f32 gyr[3] (as sent to INSLIB: learned correction
                                 applied), f32 acc[3], f32 mag[3], u8 flags (1 mag_new, 2 gap)   */
    USB_LOG_GNSS        = 4,  /* BESTNAV, see usb_log.c                                            */
    USB_LOG_HEADING     = 5,  /* UNIHEADING, see usb_log.c                                         */
    USB_LOG_BARO        = 6,  /* u64 t, f32 pressure_pa, f32 temperature_c                         */
    USB_LOG_NAV         = 7,  /* INSLIB output at 10 Hz (also while core 1 publishes faster)       */
    USB_LOG_SPEED_EDGES = 8,  /* u64 t_base, then (u32 dt_us, u8 levels) per edge (pulse_in.h)     */
    USB_LOG_FLOW_EVENT  = 9,  /* u64 t, u32 seq, u8 kind (FLOW_EV_*), u8 level                     */
    USB_LOG_FLOW_FRAME  = 10, /* u64 t_arrival, u8 msg type, then the message payload              */
    USB_LOG_DROPPED     = 11, /* u32 bytes, u32 records lost since the last DROPPED                */
    USB_LOG_TIME        = 12, /* u64 t (the PPS edge), u16 week, u32 tow_ms, u8 leap_s, see below    */
    USB_LOG_LIDAR       = 13, /* u64 t, f32 range_m, u16 amp, u8 status (tfluna_status_t)           */
};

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

/* Records. Each does nothing while the log is off. */
void usb_log_imu(const nav_imu_t *n, bool gap);
void usb_log_gnss(const um980_nav_t *g);
void usb_log_heading(const um980_heading_t *h);
void usb_log_baro(uint64_t t_us, float pressure_pa, float temperature_c);
void usb_log_lidar(uint64_t t_us, float range_m, uint16_t amp, uint8_t status);
void usb_log_nav(const nav_output_t *o);
void usb_log_speed_edge(const pulse_edge_t *e);
void usb_log_flow_event(const flow_event_t *e);
void usb_log_flow_frame(const flow_frame_t *f);

#endif /* USB_LOG_H */
