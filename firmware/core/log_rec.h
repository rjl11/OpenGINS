/*
 * Log records: every sensor sample, the INSLIB output, the wheel-speed
 * edges, the optical-flow link and (SD only) the raw sensor bytes, built once
 * as framed binary records and handed to every sink that wants them: the USB
 * log (app/usb_log.c) and the SD card (app/sd_log.c).
 * plans/sd-card-logging.md; firmware/tools/field_log.py reads both.
 *
 * Record frame (little-endian):
 *   0  u8   sync0  LOG_SYNC0 (0xA7)
 *   1  u8   sync1  LOG_SYNC1 (0x4C)
 *   2  u8   type   LOG_*
 *   3  u8   len    payload bytes N
 *   4  N    payload
 *   4+N u16 crc    CRC-16/CCITT-FALSE over bytes 2 .. 3+N (flow_link_crc16)
 * Payloads are listed at the LOG_* types below; field_log.py has the same
 * layouts. Times are port_time_us() (time_us_64() on the Pico).
 *
 * GNSS time: the Pico clock restarts at 0 when it reboots, so each GNSS
 * record carries both clocks (t_valid on the Pico clock from PPS, and
 * week / tow_ms), and once a second, on the PPS-tagged epoch at a whole
 * second, a TIME record gives the same pair with the leap seconds (GPS - UTC).
 *
 * Sinks: each says which record types it takes (a bit per type, 0 = off) and
 * how much room it has. A record that does not fit a sink is dropped for that
 * sink only and counted; before its next record the sink gets a DROPPED record
 * saying how many bytes and records it lost. A slow sink never makes another
 * drop.
 *
 * Platform-free (shared with the Teensy port). Core 0 only, not thread safe.
 */
#ifndef LOG_REC_H
#define LOG_REC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "flow_io_types.h"
#include "nav_api.h"
#include "um980.h"

#define LOG_SYNC0       0xA7u
#define LOG_SYNC1       0x4Cu
#define LOG_VERSION     4u /* 2: TIME, 3: LIDAR, 4: SD records (CONFIG .. NAV_DEBUG) */
#define LOG_FRAME_MAX   (4u + 255u + 2u)
#define LOG_SINKS_MAX   4u

enum {
    LOG_START       = 1,  /* u8 version, u64 t_us, u32 sys_hz, char name[]                     */
    LOG_TEXT        = 2,  /* printf output                                                     */
    LOG_IMU         = 3,  /* u64 t, f32 dt, f32 gyr[3] (as sent to INSLIB: learned correction
                             applied), f32 acc[3], f32 mag[3], u8 flags (1 mag_new, 2 gap)      */
    LOG_GNSS        = 4,  /* BESTNAV, see log_rec.c                                            */
    LOG_HEADING     = 5,  /* UNIHEADING, see log_rec.c                                         */
    LOG_BARO        = 6,  /* u64 t, f32 pressure_pa, f32 temperature_c                         */
    LOG_NAV         = 7,  /* INSLIB output at 10 Hz (also while core 1 publishes faster)       */
    LOG_SPEED_EDGES = 8,  /* u64 t_base, then (u32 dt_us, u8 levels) per edge (pulse_in.h)     */
    LOG_FLOW_EVENT  = 9,  /* u64 t, u32 seq, u8 kind (FLOW_EV_*), u8 level                     */
    LOG_FLOW_FRAME  = 10, /* u64 t_arrival, u8 msg type, then the message payload              */
    LOG_DROPPED     = 11, /* u32 bytes, u32 records lost by this sink since its last DROPPED   */
    LOG_TIME        = 12, /* u64 t (the PPS edge), u16 week, u32 tow_ms, u8 leap_s             */
    LOG_LIDAR       = 13, /* u64 t, f32 range_m, u16 amp, u8 status (tfluna_status_t)          */
    /* Version 4. */
    LOG_CONFIG      = 14, /* u8 kind (LOG_CFG_*), u16 offset, u16 total, data: one piece of a
                             blob of total bytes; field_log.py joins the pieces                */
    LOG_RAW_IMU     = 15, /* u64 t (the UART snapshot all bytes arrived before), TM210 bytes;
                             or, with the ISM330DHCX (CONFIG imu=ISM330DHCX), t = the FIFO
                             read's start and its 7-byte FIFO words, whole words only       */
    LOG_RAW_GNSS    = 16, /* u64 t, bytes from the receiver's COM1 (UART1 RX)                  */
    LOG_RTCM_IN     = 17, /* u64 t, u8 source (RTCM_SRC_*), bytes of one RTCM frame forwarded
                             to the receiver (a long frame takes several records)             */
    LOG_FILE        = 18, /* SD: u32 nonce, u32 file number, u32 part (files this log so far),
                             u32 size_mib; the first record of each SD file                   */
    LOG_MARK        = 19, /* SD: u32 nonce, u32 seq, then padding to the end of a 512-byte
                             block; records up to a MARK with the file's nonce are
                             confirmed (field_log.py)                                          */
    LOG_NAV_DEBUG   = 20, /* SD, with NAV at 10 Hz: the filter's view for tuning (nav_debug_t),
                             see log_rec.c                                                     */
    LOG_TYPE_COUNT
};

/* LOG_CONFIG kinds. */
enum {
    LOG_CFG_TEXT     = 1, /* "key=value\n" lines: firmware, build, receiver, IMU             */
    LOG_CFG_SETTINGS = 2, /* u16 settings version, then settings_t as saved                   */
};

#define LOG_BIT(t) (1u << (t))
/* What the USB log carries (no raw bytes, no CONFIG). */
#define LOG_TYPES_USB  (LOG_BIT(LOG_START) | LOG_BIT(LOG_TEXT) | LOG_BIT(LOG_IMU) | LOG_BIT(LOG_GNSS) |       \
                        LOG_BIT(LOG_HEADING) | LOG_BIT(LOG_BARO) | LOG_BIT(LOG_NAV) | LOG_BIT(LOG_SPEED_EDGES) | \
                        LOG_BIT(LOG_FLOW_EVENT) | LOG_BIT(LOG_FLOW_FRAME) | LOG_BIT(LOG_DROPPED) |             \
                        LOG_BIT(LOG_TIME) | LOG_BIT(LOG_LIDAR))

typedef struct log_sink {
    uint32_t (*space)(void *ctx);                           /* free bytes now */
    void (*put)(void *ctx, const uint8_t *p, uint32_t n);   /* n <= space()   */
    void *ctx;
    uint32_t types;          /* LOG_BIT() of each type taken; 0 = off */
    /* drops, kept by log_rec */
    uint32_t drop_bytes, drop_recs;             /* since the last DROPPED sent */
    uint32_t drop_total, drop_recs_total;       /* since log_rec_sink_reset()  */
} log_sink_t;

void log_rec_init(void);

/* Adds a sink (kept by pointer, up to LOG_SINKS_MAX). Its types may change
 * at any time. */
void log_rec_add_sink(log_sink_t *s);
/* Clears a sink's drop counters (at its log start). */
void log_rec_sink_reset(log_sink_t *s);

/* True when some sink takes this type: callers may skip building a record. */
bool log_rec_wants(unsigned type);

/* Builds the frame into out (LOG_FRAME_MAX bytes); returns its length. */
uint32_t log_rec_frame(uint8_t *out, unsigned type, const uint8_t *payload, uint32_t len);

/* One record to every sink that takes its type; to one sink only. */
void log_rec_put(unsigned type, const uint8_t *payload, uint32_t len);
void log_rec_put_to(log_sink_t *s, unsigned type, const uint8_t *payload, uint32_t len);

/* The START record to one sink, at its log start. */
void log_rec_start(log_sink_t *s, uint64_t t_us, uint32_t sys_hz);

/* Flushes speed edges older than 50 ms. Call every main-loop pass. */
void log_rec_poll(uint64_t now);

/* Records. Each does nothing when no sink takes its type. */
void log_rec_text(const char *buf, uint32_t len);
void log_rec_imu(const nav_imu_t *n, bool gap);
void log_rec_gnss(const um980_nav_t *g);
void log_rec_heading(const um980_heading_t *h);
void log_rec_baro(uint64_t t_us, float pressure_pa, float temperature_c);
void log_rec_lidar(uint64_t t_us, float range_m, uint16_t amp, uint8_t status);
void log_rec_nav(const nav_output_t *o);
void log_rec_nav_debug(const nav_output_t *o);
void log_rec_speed_edge(uint64_t t_us, uint8_t levels);
void log_rec_flow_event(const flow_event_t *e);
void log_rec_flow_frame(const flow_frame_t *f);
/* LOG_RAW_IMU / LOG_RAW_GNSS: bytes split into records of at most 247. */
void log_rec_raw(unsigned type, uint64_t t_us, const uint8_t *p, uint32_t n);
void log_rec_rtcm_in(uint64_t t_us, unsigned src, const uint8_t *frame, uint32_t len);
/* LOG_CONFIG to one sink (NULL: to all), split into pieces. */
void log_rec_config(log_sink_t *s, unsigned kind, const uint8_t *data, uint32_t total);

#endif /* LOG_REC_H */
