/*
 * u-blox ZED-F9P GNSS receiver driver for the Pico SDK (single antenna,
 * plans/gnss-ublox-f9p.md). Its counterpart for the Unicore receivers is
 * firmware/core/drivers/um980.
 *
 *  - Receive: UBX frames and NMEA lines on the one port (ubx.h). Each
 *    NAV-PVT epoch is handed out with the NAV-HPPOSLLH of the same epoch
 *    merged in. The receiver's own NMEA GSA and GSV (1 Hz) go, checksum
 *    checked, to the nmea_line callback.
 *  - PPS: the time pulse (1 Hz, rising edge on the GPS second) time-tags each
 *    epoch on the Pico clock, as in the um980 driver.
 *  - Boot state machine: detect the baud rate with MON-VER, read the target
 *    keys from the RAM layer with CFG-VALGET, write them to RAM + BBR + flash
 *    with CFG-VALSET when any differs (the baud rate last, on its own), and
 *    read them back. Only the RAM layer is ever read: back-to-back flash-layer
 *    reads reset an HPG 1.13 receiver (bench 2026-12-04).
 *  - RTCM in: whole frames, through the NavIC MSM epoch fix (rtcm_msm.h).
 *
 * The driver uses only UART1. All writes to the port go through it, as whole
 * messages, so a command and an RTCM frame never interleave.
 *
 * Runs on core 0. Not thread safe. One receiver. Error codes are below -100.
 */
#ifndef UBLOX_F9P_H
#define UBLOX_F9P_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rtcm_msm.h"
#include "uart_dma.h"
#include "ubx.h"

#ifdef __cplusplus
extern "C" {
#endif

#define F9P_OK                0
#define F9P_E_NO_RECEIVER   (-121) /* no MON-VER answer at any baud rate      */
#define F9P_E_UNSUPPORTED   (-122) /* MON-VER does not say ZED-F9P            */
#define F9P_E_COMMAND       (-123) /* a CFG message was NAKed or not answered */
#define F9P_E_NOT_SAVED     (-124) /* keys still differ after writing them    */

#define F9P_TARGET_BAUD     460800u

typedef enum {
    F9P_ST_DETECT = 0,   /* scanning baud rates with MON-VER                */
    F9P_ST_CHECK,        /* reading the target keys from RAM                */
    F9P_ST_PROVISION,    /* CFG-VALSET to RAM + BBR + flash                 */
    F9P_ST_RUN           /* NAV-PVT flows                                   */
} f9p_state_t;

typedef struct {
    /* The PPS reader (port_pps_read: the last edge's port_time_us() and the
     * edge count), or NULL without a PPS wire. */
    uint32_t (*pps_read)(uint64_t *t_us);
    uint8_t dyn_model;   /* UBX_DYN_*, by platform                          */
    bool    verbose;     /* print state changes with printf                 */
    /* Each $xxGSA / $xxGSV line with a good checksum, without CR LF (called
     * from f9p_poll()); NULL = dropped. */
    void (*nmea_line)(const char *line, size_t len);
} f9p_config_t;

/* One epoch: NAV-PVT (+ HPPOSLLH) with its time on the Pico clock. */
typedef struct {
    uint64_t  t_arrival_us; /* Pico time when the NAV-PVT frame was read    */
    uint64_t  t_valid_us;   /* Pico time of validity (PPS), else = arrival  */
    bool      t_from_pps;
    ubx_nav_t nav;
    bool      pos_usable;   /* gnssFixOK, a 3D fix, satellites, sane accuracy */
    bool      vel_usable;
} f9p_nav_t;

typedef struct {
    uint32_t frames;        /* UBX frames with a good checksum              */
    uint32_t ck_errors;
    uint32_t nmea_lines;    /* GSA / GSV lines handed to nmea_line          */
    uint32_t nmea_bad;
    uint32_t nav_epochs;    /* NAV-PVT frames                               */
    uint32_t hp_epochs;     /* of which with NAV-HPPOSLLH merged            */
    uint32_t nav_rate_hz;   /* NAV-PVT frames in the last full second       */
    uint32_t pps_edges;
    uint32_t provisions;    /* completed CFG-VALSET runs                    */
    uint32_t naks;
    uint32_t rtcm_frames;   /* RTCM frames queued for UART1                 */
    uint32_t rtcm_dropped;  /* refused: not in RUN, or the TX ring full     */
    bool     temp_valid;    /* from MON-SYS, polled in RUN (HPG 1.50+)      */
    float    temp_c;        /* receiver temperature, ±2 °C                  */
    uint8_t  cpu_load_pct;  /* MON-SYS cpuLoad                              */
    uint64_t temp_t_us;     /* arrival of the last MON-SYS                  */
} f9p_stats_t;

typedef struct {
    f9p_config_t cfg;
    uart_dma_t  *port;
    ubx_rx_t     rx;

    char      fwver[25];    /* "HPG 1.13", valid once identified            */
    char      mod[27];      /* "ZED-F9P"                                    */
    bool      identified;
    float     last_pdop;    /* from the last NAV-PVT, 0 before one          */

    ubx_cfg_item_t target[UBX_TARGET_COUNT];

    /* Epoch being joined: NAV-PVT waits for its NAV-HPPOSLLH. */
    f9p_nav_t pend;
    bool      pend_valid;
    f9p_nav_t ready;        /* complete, handed out by the next poll        */
    bool      ready_valid;

    /* State machine. */
    f9p_state_t state;
    int       last_error;
    unsigned  baud;
    unsigned  baud_idx;
    unsigned  step;         /* chunk / phase within a state                 */
    unsigned  retries;
    unsigned  provision_attempts;
    bool      proving;      /* checking after a provision                   */
    bool      degraded;     /* running with a configuration that differs    */
    uint64_t  deadline_us;
    uint64_t  last_rx_us;   /* last good frame                              */
    uint8_t   want_cls, want_id;  /* the CFG message waiting for its ACK    */
    int       ack;          /* 0 none, 1 ACK, -1 NAK                        */
    bool      got_reply;    /* CFG-VALGET data for the current chunk        */
    uint64_t  seen, bad;    /* per chunk, from ubx_valget_compare()         */
    bool      any_bad;      /* over the whole check                         */

    rtcm_msm_t msm;
    uint8_t   tx[600];      /* a CFG-VALSET of 63 items is 516 bytes         */

    uint64_t  sys_next_us;  /* next MON-SYS poll                            */
    unsigned  sys_unanswered; /* polls without a reply; stops at 3        */

    uint64_t  rate_win_end_us;
    uint32_t  rate_count;

    /* Raw observations for the SD log (f9p_set_obs()), in RAM only. */
    uint8_t   obs_hz_want;  /* 0 = off                                      */
    uint8_t   obs_hz_sent;  /* what the receiver has; 0xFF = unknown         */

    f9p_stats_t stats;
} f9p_t;

/* The port must already be initialised (any baud). */
void f9p_init(f9p_t *g, uart_dma_t *port, const f9p_config_t *cfg);

/* Call in a loop from the core 0 main loop until it returns false. Returns
 * true and fills *out for every epoch received in state RUN. When no more
 * data is waiting it runs one step of the state machine and returns false. */
bool f9p_poll(f9p_t *g, f9p_nav_t *out);

/* Starts detection and the configuration check again. */
void f9p_reconfigure(f9p_t *g);

/* Queues one whole RTCM frame for UART1, through the MSM epoch fix.
 * Accepted only in state RUN; false otherwise or when the TX ring is full. */
bool f9p_send_rtcm(f9p_t *g, const uint8_t *frame, size_t len);

/* Raw observations on UART1 for post-processing (the SD log's RAW_GNSS,
 * plans/sd-card-logging.md): UBX-RXM-RAWX at hz (1, 2, 5 or 10; 0 = off) and
 * UBX-RXM-SFRBX (the navigation data), by CFG-VALSET to the RAM layer only,
 * in state RUN. These keys are not in the target list, so the boot check is
 * unchanged. Applied again after every detection or provisioning. */
void f9p_set_obs(f9p_t *g, unsigned hz);

static inline f9p_state_t f9p_state(const f9p_t *g) { return g->state; }
static inline const f9p_stats_t *f9p_stats(const f9p_t *g) { return &g->stats; }
static inline int f9p_last_error(const f9p_t *g) { return g->last_error; }
static inline bool f9p_identified(const f9p_t *g) { return g->identified; }
static inline const rtcm_msm_t *f9p_msm(const f9p_t *g) { return &g->msm; }

const char *f9p_state_name(f9p_state_t s);
const char *f9p_strerror(int err);

#ifdef __cplusplus
}
#endif

#endif /* UBLOX_F9P_H */
