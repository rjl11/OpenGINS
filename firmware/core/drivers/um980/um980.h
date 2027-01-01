/*
 * Unicore UM980 / UM982 GNSS receiver driver for the Pico SDK.
 *
 *  - Receive: separates ASCII reply lines ($, #, <) from binary frames
 *    (AA 44 B5, CRC-32) on the one port, and decodes BESTNAVB, STADOPB,
 *    UNIHEADINGB (UM982 in dual-antenna mode) and VERSIONB. The receiver's
 *    own NMEA GSA and GSV (1 Hz, for SW Maps' skyplot) are handed on whole,
 *    checksum checked, to the nmea_line callback.
 *  - Antenna mode: the caller asks for single or dual. Identify combines that
 *    with the receiver found: dual needs a UM982, otherwise single is used.
 *  - PPS: the platform's edge interrupt (port_pps.h) times the rising edge, and
 *    each BESTNAV epoch gets its time of validity on the Pico clock from it.
 *  - Boot state machine (um980_cfg.c): detect the baud rate, identify the
 *    receiver, find which of its ports we are on, check its configuration, and provision it if it differs
 *    (plans/gnss-um98x-config.md).
 *
 * The driver uses only the receiver port its UART is wired to (COM1, COM2 or
 * COM3, found at boot: modules bring out different ones) and never sends
 * CONFIG RXTYPE.
 * All writes to the port go through um980_send_line() and um980_send_rtcm(),
 * the only owners of UART1 TX; both queue whole messages into the TX ring,
 * so a command and an RTCM frame never interleave.
 *
 * Runs on core 0. Not thread safe. One receiver. Error codes are below -100.
 */
#ifndef UM980_H
#define UM980_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "uart_dma.h"
#include "um980_bin.h"

#ifdef __cplusplus
extern "C" {
#endif

#define UM980_OK                 0
#define UM980_E_NO_RECEIVER   (-101) /* nothing answered at any baud rate        */
#define UM980_E_UNSUPPORTED   (-102) /* not a UM980/UM982, or firmware too old   */
#define UM980_E_COMMAND       (-103) /* a command was rejected or not answered   */
#define UM980_E_NO_REBOOT     (-104) /* no answer after FRESET / RESET           */
#define UM980_E_SIGNALGROUP   (-105) /* CONFIG does not show the signal group    */
#define UM980_E_NOT_SAVED     (-106) /* check failed after SAVECONFIG and RESET  */
#define UM980_E_RATE          (-107) /* BESTNAVB is not at 20 Hz                 */
#define UM980_E_PORT          (-108) /* no VERSIONA reply on COM1, COM2 or COM3  */

#define UM980_TARGET_BAUD        460800u
#define UM980_PRODUCT_UM982      17
#define UM980_PRODUCT_UM980      18
#define UM980_MIN_BUILD          7923u  /* UM980, MODE ROVER (manual §3.4)    */
#define UM982_MIN_BUILD          7650u  /* UM982, MODE ROVER                  */
#define UM982_SG36_MIN_BUILD     10979u /* UM982 20 Hz on SIGNALGROUP 3 6     */
#define UM980_E6HAS_MIN_BUILD    11833u /* CONFIG PPP ENABLE E6-HAS (§4.30)   */
#define UM982_E6HAS_MIN_BUILD    11826u

typedef enum {
    UM980_ST_DETECT = 0,   /* scanning baud rates with VERSIONB             */
    UM980_ST_PORT,         /* which receiver port: VERSIONA COM1, 2, 3      */
    UM980_ST_CHECK,        /* comparing CONFIG / MODE / UNILOGLIST          */
    UM980_ST_PROVISION,    /* FRESET ... SAVECONFIG, RESET                  */
    UM980_ST_PROVE_RATE,   /* after provisioning: BESTNAVB at 20 Hz         */
    UM980_ST_RUN           /* logs flow                                     */
} um980_state_t;

typedef struct {
    /* The PPS reader (port_pps_read: the last edge's port_time_us() and the
     * edge count), or NULL without a PPS wire. */
    uint32_t (*pps_read)(uint64_t *t_us);
    bool dual_antenna;     /* antenna-mode setting: true = dual (UM982 only) */
    bool verbose;          /* print state changes and replies with printf   */
    /* Each $xxGSA / $xxGSV line from the receiver with a good checksum,
     * without its "
" (called from um980_poll()); NULL = dropped. */
    void (*nmea_line)(const char *line, size_t len);
} um980_config_t;

typedef struct {
    uint32_t frames;        /* binary frames with a valid CRC               */
    uint32_t crc_errors;
    uint32_t lines;         /* ASCII lines                                  */
    uint32_t nmea_lines;    /* GSA / GSV lines handed to nmea_line          */
    uint32_t nmea_bad;      /* GSA / GSV lines with a bad checksum          */
    uint32_t nav_epochs;    /* BESTNAV frames                               */
    uint32_t nav_rate_hz;   /* BESTNAV frames in the last full second       */
    uint32_t hdg_epochs;    /* UNIHEADING frames                            */
    uint32_t pps_edges;
    uint32_t provisions;    /* completed provisioning runs                  */
    float    hdop;          /* from STADOP                                  */
    float    pdop;
    bool     dop_valid;
    bool     temp_valid;    /* from HWSTATUS (1 Hz, diagnostics only)       */
    float    temp_c;
    float    supply_v[3];   /* HWSTATUS DC09, DC10, DC18                    */
    uint64_t temp_t_us;     /* arrival of the last valid HWSTATUS           */
    uint32_t rtcm_frames;   /* RTCM frames queued for the receiver          */
    uint32_t rtcm_dropped;  /* refused: not in RUN, or the TX ring full     */
} um980_stats_t;

typedef struct {
    um980_config_t cfg;
    uart_dma_t    *port;

    um980_bin_rx_t rx;     /* receive framer                                */

    /* Identity (valid once model != 0). */
    int      model;        /* UM980_PRODUCT_*, 0 = not identified           */
    uint32_t build;
    char     sw_version[33];
    char     serial[66];

    /* Effective antenna mode, set at Identify from cfg.dual_antenna and the
     * model. */
    bool     dual;         /* UM982 with both antennas                      */
    bool     dual_refused; /* dual was asked for, but a UM980 is fitted     */
    const char *sg_cmd;    /* "CONFIG SIGNALGROUP ..." for this mode        */

    /* Latest UNIHEADING, handed out once by um980_take_heading(). */
    um980_heading_t hdg;
    bool     hdg_new;

    /* State machine (um980_cfg.c). */
    um980_state_t state;
    int       last_error;
    unsigned  baud;
    unsigned  baud_idx;
    uint8_t   own_port;      /* receiver port our UART is on, 1-3; 0 = unknown */
    bool      port_answer;   /* a VERSIONA log arrived                       */
    bool      port_seen;     /* the port asked for has answered once         */
    unsigned  step;
    unsigned  retries;
    unsigned  script_pc;
    unsigned  provision_attempts;
    uint64_t  deadline_us;
    uint64_t  step_deadline_us;
    uint64_t  last_line_us;
    bool      proving;       /* in the saved-config proof after provisioning */
    bool      degraded;      /* provisioning failed twice; running as found  */
    bool      got_version;
    int       reply;         /* 0 none, 1 OK, -1 error                       */
    bool      reply_seen_ok;
    uint32_t  cfg_seen;      /* target items found in the CONFIG reply       */
    bool      cfg_bad;       /* an item is present with another value        */
    uint32_t  cfg_listed;    /* target items in the reply, any value        */
    bool      nmea_listed;   /* GPGSA and GPGSV 1 both in UNILOGLIST    */
    bool      hwstatus_listed; /* HWSTATUSB 1 in UNILOGLIST           */
    bool      mode_ok;
    int       log_count;     /* count line of UNILOGLIST, -1 = not seen      */
    int       log_lines;
    uint32_t  log_seen;
    bool      log_bad;
    int       log_extra;     /* listed observation / ephemeris logs (ignored) */
    uint32_t  win_nav0;

    /* Raw observations for the SD log (um980_set_obs()), in RAM only. */
    uint8_t   obs_hz_want;   /* 0 = off                                      */
    uint8_t   obs_hz_sent;   /* what the receiver has; 0xFF = unknown         */
    uint8_t   obs_pc;        /* next command of the sequence                  */

    uint64_t  rate_win_end_us;
    uint32_t  rate_count;

    um980_stats_t stats;
} um980_t;

/* The port must already be initialised (any baud). */
void um980_init(um980_t *g, uart_dma_t *port, const um980_config_t *cfg);

/* Call in a loop from the core 0 main loop until it returns false. Returns
 * true and fills *out for every BESTNAV epoch received in state RUN. When no
 * more data is waiting it runs one step of the state machine and returns
 * false. */
bool um980_poll(um980_t *g, um980_nav_t *out);

/* Returns true once for each UNIHEADING epoch received in state RUN. Call it
 * after um980_poll(). */
bool um980_take_heading(um980_t *g, um980_heading_t *out);

/* Starts detection and provisioning again (the "Reconfigure GNSS" action). */
void um980_reconfigure(um980_t *g);

/* Raw observations on our port for post-processing (the SD log's RAW_GNSS,
 * plans/sd-card-logging.md): OBSVMCMPB at hz (1, 2, 5 or 10; 0 = off) and the
 * GPS, GLONASS, Galileo, BDS (B1I and B1C) and QZSS ephemerides on change,
 * sent in state RUN only and never saved, so the boot check (which ignores
 * these logs in UNILOGLIST) is unchanged. Applied again after every
 * detection or provisioning. */
void um980_set_obs(um980_t *g, unsigned hz);

/* Queues one command line (CR LF is added). */
bool um980_send_line(um980_t *g, const char *line);

/* Queues one whole RTCM frame for the receiver (plans/rtcm-over-bluetooth.md).
 * Accepted only in state RUN, so corrections never mix into detection or
 * provisioning; false (nothing queued) otherwise or when the TX ring is
 * full. Counted in um980_stats(): rtcm_frames, rtcm_dropped. */
bool um980_send_rtcm(um980_t *g, const uint8_t *frame, size_t len);

static inline um980_state_t um980_state(const um980_t *g) { return g->state; }
static inline const um980_stats_t *um980_stats(const um980_t *g) { return &g->stats; }
static inline int um980_last_error(const um980_t *g) { return g->last_error; }
/* UM980_PRODUCT_UM980 / _UM982, or 0 while not identified. */
static inline int um980_model(const um980_t *g) { return g->model; }
/* The receiver port our UART is on (1 = COM1), or 0 while not known. */
static inline unsigned um980_port(const um980_t *g) { return g->own_port; }
/* Effective antenna mode, valid once um980_model() != 0. */
static inline bool um980_dual(const um980_t *g) { return g->dual; }
/* Dual antenna was asked for, but the receiver is a UM980. */
static inline bool um980_dual_refused(const um980_t *g) { return g->dual_refused; }

const char *um980_state_name(um980_state_t s);
const char *um980_strerror(int err);

/* ---- Internal, shared between um980.c and um980_cfg.c ------------------ */
void um980_cfg_init(um980_t *g, uint64_t now);
void um980_cfg_step(um980_t *g, uint64_t now);
void um980_cfg_on_line(um980_t *g, const char *line, uint64_t now);
void um980_cfg_on_version(um980_t *g, uint32_t product, const char *sw, const char *psn);

#ifdef __cplusplus
}
#endif

#endif /* UM980_H */
