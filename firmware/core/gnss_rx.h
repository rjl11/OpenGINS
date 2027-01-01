/*
 * The GNSS receiver on UART1, whichever it is: a Unicore UM980 / UM982
 * (core/drivers/um980) or a u-blox ZED-F9P (core/drivers/ublox_f9p,
 * plans/gnss-ublox-f9p.md).
 *
 * At boot the two drivers take turns searching the baud rates, the um980
 * first, until one finds its receiver; that driver then owns the port until
 * reboot. F9P epochs are handed out in the um980_nav_t form the rest of the
 * firmware already takes, so nothing downstream knows which receiver it is:
 *  - pos_type: RTK fixed / float from carrSoln, DGNSS from diffSoln, else
 *    single (UM980_TYPE_*), so the sigma floors and the GGA quality apply;
 *  - sigmas: hAcc for north and east each, vAcc up, sAcc for the speeds
 *    (the receiver's figures, optimistic on the bench; the floors still
 *    apply);
 *  - course and speed from the NED velocity, not headMot, which the F9P
 *    doesn't update below 10 cm/s;
 *  - the correction age from the last RTCM frame forwarded (HPG 1.13 leaves
 *    NAV-PVT's at "not available");
 *  - HDOP: the F9P sends PDOP only; HDOP <= PDOP, so it stands in.
 *
 * Runs on core 0. Not thread safe.
 */
#ifndef GNSS_RX_H
#define GNSS_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ublox_f9p.h"
#include "um980.h"

typedef enum {
    GNSS_RX_SEARCH = 0,   /* nobody has answered yet                       */
    GNSS_RX_UM98X,
    GNSS_RX_F9P,
} gnss_rx_kind_t;

typedef struct {
    int  pps_pin;
    bool dual_antenna;    /* antenna-mode setting (UM982 only)             */
    uint8_t f9p_dyn_model; /* UBX_DYN_* for the platform                   */
    void (*nmea_line)(const char *line, size_t len);
} gnss_rx_config_t;

/* The figures both drivers have, for the status report. */
typedef struct {
    uint32_t nav_rate_hz;
    uint32_t crc_errors;
    uint32_t pps_edges;
    uint32_t nmea_lines, nmea_bad;
    uint32_t rtcm_frames, rtcm_dropped;
    bool     dop_valid;
    float    hdop;        /* the F9P: PDOP                                 */
    bool     temp_valid;  /* receiver temperature, under 30 s old          */
    float    temp_c;      /* UM98x HWSTATUS (unconfirmed field), F9P MON-SYS */
    bool     supply_valid; /* UM98x: HWSTATUS DC09, DC10, DC18 [V]         */
    float    supply_v[3];
    bool     cpu_valid;   /* F9P: MON-SYS cpuLoad [%]                      */
    uint8_t  cpu_load_pct;
} gnss_rx_stats_t;

void gnss_rx_init(uart_dma_t *port, const gnss_rx_config_t *cfg);

/* As um980_poll(): call until it returns false. */
bool gnss_rx_poll(um980_nav_t *out);
/* As um980_take_heading() (UM982 in dual mode only). */
bool gnss_rx_take_heading(um980_heading_t *out);

bool gnss_rx_send_rtcm(const uint8_t *frame, size_t len);
/* Bytes COM1's TX ring can take now (0 before gnss_rx_init()): the NTRIP
 * client sends only that much on, so TCP holds the rest (app/ntrip.h). */
size_t gnss_rx_tx_free(void);
void gnss_rx_reconfigure(void);

/* Raw observations for the SD log at hz (1, 2, 5, 10; 0 = off), in the
 * receiver's RAM only: um980_set_obs() / f9p_set_obs(). */
void gnss_rx_set_obs(unsigned hz);

gnss_rx_kind_t gnss_rx_kind(void);
/* "UM980", "UM982", "ZED-F9P", or NULL while none is identified. */
const char *gnss_rx_model(void);
/* The receiver's firmware: the UM98x build number or the F9P's FWVER, or
 * NULL. */
const char *gnss_rx_firmware(char *buf, size_t size);
/* The UM98x port UART1 is on (1 = COM1), 0 while not known or on an F9P. */
unsigned gnss_rx_port(void);
const char *gnss_rx_state_name(void);
/* NULL when there is no error. */
const char *gnss_rx_error(void);
/* Effective antenna mode: dual only on a UM982 set to dual. */
bool gnss_rx_dual(void);
/* Dual is set, but the receiver can't (a UM980 or an F9P). */
bool gnss_rx_dual_refused(void);
void gnss_rx_stats(gnss_rx_stats_t *s);

const um980_t *gnss_rx_um(void);
const f9p_t *gnss_rx_f9p(void);

#endif /* GNSS_RX_H */
