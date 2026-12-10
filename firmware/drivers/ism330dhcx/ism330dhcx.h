/*
 * ST ISM330DHCX (Adafruit's 6-DoF breakout) on a Pico SDK I2C bus, as the
 * roof IMU in place of the TM210 (plans/imu-ism330dhcx.md).
 *
 *  - ism330dhcx_probe(): sets up the bus and reads WHO_AM_I at 0x6A, then
 *    0x6B; on no answer it hands the pins back as plain inputs, so the TM210's
 *    UART can take them.
 *  - ism330dhcx_init(): software reset, the target configuration
 *    (core/drivers/ism330/ism330_fifo.c: 833 Hz, ±8 g, ±1000 dps, FIFO with a
 *    timestamp every slot, watermark on INT1), each register read back.
 *  - ism330dhcx_poll(): while INT1 is high (FIFO at the watermark), one
 *    non-blocking DMA read of ISM330_WTM_WORDS words, decoded by
 *    ism330_dec_feed() into samples on the Pico clock; one sample per call.
 *    Without an INT pin it reads FIFO_STATUS every 2 ms instead (blocking,
 *    about 0.1 ms). Data stopped for 100 ms, or a bus fault: bus recovery and
 *    a new configuration once a second.
 *
 * Each FIFO word is read in its own register read (address 78h, 7 bytes)
 * within one I2C transfer of repeated starts, so nothing depends on the
 * FIFO's address roll-over in a burst.
 *
 * Runs on core 0, polled from the main loop; no interrupt handler (INT1 is
 * read as a level). Not thread safe. Error codes are below -100.
 */
#ifndef ISM330DHCX_H
#define ISM330DHCX_H

#include <stdbool.h>
#include <stdint.h>

#include "hardware/i2c.h"
#include "imu_types.h"
#include "ism330_fifo.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ISM330DHCX_OK              0
#define ISM330DHCX_E_BAD_CONFIG (-101) /* NULL pointer or invalid pins        */
#define ISM330DHCX_E_NO_CHIP    (-102) /* WHO_AM_I not answered or wrong      */
#define ISM330DHCX_E_RESET      (-103) /* SW_RESET did not clear              */
#define ISM330DHCX_E_READBACK   (-104) /* a configuration register differs    */
#define ISM330DHCX_E_NO_DMA     (-105) /* no free DMA channel                 */
#define ISM330DHCX_E_LOST       (-106) /* data stopped while running          */
#define ISM330DHCX_E_BUS        (-107) /* I2C abort or timeout                */

typedef enum {
    ISM330DHCX_ST_OFF = 0,   /* not started                                   */
    ISM330DHCX_ST_RUN,       /* samples flow                                  */
    ISM330DHCX_ST_RETRY,     /* lost or failed: configuring again once a second */
} ism330dhcx_state_t;

typedef struct {
    i2c_inst_t *i2c;
    int         sda_pin;
    int         scl_pin;
    uint32_t    baud_hz;
    int         int_pin;     /* INT1, or -1 to poll FIFO_STATUS               */
    bool        verbose;     /* state changes with printf                     */
} ism330dhcx_config_t;

typedef struct {
    uint32_t samples;        /* samples delivered                             */
    uint32_t rate_hz;        /* samples in the last full second               */
    uint32_t reads;          /* FIFO reads done                               */
    uint32_t i2c_errors;     /* aborted or timed-out transfers                */
    uint32_t overruns;       /* FIFO_OVR_IA seen (once a second check)        */
    uint32_t reinits;        /* configurations after the first                */
    uint32_t read_us_max;    /* longest FIFO read, start to finish            */
    int8_t   freq_fine;      /* INTERNAL_FREQ_FINE                            */
    float    odr_hz;         /* true output data rate from it                 */
} ism330dhcx_stats_t;

#define ISM330DHCX_QUEUE 32u /* samples decoded and not yet handed out (2^n)  */

/* Every FIFO read as read: its start time on the Pico clock and the words
 * (n bytes, a whole number of 7-byte words), for the SD log's RAW_IMU. */
typedef void (*ism330dhcx_raw_fn)(uint64_t t_us, const uint8_t *words, uint32_t n);

typedef struct {
    ism330dhcx_config_t cfg;
    uint8_t             addr;
    ism330dhcx_state_t  state;
    int                 last_error;
    int                 dma_tx, dma_rx;
    bool                xfer;           /* a DMA read is running           */
    uint64_t            xfer_t_us;      /* when it started                 */
    uint64_t            last_data_us;   /* last read with samples          */
    uint64_t            next_poll_us;   /* poll mode, and the retry time   */
    uint64_t            next_check_us;  /* FIFO_STATUS overrun check       */
    uint64_t            rate_win_end_us;
    uint32_t            rate_count;
    ism330_dec_t        dec;
    ism330dhcx_stats_t  stats;
    ism330dhcx_raw_fn   raw_fn;
    imu_sample_t        q[ISM330DHCX_QUEUE];
    uint32_t            q_rd, q_wr;
    /* DMA buffers: one command per byte on the bus, one byte per read. */
    uint32_t            cmd[ISM330_WTM_WORDS * (1u + ISM330_WORD_BYTES)];
    uint8_t             rx[ISM330_WTM_WORDS * ISM330_WORD_BYTES];
} ism330dhcx_t;

/* Sets up cfg->i2c on its pins and looks for the chip. Returns true with
 * *addr set when WHO_AM_I answered 6Bh; false, with both pins back as
 * inputs and the I2C block off, when nothing answered. */
bool ism330dhcx_probe(const ism330dhcx_config_t *cfg, uint8_t *addr);

/* After a successful probe: configures the chip and starts reading.
 * Returns ISM330DHCX_OK or an error; on an error after the DMA channels were
 * claimed the driver retries by itself from ism330dhcx_poll(). */
int ism330dhcx_init(ism330dhcx_t *d, const ism330dhcx_config_t *cfg, uint8_t addr);

/* Call in a loop from the core 0 main loop until it returns false. Returns
 * true and fills *out for every new sample. Never blocks for long, except
 * a re-configuration in RETRY (about 15 ms, once a second). */
bool ism330dhcx_poll(ism330dhcx_t *d, imu_sample_t *out);

/* Configures the chip again (the "Reconfigure IMU" action). */
void ism330dhcx_reconfigure(ism330dhcx_t *d);

/* fn gets every FIFO read from now on (NULL: none). Called from
 * ism330dhcx_poll(), on core 0. */
static inline void ism330dhcx_set_raw_fn(ism330dhcx_t *d, ism330dhcx_raw_fn fn) { d->raw_fn = fn; }

void ism330dhcx_info(const ism330dhcx_t *d, imu_info_t *out);

static inline ism330dhcx_state_t ism330dhcx_state(const ism330dhcx_t *d) { return d->state; }
static inline const ism330dhcx_stats_t *ism330dhcx_stats(const ism330dhcx_t *d) { return &d->stats; }
static inline int ism330dhcx_last_error(const ism330dhcx_t *d) { return d->last_error; }
const char *ism330dhcx_state_name(ism330dhcx_state_t s);
const char *ism330dhcx_strerror(int err);

#ifdef __cplusplus
}
#endif

#endif /* ISM330DHCX_H */
