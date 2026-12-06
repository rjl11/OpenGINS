/*
 * Benewake TF-Luna lidar rangefinder on I2C, for the Raspberry Pi Pico SDK.
 *
 * The TF-Luna's I2C mode (its pin 5 at GND before power-on, firmware 1.0.7
 * or later): continuous ranging at a set rate, read as the ten data
 * registers Dist .. Error in one transaction. There is no data-ready pin
 * here: tfluna_poll() reads at the sensor's rate and keeps a result only
 * when the sensor's own tick moved, so each result is taken once. Its
 * timestamp is the read time minus half a frame (the mean age of a result
 * read at a random point of its frame), so it carries up to half a frame of
 * jitter (5 ms at 100 Hz).
 *
 * The register map and the validity rules are the same as the front camera
 * unit's reader (pi/flow/src/tfluna.hpp, plans/front-camera-unit.md,
 * "Rangefinder: TF-Luna"): Amp below 100 too weak, above 32768 overloaded
 * (65535 overexposed), below 0.2 m the blind zone, beyond 8 m out of range.
 *
 * Runs on core 0 and may share its bus with other devices polled from the
 * same loop (the BMP581 on I2C1). Not thread safe.
 */
#ifndef TFLUNA_H
#define TFLUNA_H

#include <stdbool.h>
#include <stdint.h>

#include "hardware/i2c.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TFLUNA_I2C_ADDR_DEFAULT 0x10u

/* tfluna_init() return codes, all below -100 as for the other drivers. */
#define TFLUNA_OK                0
#define TFLUNA_E_BAD_CONFIG   (-101) /* NULL pointer, address or rate        */
#define TFLUNA_E_NO_ANSWER    (-102) /* nothing at the address               */
#define TFLUNA_E_NOT_LUNA     (-103) /* something else answered (signature)  */
#define TFLUNA_E_OLD_FW       (-104) /* firmware before 1.0.7 has no I2C     */
#define TFLUNA_E_CONFIG       (-105) /* mode / enable / rate writes failed   */

/* A result's state, the front unit's Status in the same order. */
typedef enum {
    TFLUNA_OK_RANGE = 0,
    TFLUNA_LOW_AMP,   /* too weak a return: dark, wet or glancing ground, or nothing */
    TFLUNA_OVERLOAD,  /* ambient light overload or overexposed                    */
    TFLUNA_TOO_CLOSE, /* below 0.2 m                                              */
    TFLUNA_TOO_FAR,   /* beyond 8 m                                               */
} tfluna_status_t;

#define TFLUNA_AMP_MIN       100u
#define TFLUNA_AMP_OVERLOAD  32768u
#define TFLUNA_RANGE_MIN_M   0.2f
#define TFLUNA_RANGE_MAX_M   8.0f

typedef struct {
    i2c_inst_t *i2c;      /* i2c0 or i2c1                                         */
    int         sda_pin;  /* GPIO, or -1 when the bus is set up elsewhere         */
    int         scl_pin;  /* GPIO, or -1 when the bus is set up elsewhere         */
    uint32_t    baud_hz;  /* I2C clock; used only when sda/scl are set            */
    uint8_t     addr;     /* TFLUNA_I2C_ADDR_DEFAULT unless it was changed        */
    uint16_t    rate_hz;  /* ranging rate, 1 .. 250 (the I2C mode's limit)        */
} tfluna_config_t;

typedef struct {
    uint64_t        t_us;    /* time_us_64() of the measurement (see above)      */
    float           range_m; /* Dist, 0.01 m steps; 0 when Amp is too low        */
    uint16_t        amp;
    float           temp_c;
    tfluna_status_t status;
} tfluna_sample_t;

typedef struct {
    uint32_t samples;     /* new results delivered by tfluna_poll()           */
    uint32_t ok;          /* of which TFLUNA_OK_RANGE                         */
    uint32_t low_amp;
    uint32_t overload;
    uint32_t out_of_range; /* too close or too far                            */
    uint32_t same_tick;   /* reads that found no new result                   */
    uint32_t i2c_errors;
    uint32_t reinits;     /* tfluna_reinit() calls                            */
    uint32_t config_errors; /* mode / enable / rate not taken at start        */
} tfluna_stats_t;

/* tfluna_stuck() limit: no read succeeded for this long. */
#define TFLUNA_SILENT_US 500000u

typedef struct {
    tfluna_config_t cfg;
    tfluna_stats_t  stats;
    uint8_t         version[3]; /* major, minor, revision                    */
    uint64_t        interval_us;
    uint64_t        next_read_us;
    uint64_t        last_ok_us; /* last successful read, or init; 0 = not running */
    bool            verified;   /* settings read back after start           */
    bool            have_tick;
    uint16_t        last_tick;
} tfluna_t;

/* i2c1 at 400 kHz with no pins (-1: the bus is left alone), the default
 * address, 100 Hz. */
void tfluna_default_config(tfluna_config_t *cfg);

/* Sets up the bus (if pins are given: first clocks a held SDA free, as the
 * BMP581 driver does), checks the signature "LUNA" and the
 * firmware, and starts continuous ranging at cfg->rate_hz (not saved in
 * the sensor). A few short I2C transactions, no sleep: the first
 * tfluna_poll() 120 ms later reads the settings back (the manual's wait
 * after a write), and a mismatch stops the driver (stats.config_errors,
 * tfluna_stuck()). Returns TFLUNA_OK or a TFLUNA_E_* code. */
int tfluna_init(tfluna_t *t, const tfluna_config_t *cfg);

/* Call often from the core 0 main loop. Reads at most once per frame and
 * returns true with *out filled when the sensor had a new result. One read
 * is a short I2C transaction (about 0.4 ms at 400 kHz). */
bool tfluna_poll(tfluna_t *t, uint64_t now_us, tfluna_sample_t *out);

/* True when no read succeeded for TFLUNA_SILENT_US (unplugged, no power). */
bool tfluna_stuck(const tfluna_t *t, uint64_t now_us);

/* tfluna_init() again with the same config, keeping the stats; counts the
 * call in stats.reinits. */
int tfluna_reinit(tfluna_t *t);

/* The state of one reading, by the rules above. */
tfluna_status_t tfluna_classify(float range_m, unsigned amp);

const char *tfluna_status_name(tfluna_status_t s);
const char *tfluna_strerror(int err);

#ifdef __cplusplus
}
#endif

#endif /* TFLUNA_H */
