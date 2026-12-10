/*
 * ST ISM330DHCX: register map, the target configuration, and the FIFO
 * decoder (plans/imu-ism330dhcx.md). No SDK calls: the Pico driver
 * (firmware/drivers/ism330dhcx) does the bus; host test
 * firmware/tools/test_ism330_fifo.c.
 *
 * The chip runs gyro and accelerometer at 833 Hz into its FIFO with a
 * timestamp word every time slot (25 us steps on its own oscillator, trimmed
 * by INTERNAL_FREQ_FINE) and the temperature at 1.6 Hz. Each FIFO word is 7
 * bytes: a tag (sensor in bits 7:3, a 2-bit time-slot counter in bits 2:1)
 * and three little-endian int16. The decoder pairs gyro and accelerometer by
 * time slot, converts them to INSLIB's frame (FRD) and units, and maps the
 * chip's time onto the Pico clock with the TM210's method: the offset is the
 * smallest (read time - chip time of the newest sample read) over the last
 * one to two seconds.
 *
 * Datasheet: docs/datasheets/ISM330DHCX.pdf. Core 0 only, not thread safe.
 */
#ifndef ISM330_FIFO_H
#define ISM330_FIFO_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* I2C addresses (SDO/SA0 low, high) and the WHO_AM_I value. */
#define ISM330_ADDR_LO          0x6Au
#define ISM330_ADDR_HI          0x6Bu
#define ISM330_WHO_AM_I_VAL     0x6Bu

/* Registers. */
#define ISM330_REG_FIFO_CTRL1   0x07u
#define ISM330_REG_FIFO_CTRL2   0x08u
#define ISM330_REG_FIFO_CTRL3   0x09u
#define ISM330_REG_FIFO_CTRL4   0x0Au
#define ISM330_REG_INT1_CTRL    0x0Du
#define ISM330_REG_WHO_AM_I     0x0Fu
#define ISM330_REG_CTRL1_XL     0x10u
#define ISM330_REG_CTRL2_G      0x11u
#define ISM330_REG_CTRL3_C      0x12u
#define ISM330_REG_CTRL9_XL     0x18u
#define ISM330_REG_CTRL10_C     0x19u
#define ISM330_REG_FIFO_STATUS1 0x3Au
#define ISM330_REG_FIFO_STATUS2 0x3Bu
#define ISM330_REG_FREQ_FINE    0x63u
#define ISM330_REG_FIFO_TAG     0x78u /* then 6 data bytes, 79h-7Eh   */

#define ISM330_CTRL3_SW_RESET   0x01u
#define ISM330_FIFO_STATUS2_OVR 0x40u /* FIFO_OVR_IA                   */
#define ISM330_FIFO_DIFF_MASK   0x03FFu

/* FIFO word and tags (Table 159). */
#define ISM330_WORD_BYTES       7u
#define ISM330_TAG_GYRO         0x01u
#define ISM330_TAG_ACC          0x02u
#define ISM330_TAG_TEMP         0x03u
#define ISM330_TAG_TIMESTAMP    0x04u
#define ISM330_TAG_CFG_CHANGE   0x05u

/* Words per time slot (timestamp, gyro, accelerometer) and the watermark:
 * four slots, about 4.8 ms at 833 Hz. */
#define ISM330_WORDS_PER_SLOT   3u
#define ISM330_WTM_WORDS        (4u * ISM330_WORDS_PER_SLOT)

/* Full scales (CTRL1_XL ±8 g, CTRL2_G ±1000 dps) and their sensitivities. */
#define ISM330_ACC_MG_PER_LSB   0.244f
#define ISM330_GYR_MDPS_PER_LSB 35.0f
#define ISM330_ODR_HZ           833.0f   /* nominal; the true rate is trimmed */
#define ISM330_TS_TICK_US       25.0     /* nominal timestamp step            */

/* The configuration written at every boot, in this order, after a software
 * reset; each register is read back. CTRL2_G last: it starts the gyro, and
 * with it the FIFO's time slots. */
typedef struct {
    uint8_t reg;
    uint8_t val;
} ism330_reg_t;

extern const ism330_reg_t ism330_target[];
extern const unsigned ism330_target_n;

/* Decoder statistics. */
typedef struct {
    uint32_t words;          /* FIFO words decoded                           */
    uint32_t samples;        /* gyro + accelerometer pairs handed out        */
    uint32_t gaps;           /* dt above 2 sample periods                    */
    uint32_t time_steps;     /* chip time went backwards or jumped (restart) */
    uint32_t unpaired;       /* a time slot with a gyro or accel word alone  */
    uint32_t no_ts;          /* a pair without its timestamp (time guessed)  */
    uint32_t other_tags;     /* words of an unexpected sensor tag            */
    uint32_t cfg_changes;    /* CFG_Change words                             */
} ism330_dec_stats_t;

/* At most this many samples come out of one ism330_dec_feed() call per
 * ISM330_DEC_MAX_WORDS words. */
#define ISM330_DEC_MAX_WORDS    48u
#define ISM330_DEC_MAX_OUT      (ISM330_DEC_MAX_WORDS / 2u + 1u)

typedef struct {
    double   tick_us;        /* true timestamp step [us] (FREQ_FINE)         */
    float    gap_s;          /* dt above this is a gap                       */

    /* The time slot being collected. */
    bool     slot_open;
    uint8_t  slot_cnt;       /* TAG_CNT of the slot                          */
    bool     slot_g, slot_a, slot_ts, slot_done;
    int16_t  g[3], a[3];
    uint32_t ts_raw;

    /* Chip time. */
    bool     have_ts;        /* last_ts_raw / ticks are set                  */
    uint32_t last_ts_raw;
    uint64_t ticks;          /* unwrapped timestamp of the last slot         */
    bool     have_prev;      /* a sample was handed out: prev_ticks is set   */
    uint64_t prev_ticks;

    /* Chip time -> Pico time (as in the TM210 driver). */
    bool     have_off;
    int64_t  off_cur, off_prev;
    bool     off_prev_valid;
    uint64_t off_win_end_us;
    uint64_t last_out_us;

    bool     temp_valid;
    float    temperature_c;

    ism330_dec_stats_t st;
} ism330_dec_t;

/* freq_fine: INTERNAL_FREQ_FINE (63h), signed, 0.15 % steps. */
void ism330_dec_init(ism330_dec_t *d, int8_t freq_fine);

/* Forgets the chip time (after a FIFO flush or a re-configuration); the
 * statistics and the temperature stay. */
void ism330_dec_restart(ism330_dec_t *d);

/* The true output data rate for a freq_fine value [Hz]. */
float ism330_odr_hz(int8_t freq_fine);

/* Decodes n words (n * 7 bytes, n <= ISM330_DEC_MAX_WORDS) read from the
 * FIFO in one go starting at t_read_us (Pico clock, when the read began).
 * Writes the finished samples to out (room for ISM330_DEC_MAX_OUT) in
 * order and returns their count. A slot cut by the end of the read is kept
 * and finished by the next call. */
unsigned ism330_dec_feed(ism330_dec_t *d, const uint8_t *words, unsigned n, uint64_t t_read_us,
                         imu_sample_t *out);

/* Raw chip axes and counts to INSLIB's FRD frame and SI units. The chip's
 * frame is taken as x forward, y left, z up on the board (to be confirmed
 * on the bench: plans/imu-ism330dhcx.md, phase 2); the accelerometer gives
 * specific force (+1 g up at rest), as INSLIB wants. */
void ism330_to_frd(const int16_t g[3], const int16_t a[3], float gyr_rps[3], float acc_mps2[3]);

#ifdef __cplusplus
}
#endif

#endif /* ISM330_FIFO_H */
