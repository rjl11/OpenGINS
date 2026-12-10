#include "ism330_fifo.h"

#include <string.h>

/* Register values (datasheet section 9; plans/imu-ism330dhcx.md, "Chip
 * configuration"). */
const ism330_reg_t ism330_target[] = {
    /* BDU, IF_INC (register address auto-increment). */
    { ISM330_REG_CTRL3_C,    0x44u },
    /* DEVICE_CONF, asked for by the datasheet's start-up procedure on either
     * interface; DEN_X/Y/Z keep their defaults (1). */
    { ISM330_REG_CTRL9_XL,   0xE2u },
    /* TIMESTAMP_EN. */
    { ISM330_REG_CTRL10_C,   0x20u },
    /* Watermark WTM[7:0]; WTM8, compression and STOP_ON_WTM off. */
    { ISM330_REG_FIFO_CTRL1, (uint8_t)ISM330_WTM_WORDS },
    { ISM330_REG_FIFO_CTRL2, 0x00u },
    /* Batch gyro and accelerometer at 833 Hz. */
    { ISM330_REG_FIFO_CTRL3, 0x77u },
    /* Timestamp every slot (DEC_TS_BATCH 01), temperature 1.6 Hz
     * (ODR_T_BATCH 01), continuous mode (110). */
    { ISM330_REG_FIFO_CTRL4, 0x56u },
    /* FIFO watermark on INT1 (push-pull, active high). */
    { ISM330_REG_INT1_CTRL,  0x08u },
    /* Accelerometer 833 Hz, ±8 g, first-stage filter only (LPF2 off):
     * closest to the TM210's unfiltered raw object. */
    { ISM330_REG_CTRL1_XL,   0x7Cu },
    /* Gyro 833 Hz, ±1000 dps. */
    { ISM330_REG_CTRL2_G,    0x78u },
};
const unsigned ism330_target_n = sizeof ism330_target / sizeof ism330_target[0];

#define PI_F         3.14159265358979f
#define G0           9.80665f
#define GYR_SCALE    (ISM330_GYR_MDPS_PER_LSB * 1e-3f * PI_F / 180.0f) /* rad/s per LSB */
#define ACC_SCALE    (ISM330_ACC_MG_PER_LSB * 1e-3f * G0)            /* m/s^2 per LSB */
#define TIME_STEP_US 1000000.0  /* a larger forward step is a restart           */
#define OFFSET_WINDOW_US 1000000u

static int16_t rd_i16(const uint8_t *p) { return (int16_t)(uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

float ism330_odr_hz(int8_t freq_fine)
{
    /* ODR_Actual = (6667 + 0.0015 * FREQ_FINE * 6667) / ODR_Coeff, with
     * ODR_Coeff 8 for 833 Hz. */
    return (6667.0f + 0.0015f * (float)freq_fine * 6667.0f) / 8.0f;
}

void ism330_dec_init(ism330_dec_t *d, int8_t freq_fine)
{
    memset(d, 0, sizeof *d);
    /* TS_Res = 1 / (40000 + 0.0015 * FREQ_FINE * 40000) s. */
    d->tick_us = 1e6 / (40000.0 + 0.0015 * (double)freq_fine * 40000.0);
    d->gap_s = 2.0f / ism330_odr_hz(freq_fine);
}

void ism330_dec_restart(ism330_dec_t *d)
{
    d->slot_open = false;
    d->have_ts = false;
    d->have_prev = false;
    d->have_off = false;
    d->off_prev_valid = false;
}

void ism330_to_frd(const int16_t g[3], const int16_t a[3], float gyr_rps[3], float acc_mps2[3])
{
    /* Chip x forward, y left, z up -> x forward, y right, z down. */
    gyr_rps[0] = (float)g[0] * GYR_SCALE;
    gyr_rps[1] = -(float)g[1] * GYR_SCALE;
    gyr_rps[2] = -(float)g[2] * GYR_SCALE;
    acc_mps2[0] = (float)a[0] * ACC_SCALE;
    acc_mps2[1] = -(float)a[1] * ACC_SCALE;
    acc_mps2[2] = -(float)a[2] * ACC_SCALE;
}

/* A timestamp word: unwrap onto d->ticks. */
static void take_ts(ism330_dec_t *d, uint32_t raw)
{
    if (!d->have_ts) {
        d->have_ts = true;
        d->last_ts_raw = raw;
        d->ticks = raw;
        return;
    }
    const int32_t delta = (int32_t)(raw - d->last_ts_raw);
    d->last_ts_raw = raw;
    if (delta <= 0 || (double)delta * d->tick_us > TIME_STEP_US) {
        /* Reset of the chip's counter, or a jump: start the chain again on
         * a new base, and find the clock offset again. */
        d->st.time_steps++;
        d->ticks = raw;
        d->have_prev = false;
        d->have_off = false;
        d->off_prev_valid = false;
        return;
    }
    d->ticks += (uint32_t)delta;
}

/* The slot's gyro + accelerometer pair at chip time ticks. t_us holds the
 * chip time [us] until ism330_dec_feed() maps it. Returns 1 when a sample
 * was written. */
static unsigned emit(ism330_dec_t *d, imu_sample_t *o, uint64_t ticks)
{
    if (!d->have_prev) {
        d->have_prev = true;
        d->prev_ticks = ticks;
        return 0; /* the first sample has no dt */
    }
    if (ticks <= d->prev_ticks) {
        return 0;
    }
    const uint64_t dticks = ticks - d->prev_ticks;
    d->prev_ticks = ticks;
    memset(o, 0, sizeof *o);
    o->t_us = (uint64_t)((double)ticks * d->tick_us);
    o->dt_s = (float)((double)dticks * d->tick_us * 1e-6);
    o->gap = o->dt_s > d->gap_s;
    if (o->gap) {
        d->st.gaps++;
    }
    ism330_to_frd(d->g, d->a, o->gyr, o->acc);
    d->st.samples++;
    return 1;
}

/* Closes the open slot before another starts. */
static unsigned close_slot(ism330_dec_t *d, imu_sample_t *o)
{
    unsigned n = 0;
    if (d->slot_open && !d->slot_done) {
        if (d->slot_g && d->slot_a) {
            /* No timestamp in this slot: one nominal period after the
             * previous sample (d->ticks stays the last timestamp read). */
            d->st.no_ts++;
            if (d->have_prev) {
                n = emit(d, o, d->prev_ticks + (uint64_t)(1e6 / ISM330_ODR_HZ / d->tick_us + 0.5));
            }
        } else if (d->slot_g || d->slot_a) {
            d->st.unpaired++;
        }
    }
    d->slot_open = false;
    return n;
}

unsigned ism330_dec_feed(ism330_dec_t *d, const uint8_t *words, unsigned n, uint64_t t_read_us,
                         imu_sample_t *out)
{
    unsigned k = 0;
    unsigned first = 0; /* samples before a time step in this read are dropped */
    bool ts_seen = false;

    if (n > ISM330_DEC_MAX_WORDS) {
        n = ISM330_DEC_MAX_WORDS;
    }
    for (unsigned i = 0; i < n; i++) {
        const uint8_t *w = words + i * ISM330_WORD_BYTES;
        const uint8_t tag = (uint8_t)(w[0] >> 3);
        const uint8_t cnt = (uint8_t)((w[0] >> 1) & 3u);
        d->st.words++;

        if (tag == ISM330_TAG_TEMP) {
            /* 256 LSB/degC, 0 = 25 degC. Not tied to a gyro/accel slot. */
            d->temperature_c = 25.0f + (float)rd_i16(w + 1) / 256.0f;
            d->temp_valid = true;
            continue;
        }
        if (tag == ISM330_TAG_CFG_CHANGE) {
            d->st.cfg_changes++;
            continue;
        }
        if (tag != ISM330_TAG_GYRO && tag != ISM330_TAG_ACC && tag != ISM330_TAG_TIMESTAMP) {
            d->st.other_tags++;
            continue;
        }
        if (d->slot_open && cnt != d->slot_cnt) {
            k += close_slot(d, &out[k]);
        }
        if (!d->slot_open) {
            d->slot_open = true;
            d->slot_cnt = cnt;
            d->slot_g = d->slot_a = d->slot_ts = d->slot_done = false;
        }
        if (d->slot_done) {
            continue; /* a second word of a finished slot: ignore */
        }
        switch (tag) {
        case ISM330_TAG_GYRO:
            for (int j = 0; j < 3; j++) d->g[j] = rd_i16(w + 1 + 2 * j);
            d->slot_g = true;
            break;
        case ISM330_TAG_ACC:
            for (int j = 0; j < 3; j++) d->a[j] = rd_i16(w + 1 + 2 * j);
            d->slot_a = true;
            break;
        default: /* timestamp */
            if (!d->slot_ts) {
                const uint32_t steps = d->st.time_steps;
                take_ts(d, rd_u32(w + 1));
                if (d->st.time_steps != steps) {
                    first = k; /* those were on the old time base */
                }
                d->slot_ts = true;
                ts_seen = true;
            }
            break;
        }
        if (d->slot_g && d->slot_a && d->slot_ts) {
            k += emit(d, &out[k], d->ticks);
            d->slot_done = true;
        }
    }

    /* Offset chip -> Pico time from the newest timestamp of this read: the
     * smallest (read time - chip time) over one to two windows is the read
     * that waited least after its sample was written. */
    if (ts_seen) {
        const int64_t chip_us = (int64_t)((double)d->ticks * d->tick_us);
        const int64_t c = (int64_t)t_read_us - chip_us;
        if (!d->have_off) {
            d->have_off = true;
            d->off_cur = c;
            d->off_prev_valid = false;
            d->off_win_end_us = t_read_us + OFFSET_WINDOW_US;
        } else if (t_read_us >= d->off_win_end_us) {
            d->off_prev = d->off_cur;
            d->off_prev_valid = true;
            d->off_cur = c;
            d->off_win_end_us = t_read_us + OFFSET_WINDOW_US;
        } else if (c < d->off_cur) {
            d->off_cur = c;
        }
    }
    if (!d->have_off) {
        return 0; /* no time base yet */
    }
    if (first > 0) {
        memmove(out, out + first, (k - first) * sizeof out[0]);
        k -= first;
    }
    int64_t off = d->off_cur;
    if (d->off_prev_valid && d->off_prev < off) {
        off = d->off_prev;
    }
    for (unsigned i = 0; i < k; i++) {
        uint64_t t = (uint64_t)((int64_t)out[i].t_us + off);
        if (t <= d->last_out_us) {
            t = d->last_out_us + 1u; /* a falling offset must not turn time back */
        }
        d->last_out_us = t;
        out[i].t_us = t;
    }
    return k;
}
