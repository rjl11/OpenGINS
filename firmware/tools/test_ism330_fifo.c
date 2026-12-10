/* Host test for the ISM330DHCX FIFO decoder (core/drivers/ism330/ism330_fifo.c)
 * on synthetic FIFO words: pairing by time slot, slots cut by the end of a
 * read, timestamp unwrap and wrap, the chip -> Pico clock offset, gaps, a
 * missing timestamp, unpaired words, temperature, units and the FRD frame.
 * Exits 0 when all checks pass. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "ism330_fifo.h"

static int s_fail;

#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

static uint8_t *word(uint8_t *w, unsigned tag, unsigned cnt, const uint8_t d[6])
{
    w[0] = (uint8_t)((tag << 3) | ((cnt & 3u) << 1));
    memcpy(w + 1, d, 6);
    return w + ISM330_WORD_BYTES;
}

static uint8_t *w_ts(uint8_t *w, unsigned cnt, uint32_t ts)
{
    const uint8_t d[6] = { (uint8_t)ts, (uint8_t)(ts >> 8), (uint8_t)(ts >> 16), (uint8_t)(ts >> 24), 0, 0 };
    return word(w, ISM330_TAG_TIMESTAMP, cnt, d);
}

static uint8_t *w_xyz(uint8_t *w, unsigned tag, unsigned cnt, int16_t x, int16_t y, int16_t z)
{
    const uint8_t d[6] = { (uint8_t)x, (uint8_t)((uint16_t)x >> 8), (uint8_t)y, (uint8_t)((uint16_t)y >> 8),
                           (uint8_t)z, (uint8_t)((uint16_t)z >> 8) };
    return word(w, tag, cnt, d);
}

/* One full slot: timestamp, gyro, accelerometer. */
static uint8_t *slot(uint8_t *w, unsigned cnt, uint32_t ts)
{
    w = w_ts(w, cnt, ts);
    w = w_xyz(w, ISM330_TAG_GYRO, cnt, 100, 200, 300);
    return w_xyz(w, ISM330_TAG_ACC, cnt, 0, 0, 4098); /* about +1 g on z */
}

#define N_WORDS(p, buf) ((unsigned)(((p) - (buf)) / ISM330_WORD_BYTES))

int main(void)
{
    ism330_dec_t d;
    imu_sample_t out[ISM330_DEC_MAX_OUT];
    uint8_t buf[ISM330_DEC_MAX_WORDS * ISM330_WORD_BYTES];
    uint8_t *p;
    unsigned n;

    /* Rate and step from FREQ_FINE. */
    CHECK(fabsf(ism330_odr_hz(0) - 833.375f) < 0.01f);
    ism330_dec_init(&d, 0);
    CHECK(fabs(d.tick_us - 25.0) < 1e-9);
    CHECK(d.gap_s > 0.0023f && d.gap_s < 0.0025f);

    /* Target table: CTRL2_G last, DEVICE_CONF set, the watermark in words. */
    CHECK(ism330_target_n >= 2 && ism330_target[ism330_target_n - 1].reg == ISM330_REG_CTRL2_G);
    {
        bool dev_conf = false, wtm = false;
        for (unsigned i = 0; i < ism330_target_n; i++) {
            if (ism330_target[i].reg == ISM330_REG_CTRL9_XL) dev_conf = (ism330_target[i].val & 0x02u) != 0;
            if (ism330_target[i].reg == ISM330_REG_FIFO_CTRL1) wtm = ism330_target[i].val == ISM330_WTM_WORDS;
        }
        CHECK(dev_conf && wtm);
    }

    /* Four slots, 48 ticks apart (1.2 ms): the first has no dt. Read began
     * at Pico time 10 s, 100 us after the last slot's chip time. */
    const uint32_t t0 = 1000000u; /* chip ticks: 25 s */
    p = buf;
    for (unsigned i = 0; i < 4; i++) p = slot(p, i, t0 + 48u * i);
    const uint64_t chip_last_us = (uint64_t)(t0 + 48u * 3) * 25u;
    const uint64_t t_read = 10000000u;
    const int64_t off = (int64_t)t_read - (int64_t)chip_last_us;
    n = ism330_dec_feed(&d, buf, N_WORDS(p, buf), t_read, out);
    CHECK(n == 3);
    CHECK(fabsf(out[0].dt_s - 0.0012f) < 1e-7f && !out[0].gap);
    CHECK(out[2].t_us == (uint64_t)((int64_t)chip_last_us + off) && out[2].t_us == t_read);
    CHECK(out[1].t_us == out[2].t_us - 1200u);
    /* Units and frame: gyro x 100 LSB * 35 mdps; y and z flip. */
    CHECK(fabsf(out[0].gyr[0] - 100.0f * 0.035f * 3.14159265f / 180.0f) < 1e-6f);
    CHECK(out[0].gyr[1] < 0.0f && out[0].gyr[2] < 0.0f);
    CHECK(fabsf(out[0].acc[2] + 4098.0f * 0.244e-3f * 9.80665f) < 1e-4f && out[0].acc[2] < -9.7f);
    CHECK(!out[0].mag_new);

    /* A later read that waited less sets a smaller offset (same window). */
    p = buf;
    p = slot(p, 0, t0 + 48u * 4);
    n = ism330_dec_feed(&d, buf, N_WORDS(p, buf), t_read + 1200u - 50u, out);
    CHECK(n == 1 && out[0].t_us == t_read + 1200u - 50u);

    /* A slot cut by the end of a read, finished by the next. */
    p = buf;
    p = w_ts(p, 1, t0 + 48u * 5);
    p = w_xyz(p, ISM330_TAG_GYRO, 1, 1, 2, 3);
    n = ism330_dec_feed(&d, buf, N_WORDS(p, buf), t_read + 2400u, out);
    CHECK(n == 0);
    p = buf;
    p = w_xyz(p, ISM330_TAG_ACC, 1, 0, 0, 4098);
    p = slot(p, 2, t0 + 48u * 6);
    n = ism330_dec_feed(&d, buf, N_WORDS(p, buf), t_read + 3600u, out);
    CHECK(n == 2 && fabsf(out[0].dt_s - 0.0012f) < 1e-7f && out[1].t_us > out[0].t_us);
    CHECK(d.st.unpaired == 0);

    /* Lost slots (FIFO overrun): a gap. */
    p = slot(buf, 3, t0 + 48u * 10);
    n = ism330_dec_feed(&d, buf, N_WORDS(p, buf), t_read + 9000u, out);
    CHECK(n == 1 && out[0].gap && d.st.gaps == 1 && fabsf(out[0].dt_s - 0.0048f) < 1e-6f);

    /* A gyro word alone, then a slot without its timestamp. */
    p = buf;
    p = w_xyz(p, ISM330_TAG_GYRO, 0, 1, 1, 1);
    p = w_xyz(p, ISM330_TAG_GYRO, 1, 1, 1, 1);
    p = w_xyz(p, ISM330_TAG_ACC, 1, 1, 1, 1);
    p = slot(p, 2, t0 + 48u * 12);
    n = ism330_dec_feed(&d, buf, N_WORDS(p, buf), t_read + 13000u, out);
    CHECK(d.st.unpaired == 1 && d.st.no_ts == 1);
    CHECK(n == 2 && fabsf(out[0].dt_s - 0.0012f) < 1e-6f && fabsf(out[1].dt_s - 0.0012f) < 1e-6f);

    /* Temperature and other tags. */
    p = buf;
    p = w_xyz(p, ISM330_TAG_TEMP, 0, 512, 0, 0);
    p = w_xyz(p, 0x0F, 0, 0, 0, 0);
    ism330_dec_feed(&d, buf, N_WORDS(p, buf), t_read + 14000u, out);
    CHECK(d.temp_valid && fabsf(d.temperature_c - 27.0f) < 1e-6f && d.st.other_tags == 1);

    /* The 32-bit counter wraps: unwrapped, dt stays one period. */
    ism330_dec_init(&d, 0);
    p = buf;
    p = slot(p, 0, 0xFFFFFFF0u);
    p = slot(p, 1, 0xFFFFFFF0u + 48u);
    n = ism330_dec_feed(&d, buf, N_WORDS(p, buf), 5000000u, out);
    CHECK(n == 1 && fabsf(out[0].dt_s - 0.0012f) < 1e-7f && d.st.time_steps == 0);

    /* The counter goes back (chip reset): a time step, a new base, and the
     * samples of the old base in that read are dropped. */
    p = buf;
    p = slot(p, 2, 0xFFFFFFF0u + 96u);
    p = slot(p, 3, 10u);
    p = slot(p, 0, 58u);
    n = ism330_dec_feed(&d, buf, N_WORDS(p, buf), 6000000u, out);
    CHECK(d.st.time_steps == 1);
    CHECK(n == 1 && out[0].t_us > 5000000u);

    /* FREQ_FINE trims the step: +10 = +1.5 %. */
    ism330_dec_init(&d, 10);
    p = buf;
    p = slot(p, 0, 1000u);
    p = slot(p, 1, 1048u);
    n = ism330_dec_feed(&d, buf, N_WORDS(p, buf), 1000000u, out);
    CHECK(n == 1 && fabsf(out[0].dt_s - 0.0012f / 1.015f) < 1e-7f);

    if (s_fail == 0) printf("ok: ism330_fifo\n");
    return s_fail != 0;
}
