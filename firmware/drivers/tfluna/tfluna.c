/*
 * TF-Luna on I2C for the Raspberry Pi Pico SDK. See tfluna.h.
 */
#include "tfluna.h"

#include <string.h>

#include "hardware/gpio.h"
#include "hardware/timer.h"

/* Registers (TF-Luna manual, I2C register list; pi/flow/src/tfluna.hpp). */
#define REG_DIST      0x00u /* cm, u16 LE */
#define REG_AMP       0x02u
#define REG_TEMP      0x04u /* 0.01 C, s16 */
#define REG_TICK      0x06u /* the sensor's timestamp */
#define REG_ERROR     0x08u
#define REG_VERSION   0x0Au /* revision, minor, major */
#define REG_MODE      0x23u /* 0 continuous, 1 trigger */
#define REG_ENABLE    0x25u /* 0 off, 1 on */
#define REG_FPS       0x26u /* u16 LE */
#define REG_SIGNATURE 0x3Cu /* "LUNA" */
#define DATA_LEN      10u   /* REG_DIST .. REG_ERROR + 1 */

/* Fixed overhead plus generous time per byte at 100 kHz, as bmp581.c. */
static uint32_t timeout_us(uint32_t len) { return 1000u + 100u * (len + 2u); }

static bool reg_read(tfluna_t *t, uint8_t reg, uint8_t *data, uint32_t len)
{
    int r = i2c_write_timeout_us(t->cfg.i2c, t->cfg.addr, &reg, 1, true, timeout_us(1));
    if (r == 1) {
        r = i2c_read_timeout_us(t->cfg.i2c, t->cfg.addr, data, len, false, timeout_us(len));
        if (r == (int)len) return true;
    }
    t->stats.i2c_errors++;
    return false;
}

static bool reg_write(tfluna_t *t, uint8_t reg, const uint8_t *data, uint32_t len)
{
    uint8_t buf[4];
    if (len + 1u > sizeof buf) return false;
    buf[0] = reg;
    memcpy(&buf[1], data, len);
    int r = i2c_write_timeout_us(t->cfg.i2c, t->cfg.addr, buf, len + 1u, false, timeout_us(len + 1u));
    if (r == (int)(len + 1u)) return true;
    t->stats.i2c_errors++;
    return false;
}

static uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

void tfluna_default_config(tfluna_config_t *cfg)
{
    memset(cfg, 0, sizeof *cfg);
    cfg->i2c = i2c1;
    cfg->sda_pin = -1;
    cfg->scl_pin = -1;
    cfg->baud_hz = 400000u;
    cfg->addr = TFLUNA_I2C_ADDR_DEFAULT;
    cfg->rate_hz = 100u;
}

tfluna_status_t tfluna_classify(float range_m, unsigned amp)
{
    if (amp > TFLUNA_AMP_OVERLOAD) return TFLUNA_OVERLOAD; /* includes 65535, overexposed */
    if (amp < TFLUNA_AMP_MIN) return TFLUNA_LOW_AMP;       /* Dist is then the dummy 0 */
    if (range_m < TFLUNA_RANGE_MIN_M) return TFLUNA_TOO_CLOSE;
    if (range_m > TFLUNA_RANGE_MAX_M) return TFLUNA_TOO_FAR;
    return TFLUNA_OK_RANGE;
}

/* I2C bus recovery, as bmp581.c: a TF-Luna cut off mid-read can hold SDA
 * low until it gets the rest of its clocks. Clock SCL by hand (drive low or
 * release to the pull-up) until SDA is released, at most 9 times, then send
 * a STOP. i2c_init() afterwards resets the controller. About 0.1 ms. */
static void bus_recover(const tfluna_config_t *c)
{
    uint sda = (uint)c->sda_pin;
    uint scl = (uint)c->scl_pin;

    i2c_deinit(c->i2c);
    gpio_init(sda); /* input, output latch 0 */
    gpio_init(scl);
    gpio_pull_up(sda);
    gpio_pull_up(scl);
    busy_wait_us_32(5);
    for (int i = 0; i < 9 && !gpio_get(sda); i++) {
        gpio_set_dir(scl, GPIO_OUT);
        busy_wait_us_32(5);
        gpio_set_dir(scl, GPIO_IN);
        busy_wait_us_32(5);
    }
    gpio_set_dir(sda, GPIO_OUT); /* STOP: SDA rises while SCL is high */
    busy_wait_us_32(5);
    gpio_set_dir(sda, GPIO_IN);
    busy_wait_us_32(5);
}

static int start(tfluna_t *t)
{
    const tfluna_config_t *c = &t->cfg;
    if (c->sda_pin >= 0 && c->scl_pin >= 0) {
        bus_recover(c);
        i2c_init(c->i2c, c->baud_hz);
        gpio_set_function((uint)c->sda_pin, GPIO_FUNC_I2C);
        gpio_set_function((uint)c->scl_pin, GPIO_FUNC_I2C);
        gpio_pull_up((uint)c->sda_pin);
        gpio_pull_up((uint)c->scl_pin);
    }
    t->last_ok_us = 0;
    t->have_tick = false;

    uint8_t sig[4];
    if (!reg_read(t, REG_SIGNATURE, sig, sizeof sig)) return TFLUNA_E_NO_ANSWER;
    if (memcmp(sig, "LUNA", 4) != 0) return TFLUNA_E_NOT_LUNA;
    uint8_t v[3];
    if (!reg_read(t, REG_VERSION, v, sizeof v)) return TFLUNA_E_NO_ANSWER;
    t->version[0] = v[2];
    t->version[1] = v[1];
    t->version[2] = v[0];
    /* The manual's change log: I2C needs firmware 1.0.7 or later. */
    if (v[2] * 10000u + v[1] * 100u + v[0] < 10007u) return TFLUNA_E_OLD_FW;

    /* Continuous ranging, on, at the rate; not saved in the sensor. */
    const uint8_t mode = 0, on = 1;
    const uint8_t fps[2] = { (uint8_t)c->rate_hz, (uint8_t)(c->rate_hz >> 8) };
    if (!reg_write(t, REG_MODE, &mode, 1) || !reg_write(t, REG_ENABLE, &on, 1) || !reg_write(t, REG_FPS, fps, 2)) {
        return TFLUNA_E_CONFIG;
    }
    /* The manual: wait 100 ms after a write before reading back. The first
     * poll after that checks the settings (verify()), so core 0 never
     * sleeps here. */
    t->verified = false;
    t->interval_us = 1000000u / c->rate_hz;
    uint64_t now = time_us_64();
    t->next_read_us = now + 120000u;
    t->last_ok_us = now;
    return TFLUNA_OK;
}

/* The settings read back once, 120 ms after start(). On a mismatch the
 * driver stops (tfluna_stuck() then asks for tfluna_reinit()). */
static void verify(tfluna_t *t, uint64_t now_us)
{
    uint8_t m = 0xFF, e = 0, f[2] = { 0, 0 };
    if (!reg_read(t, REG_MODE, &m, 1) || !reg_read(t, REG_ENABLE, &e, 1) || !reg_read(t, REG_FPS, f, 2)) {
        /* A bus error: tried again 10 ms on, not at every loop pass (each
         * failed read can wait out its timeout). tfluna_stuck() takes over
         * once reads have failed for TFLUNA_SILENT_US. */
        t->next_read_us = now_us + 10000u;
        return;
    }
    uint16_t rate = le16(f);
    if (m != 0 || e != 1 || rate == 0) {
        t->stats.config_errors++;
        t->last_ok_us = 0;
        return;
    }
    t->interval_us = 1000000u / rate;
    t->verified = true;
    t->last_ok_us = now_us;
    t->next_read_us = now_us;
}

int tfluna_init(tfluna_t *t, const tfluna_config_t *cfg)
{
    if (t == NULL || cfg == NULL || cfg->i2c == NULL || cfg->addr == 0 || cfg->addr > 0x77 || cfg->rate_hz == 0 ||
        cfg->rate_hz > 250) {
        return TFLUNA_E_BAD_CONFIG;
    }
    memset(t, 0, sizeof *t);
    t->cfg = *cfg;
    return start(t);
}

int tfluna_reinit(tfluna_t *t)
{
    t->stats.reinits++;
    return start(t);
}

bool tfluna_poll(tfluna_t *t, uint64_t now_us, tfluna_sample_t *out)
{
    if (t->last_ok_us == 0 || now_us < t->next_read_us) return false;
    if (!t->verified) {
        verify(t, now_us);
        return false;
    }
    /* Next read one frame on; if the loop fell behind, from now. */
    t->next_read_us += t->interval_us;
    if (t->next_read_us <= now_us) t->next_read_us = now_us + t->interval_us;

    uint8_t r[DATA_LEN];
    if (!reg_read(t, REG_DIST, r, sizeof r)) return false;
    t->last_ok_us = now_us;
    uint16_t tick = le16(r + REG_TICK);
    if (t->have_tick && tick == t->last_tick) {
        /* The read came before the next result: try again half a frame on,
         * so the reads drift onto the sensor's own frame. */
        t->stats.same_tick++;
        t->next_read_us = now_us + t->interval_us / 2u;
        return false;
    }
    t->have_tick = true;
    t->last_tick = tick;

    out->t_us = now_us - t->interval_us / 2u;
    out->range_m = (float)le16(r + REG_DIST) * 0.01f;
    out->amp = le16(r + REG_AMP);
    out->temp_c = (float)(int16_t)le16(r + REG_TEMP) * 0.01f;
    out->status = tfluna_classify(out->range_m, out->amp);
    t->stats.samples++;
    switch (out->status) {
    case TFLUNA_OK_RANGE: t->stats.ok++; break;
    case TFLUNA_LOW_AMP:  t->stats.low_amp++; break;
    case TFLUNA_OVERLOAD: t->stats.overload++; break;
    default:              t->stats.out_of_range++; break;
    }
    return true;
}

bool tfluna_stuck(const tfluna_t *t, uint64_t now_us)
{
    return t->last_ok_us == 0 || (now_us > t->last_ok_us && now_us - t->last_ok_us > TFLUNA_SILENT_US);
}

const char *tfluna_status_name(tfluna_status_t s)
{
    switch (s) {
    case TFLUNA_OK_RANGE:  return "ok";
    case TFLUNA_LOW_AMP:   return "low_amp";
    case TFLUNA_OVERLOAD:  return "overload";
    case TFLUNA_TOO_CLOSE: return "too_close";
    case TFLUNA_TOO_FAR:   return "too_far";
    }
    return "?";
}

const char *tfluna_strerror(int err)
{
    switch (err) {
    case TFLUNA_OK:           return "ok";
    case TFLUNA_E_BAD_CONFIG: return "bad config";
    case TFLUNA_E_NO_ANSWER:  return "no answer (pin 5 at GND before power-on? SDA/SCL? 5 V?)";
    case TFLUNA_E_NOT_LUNA:   return "not a TF-Luna (signature)";
    case TFLUNA_E_OLD_FW:     return "TF-Luna firmware before 1.0.7 (no I2C)";
    case TFLUNA_E_CONFIG:     return "writing mode / enable / rate failed";
    default:                  return "?";
    }
}
