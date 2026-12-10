#include "ism330dhcx.h"

#include <stdio.h>
#include <string.h>

#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "pico/time.h"

#define REG_TIMEOUT_US     2000u     /* one short register transfer          */
#define XFER_TIMEOUT_US    10000u    /* one FIFO read: about 3 ms at 400 kHz */
#define LOST_US            100000u   /* no samples for this long: lost       */
#define RETRY_US           1000000u
#define POLL_US            2000u     /* without INT1: FIFO_STATUS period     */
#define CHECK_US           1000000u  /* overrun check                        */
#define ERR_LIMIT          3u        /* bus faults in a row before a retry   */

#define N_CMD   (ISM330_WTM_WORDS * (1u + ISM330_WORD_BYTES))
#define N_RX    (ISM330_WTM_WORDS * ISM330_WORD_BYTES)

#define LOG(d, ...) do { if ((d)->cfg.verbose) { printf("[ism330] " __VA_ARGS__); printf("\n"); } } while (0)

static uint32_t s_err_run; /* bus faults in a row */

/* ---- Register access (blocking, with timeouts) ------------------------------ */

static bool reg_write(const ism330dhcx_t *d, uint8_t reg, uint8_t val)
{
    const uint8_t b[2] = { reg, val };
    return i2c_write_timeout_us(d->cfg.i2c, d->addr, b, 2, false, REG_TIMEOUT_US) == 2;
}

static bool reg_read_at(i2c_inst_t *i2c, uint8_t addr, uint8_t reg, uint8_t *dst, size_t n)
{
    if (i2c_write_timeout_us(i2c, addr, &reg, 1, true, REG_TIMEOUT_US) != 1) {
        return false;
    }
    return i2c_read_timeout_us(i2c, addr, dst, n, false, REG_TIMEOUT_US + 100u * (uint)n) == (int)n;
}

static bool reg_read(const ism330dhcx_t *d, uint8_t reg, uint8_t *dst, size_t n)
{
    return reg_read_at(d->cfg.i2c, d->addr, reg, dst, n);
}

/* ---- Bus set-up -------------------------------------------------------------- */

static void bus_on(const ism330dhcx_config_t *cfg)
{
    i2c_init(cfg->i2c, cfg->baud_hz);
    gpio_set_function((uint)cfg->sda_pin, GPIO_FUNC_I2C);
    gpio_set_function((uint)cfg->scl_pin, GPIO_FUNC_I2C);
    /* The breakout has 10 kOhm pull-ups of its own. */
    gpio_pull_up((uint)cfg->sda_pin);
    gpio_pull_up((uint)cfg->scl_pin);
}

/* I2C bus recovery, as in drivers/bmp581: a chip cut off mid-read can hold
 * SDA low until it gets the rest of its clocks. */
static void bus_recover(const ism330dhcx_config_t *cfg)
{
    const uint sda = (uint)cfg->sda_pin;
    const uint scl = (uint)cfg->scl_pin;

    i2c_deinit(cfg->i2c);
    gpio_init(sda); /* input, output latch 0 */
    gpio_init(scl);
    gpio_pull_up(sda);
    gpio_pull_up(scl);
    sleep_us(5);
    for (int i = 0; i < 9 && !gpio_get(sda); i++) {
        gpio_set_dir(scl, GPIO_OUT);
        sleep_us(5);
        gpio_set_dir(scl, GPIO_IN);
        sleep_us(5);
    }
    gpio_set_dir(sda, GPIO_OUT); /* STOP: SDA rises while SCL is high */
    sleep_us(5);
    gpio_set_dir(sda, GPIO_IN);
    sleep_us(5);
}

bool ism330dhcx_probe(const ism330dhcx_config_t *cfg, uint8_t *addr)
{
    if (cfg == NULL || addr == NULL || cfg->i2c == NULL || cfg->sda_pin < 0 || cfg->scl_pin < 0) {
        return false;
    }
    /* GP0/GP1 may be a TM210's UART, whose TX drives SCL push-pull: keep the
     * pads weak while asking, so a short fight stays small. */
    bus_on(cfg);
    gpio_set_drive_strength((uint)cfg->sda_pin, GPIO_DRIVE_STRENGTH_2MA);
    gpio_set_drive_strength((uint)cfg->scl_pin, GPIO_DRIVE_STRENGTH_2MA);
    static const uint8_t k_addr[2] = { ISM330_ADDR_LO, ISM330_ADDR_HI };
    bool found = false;
    /* The chip needs up to about 10 ms after power-up (boot time). */
    for (int tries = 0; tries < 3 && !found; tries++) {
        if (tries) sleep_ms(10);
        for (unsigned i = 0; i < 2 && !found; i++) {
            uint8_t who = 0;
            if (reg_read_at(cfg->i2c, k_addr[i], ISM330_REG_WHO_AM_I, &who, 1) && who == ISM330_WHO_AM_I_VAL) {
                *addr = k_addr[i];
                found = true;
            }
        }
    }
    gpio_set_drive_strength((uint)cfg->sda_pin, GPIO_DRIVE_STRENGTH_4MA);
    gpio_set_drive_strength((uint)cfg->scl_pin, GPIO_DRIVE_STRENGTH_4MA);
    if (!found) {
        i2c_deinit(cfg->i2c);
        gpio_init((uint)cfg->sda_pin);
        gpio_init((uint)cfg->scl_pin);
        gpio_disable_pulls((uint)cfg->sda_pin);
        gpio_disable_pulls((uint)cfg->scl_pin);
    }
    return found;
}

/* ---- Configuration ----------------------------------------------------------- */

static int configure(ism330dhcx_t *d)
{
    uint8_t v = 0;
    if (!reg_read(d, ISM330_REG_WHO_AM_I, &v, 1) || v != ISM330_WHO_AM_I_VAL) {
        return ISM330DHCX_E_NO_CHIP;
    }
    if (!reg_write(d, ISM330_REG_CTRL3_C, ISM330_CTRL3_SW_RESET)) {
        return ISM330DHCX_E_BUS;
    }
    bool reset_done = false;
    for (int i = 0; i < 50 && !reset_done; i++) {
        sleep_us(100);
        reset_done = reg_read(d, ISM330_REG_CTRL3_C, &v, 1) && (v & ISM330_CTRL3_SW_RESET) == 0;
    }
    if (!reset_done) {
        return ISM330DHCX_E_RESET;
    }
    for (unsigned i = 0; i < ism330_target_n; i++) {
        if (!reg_write(d, ism330_target[i].reg, ism330_target[i].val)) {
            return ISM330DHCX_E_BUS;
        }
    }
    for (unsigned i = 0; i < ism330_target_n; i++) {
        if (!reg_read(d, ism330_target[i].reg, &v, 1)) {
            return ISM330DHCX_E_BUS;
        }
        if (v != ism330_target[i].val) {
            LOG(d, "register %02Xh reads %02X, wrote %02X", ism330_target[i].reg, v, ism330_target[i].val);
            return ISM330DHCX_E_READBACK;
        }
    }
    if (!reg_read(d, ISM330_REG_FREQ_FINE, &v, 1)) {
        return ISM330DHCX_E_BUS;
    }
    d->stats.freq_fine = (int8_t)v;
    d->stats.odr_hz = ism330_odr_hz((int8_t)v);

    /* A fresh time base; the decoder's statistics carry on. */
    const ism330_dec_stats_t st = d->dec.st;
    ism330_dec_init(&d->dec, (int8_t)v);
    d->dec.st = st;
    d->q_rd = d->q_wr = 0;
    d->xfer = false;
    const uint64_t now = time_us_64();
    d->last_data_us = now;
    d->next_poll_us = now;
    d->next_check_us = now + CHECK_US;
    s_err_run = 0;
    return ISM330DHCX_OK;
}

static void set_error(ism330dhcx_t *d, int err)
{
    if (d->last_error != err) {
        LOG(d, "%s", ism330dhcx_strerror(err));
    }
    d->last_error = err;
}

/* ---- FIFO read by DMA --------------------------------------------------------- */

static void build_cmds(ism330dhcx_t *d)
{
    unsigned k = 0;
    for (unsigned w = 0; w < ISM330_WTM_WORDS; w++) {
        /* Register address 78h, then 7 reads after a repeated start; a
         * repeated start before each later word, a STOP after the last. */
        d->cmd[k++] = ISM330_REG_FIFO_TAG | (w ? I2C_IC_DATA_CMD_RESTART_BITS : 0u);
        for (unsigned b = 0; b < ISM330_WORD_BYTES; b++) {
            uint32_t c = I2C_IC_DATA_CMD_CMD_BITS;
            if (b == 0) c |= I2C_IC_DATA_CMD_RESTART_BITS;
            if (w == ISM330_WTM_WORDS - 1u && b == ISM330_WORD_BYTES - 1u) c |= I2C_IC_DATA_CMD_STOP_BITS;
            d->cmd[k++] = c;
        }
    }
}

static void xfer_start(ism330dhcx_t *d, uint64_t now)
{
    i2c_hw_t *hw = i2c_get_hw(d->cfg.i2c);
    /* The target address is the chip's: the blocking calls set it, and
     * nothing else uses this bus. */
    (void)hw->clr_tx_abrt;
    while (hw->rxflr) {
        (void)hw->data_cmd;
    }
    hw->dma_cr = I2C_IC_DMA_CR_TDMAE_BITS | I2C_IC_DMA_CR_RDMAE_BITS;

    dma_channel_config rc = dma_channel_get_default_config((uint)d->dma_rx);
    channel_config_set_transfer_data_size(&rc, DMA_SIZE_8);
    channel_config_set_read_increment(&rc, false);
    channel_config_set_write_increment(&rc, true);
    channel_config_set_dreq(&rc, i2c_get_dreq(d->cfg.i2c, false));
    dma_channel_configure((uint)d->dma_rx, &rc, d->rx, &hw->data_cmd, N_RX, true);

    dma_channel_config tc = dma_channel_get_default_config((uint)d->dma_tx);
    channel_config_set_transfer_data_size(&tc, DMA_SIZE_32);
    channel_config_set_read_increment(&tc, true);
    channel_config_set_write_increment(&tc, false);
    channel_config_set_dreq(&tc, i2c_get_dreq(d->cfg.i2c, true));
    dma_channel_configure((uint)d->dma_tx, &tc, &hw->data_cmd, d->cmd, N_CMD, true);

    d->xfer = true;
    d->xfer_t_us = now;
}

static void xfer_stop(ism330dhcx_t *d)
{
    i2c_hw_t *hw = i2c_get_hw(d->cfg.i2c);
    dma_channel_abort((uint)d->dma_tx);
    dma_channel_abort((uint)d->dma_rx);
    hw->dma_cr = 0;
    (void)hw->clr_tx_abrt;
    d->xfer = false;
}

static void queue_push(ism330dhcx_t *d, const imu_sample_t *s)
{
    if (d->q_wr - d->q_rd >= ISM330DHCX_QUEUE) {
        d->q_rd++; /* full: the oldest goes (the caller polls far more often) */
    }
    d->q[d->q_wr++ & (ISM330DHCX_QUEUE - 1u)] = *s;
}

/* Checks a running read. */
static void xfer_poll(ism330dhcx_t *d, uint64_t now)
{
    i2c_hw_t *hw = i2c_get_hw(d->cfg.i2c);
    const bool abrt = (hw->raw_intr_stat & I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS) != 0;
    if (abrt || now - d->xfer_t_us > XFER_TIMEOUT_US) {
        xfer_stop(d);
        d->stats.i2c_errors++;
        set_error(d, ISM330DHCX_E_BUS);
        if (++s_err_run >= ERR_LIMIT) {
            d->state = ISM330DHCX_ST_RETRY;
            d->next_poll_us = now;
        }
        return;
    }
    if (dma_channel_is_busy((uint)d->dma_rx)) {
        return;
    }
    hw->dma_cr = 0;
    d->xfer = false;
    s_err_run = 0;
    d->stats.reads++;
    const uint32_t us = (uint32_t)(now - d->xfer_t_us);
    if (us > d->stats.read_us_max) d->stats.read_us_max = us;

    if (d->raw_fn) {
        d->raw_fn(d->xfer_t_us, d->rx, N_RX);
    }
    imu_sample_t out[ISM330_DEC_MAX_OUT];
    const unsigned n = ism330_dec_feed(&d->dec, d->rx, ISM330_WTM_WORDS, d->xfer_t_us, out);
    for (unsigned i = 0; i < n; i++) {
        queue_push(d, &out[i]);
    }
    if (n) {
        d->last_data_us = now;
        if (d->last_error == ISM330DHCX_E_BUS || d->last_error == ISM330DHCX_E_LOST) {
            d->last_error = ISM330DHCX_OK;
        }
    }
}

/* ---- Public ------------------------------------------------------------------ */

int ism330dhcx_init(ism330dhcx_t *d, const ism330dhcx_config_t *cfg, uint8_t addr)
{
    if (d == NULL || cfg == NULL || cfg->i2c == NULL || cfg->sda_pin < 0 || cfg->scl_pin < 0) {
        return ISM330DHCX_E_BAD_CONFIG;
    }
    const ism330dhcx_raw_fn raw_fn = d->raw_fn; /* may be set before init */
    memset(d, 0, sizeof *d);
    d->raw_fn = raw_fn;
    d->cfg = *cfg;
    d->addr = addr;
    d->dma_tx = d->dma_rx = -1;
    if (cfg->int_pin >= 0) {
        /* INT1 must not be pulled up at the chip's power-up. */
        gpio_init((uint)cfg->int_pin);
        gpio_pull_down((uint)cfg->int_pin);
    }
    d->dma_tx = dma_claim_unused_channel(false);
    d->dma_rx = dma_claim_unused_channel(false);
    if (d->dma_tx < 0 || d->dma_rx < 0) {
        set_error(d, ISM330DHCX_E_NO_DMA);
        return ISM330DHCX_E_NO_DMA;
    }
    build_cmds(d);
    ism330_dec_init(&d->dec, 0);
    const uint64_t now = time_us_64();
    d->rate_win_end_us = now + 1000000u;
    int rc = configure(d);
    if (rc != ISM330DHCX_OK) {
        set_error(d, rc);
        d->state = ISM330DHCX_ST_RETRY;
        d->next_poll_us = now + RETRY_US;
        return rc;
    }
    d->state = ISM330DHCX_ST_RUN;
    LOG(d, "at 0x%02X: %.1f Hz (FREQ_FINE %d), FIFO watermark %u words, INT1 %s", addr,
        (double)d->stats.odr_hz, d->stats.freq_fine, ISM330_WTM_WORDS, cfg->int_pin >= 0 ? "used" : "not wired");
    return ISM330DHCX_OK;
}

static void step(ism330dhcx_t *d, uint64_t now)
{
    if (now >= d->rate_win_end_us) {
        d->stats.rate_hz = d->rate_count;
        d->rate_count = 0;
        d->rate_win_end_us = now + 1000000u;
    }
    switch (d->state) {
    case ISM330DHCX_ST_RUN:
        if (d->xfer) {
            xfer_poll(d, now);
            break;
        }
        if (now - d->last_data_us > LOST_US) {
            set_error(d, ISM330DHCX_E_LOST);
            d->state = ISM330DHCX_ST_RETRY;
            d->next_poll_us = now;
            break;
        }
        if (now >= d->next_check_us) {
            /* Overrun check once a second (FIFO_STATUS2). */
            uint8_t st[2];
            d->next_check_us = now + CHECK_US;
            if (reg_read(d, ISM330_REG_FIFO_STATUS1, st, 2) && (st[1] & ISM330_FIFO_STATUS2_OVR)) {
                d->stats.overruns++;
            }
        }
        if (d->cfg.int_pin >= 0) {
            if (gpio_get((uint)d->cfg.int_pin)) {
                xfer_start(d, time_us_64());
            }
        } else if (now >= d->next_poll_us) {
            uint8_t st[2];
            d->next_poll_us = now + POLL_US;
            if (reg_read(d, ISM330_REG_FIFO_STATUS1, st, 2) &&
                ((st[0] | (st[1] << 8)) & ISM330_FIFO_DIFF_MASK) >= ISM330_WTM_WORDS) {
                xfer_start(d, time_us_64());
            }
        }
        break;
    case ISM330DHCX_ST_RETRY:
        if (now < d->next_poll_us) {
            break;
        }
        if (d->xfer) xfer_stop(d);
        bus_recover(&d->cfg);
        bus_on(&d->cfg);
        d->stats.reinits++;
        int rc = configure(d);
        if (rc == ISM330DHCX_OK) {
            d->state = ISM330DHCX_ST_RUN;
            d->last_error = ISM330DHCX_OK;
            LOG(d, "running again (%lu configurations)", (unsigned long)d->stats.reinits + 1u);
        } else {
            set_error(d, rc);
            d->next_poll_us = time_us_64() + RETRY_US;
        }
        break;
    default:
        break;
    }
}

bool ism330dhcx_poll(ism330dhcx_t *d, imu_sample_t *out)
{
    if (d->q_rd == d->q_wr) {
        step(d, time_us_64());
    }
    if (d->q_rd == d->q_wr) {
        return false;
    }
    *out = d->q[d->q_rd++ & (ISM330DHCX_QUEUE - 1u)];
    d->stats.samples++;
    d->rate_count++;
    return true;
}

void ism330dhcx_reconfigure(ism330dhcx_t *d)
{
    if (d->state == ISM330DHCX_ST_OFF) {
        return;
    }
    d->state = ISM330DHCX_ST_RETRY;
    d->next_poll_us = time_us_64();
}

void ism330dhcx_info(const ism330dhcx_t *d, imu_info_t *out)
{
    out->type = IMU_TYPE_ISM330;
    out->running = d->state == ISM330DHCX_ST_RUN;
    out->id_known = true;
    out->id = IMU_ID_ISM330;
    out->temp_valid = d->dec.temp_valid;
    out->temperature_c = d->dec.temperature_c;
}

const char *ism330dhcx_state_name(ism330dhcx_state_t s)
{
    switch (s) {
    case ISM330DHCX_ST_OFF:   return "off";
    case ISM330DHCX_ST_RUN:   return "run";
    case ISM330DHCX_ST_RETRY: return "retry";
    default:                  return "?";
    }
}

const char *ism330dhcx_strerror(int err)
{
    switch (err) {
    case ISM330DHCX_OK:           return "ok";
    case ISM330DHCX_E_BAD_CONFIG: return "bad configuration";
    case ISM330DHCX_E_NO_CHIP:    return "no ISM330DHCX answers (WHO_AM_I)";
    case ISM330DHCX_E_RESET:      return "software reset did not finish";
    case ISM330DHCX_E_READBACK:   return "configuration read back differs";
    case ISM330DHCX_E_NO_DMA:     return "no free DMA channel";
    case ISM330DHCX_E_LOST:       return "data stopped";
    case ISM330DHCX_E_BUS:        return "I2C transfer aborted or timed out";
    default:                      return "unknown error";
    }
}
