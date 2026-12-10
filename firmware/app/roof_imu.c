#include "roof_imu.h"

#include <stdio.h>

#include "board_pins.h"
#include "hardware/gpio.h"
#include "pico/time.h"

#define LISTEN_US 200000u /* a TM210 streams at 800 Hz once it has booted */

static imu_type_t s_type = IMU_TYPE_NONE;
static tm210_t s_tm;
static ism330dhcx_t s_ism;

/* Any low level on GP1 within LISTEN_US: a UART start bit, so a TM210.
 * With the ISM330DHCX the line is SCL, held high by its pull-up. */
static bool uart_activity(void)
{
    const uint rx = PIN_TM210_RX;
    gpio_init(rx);
    gpio_pull_up(rx);
    sleep_us(10);
    const uint64_t end = time_us_64() + LISTEN_US;
    bool seen = false;
    while (!seen && time_us_64() < end) {
        for (int i = 0; i < 256 && !seen; i++) { /* a start bit at 921600 lasts 1.1 us */
            seen = !gpio_get(rx);
        }
    }
    gpio_disable_pulls(rx);
    return seen;
}

imu_type_t roof_imu_detect(void)
{
    if (uart_activity()) {
        printf("[imu] traffic on GP1: TM210 on UART0\n");
        s_type = IMU_TYPE_TM210;
        return s_type;
    }
    const ism330dhcx_config_t cfg = {
        .i2c = PIN_ISM330_I2C, .sda_pin = PIN_ISM330_SDA, .scl_pin = PIN_ISM330_SCL,
        .baud_hz = ISM330_I2C_HZ, .int_pin = PIN_ISM330_INT, .verbose = true,
    };
    uint8_t addr;
    if (!ism330dhcx_probe(&cfg, &addr)) {
        printf("[imu] GP1 silent and no ISM330DHCX on I2C0: TM210 on UART0\n");
        s_type = IMU_TYPE_TM210;
        return s_type;
    }
    printf("[imu] ISM330DHCX on I2C0 at 0x%02X\n", addr);
    s_type = IMU_TYPE_ISM330;
    int rc = ism330dhcx_init(&s_ism, &cfg, addr);
    if (rc != ISM330DHCX_OK) {
        printf("[imu] ISM330DHCX: %s (retrying)\n", ism330dhcx_strerror(rc));
    }
    return s_type;
}

void roof_imu_set_raw_fn(ism330dhcx_raw_fn fn)
{
    ism330dhcx_set_raw_fn(&s_ism, fn);
}

void roof_imu_start_tm210(uart_dma_t *port, const tm210_config_t *cfg)
{
    s_type = IMU_TYPE_TM210;
    tm210_init(&s_tm, port, cfg);
}

imu_type_t roof_imu_type(void) { return s_type; }

const char *roof_imu_name(void)
{
    return s_type == IMU_TYPE_ISM330 ? "ISM330DHCX" : "TM210";
}

bool roof_imu_poll(imu_sample_t *out)
{
    switch (s_type) {
    case IMU_TYPE_TM210:  return tm210_poll(&s_tm, out);
    case IMU_TYPE_ISM330: return ism330dhcx_poll(&s_ism, out);
    default:              return false;
    }
}

void roof_imu_info(imu_info_t *out)
{
    if (s_type == IMU_TYPE_ISM330) {
        ism330dhcx_info(&s_ism, out);
    } else {
        tm210_info(&s_tm, out);
    }
}

bool roof_imu_running(void)
{
    if (s_type == IMU_TYPE_ISM330) return ism330dhcx_state(&s_ism) == ISM330DHCX_ST_RUN;
    return tm210_state(&s_tm) == TM210_ST_RUN;
}

const char *roof_imu_state_name(void)
{
    if (s_type == IMU_TYPE_ISM330) return ism330dhcx_state_name(ism330dhcx_state(&s_ism));
    return tm210_state_name(tm210_state(&s_tm));
}

const char *roof_imu_error(void)
{
    if (s_type == IMU_TYPE_ISM330) {
        const int e = ism330dhcx_last_error(&s_ism);
        return e == ISM330DHCX_OK ? NULL : ism330dhcx_strerror(e);
    }
    const int e = tm210_last_error(&s_tm);
    return e == TM210_OK ? NULL : tm210_strerror(e);
}

uint32_t roof_imu_rate_hz(void)
{
    return s_type == IMU_TYPE_ISM330 ? ism330dhcx_stats(&s_ism)->rate_hz : tm210_stats(&s_tm)->rate_hz;
}

uint32_t roof_imu_gaps(void)
{
    return s_type == IMU_TYPE_ISM330 ? s_ism.dec.st.gaps : tm210_stats(&s_tm)->gaps;
}

uint32_t roof_imu_errors(void)
{
    return s_type == IMU_TYPE_ISM330 ? ism330dhcx_stats(&s_ism)->i2c_errors : tm210_stats(&s_tm)->crc_errors;
}

void roof_imu_reconfigure(void)
{
    if (s_type == IMU_TYPE_ISM330) {
        ism330dhcx_reconfigure(&s_ism);
    } else {
        tm210_reconfigure(&s_tm);
    }
}

tm210_t *roof_imu_tm210(void) { return s_type == IMU_TYPE_TM210 ? &s_tm : NULL; }
const ism330dhcx_t *roof_imu_ism330(void) { return s_type == IMU_TYPE_ISM330 ? &s_ism : NULL; }
