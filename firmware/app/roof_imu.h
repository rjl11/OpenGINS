/* The roof IMU, whichever is fitted on GP0 / GP1: the TM210 on UART0 or the
 * ISM330DHCX on I2C0 (plans/imu-ism330dhcx.md, "Which IMU is fitted").
 * main.c asks this module instead of a driver. Core 0 only. */
#ifndef ROOF_IMU_H
#define ROOF_IMU_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_types.h"
#include "ism330dhcx.h"
#include "tm210.h"
#include "uart_dma.h"

/* At boot, before UART0 is set up: listens about 200 ms on GP1 for a TM210's
 * stream; on silence asks for an ISM330DHCX on I2C0. IMU_TYPE_ISM330 when one
 * answered (it is then configured and running, or retrying), else
 * IMU_TYPE_TM210: the caller sets up UART0 and calls roof_imu_start_tm210().
 * The choice holds until reboot. */
imu_type_t roof_imu_detect(void);

void roof_imu_start_tm210(uart_dma_t *port, const tm210_config_t *cfg);

/* The ISM330DHCX's FIFO reads, as read (ism330dhcx_set_raw_fn()); the
 * TM210's bytes are taken from its UART ring by main.c instead. Call before
 * roof_imu_detect() to catch the first read. */
void roof_imu_set_raw_fn(ism330dhcx_raw_fn fn);

imu_type_t roof_imu_type(void);
const char *roof_imu_name(void);        /* "TM210" or "ISM330DHCX"          */

/* As tm210_poll(): call until false; true for every new sample. */
bool roof_imu_poll(imu_sample_t *out);

void roof_imu_info(imu_info_t *out);
bool roof_imu_running(void);
const char *roof_imu_state_name(void);
const char *roof_imu_error(void);       /* NULL while there is none         */
uint32_t roof_imu_rate_hz(void);
uint32_t roof_imu_gaps(void);
uint32_t roof_imu_errors(void);         /* TM210 CRC errors, ISM330 I2C faults */
void roof_imu_reconfigure(void);

/* The driver itself, for its own status fields; NULL when not fitted. */
tm210_t *roof_imu_tm210(void);
const ism330dhcx_t *roof_imu_ism330(void);

#endif
