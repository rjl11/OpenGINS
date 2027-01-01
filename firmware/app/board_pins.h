/*
 * Every pin, bus instance and baud rate of the board, in one place.
 * Nothing else in the firmware names a GPIO number.
 *
 * These are suggested assignments (plans/rp2350-feasibility.md fixes only the
 * peripherals, not the pins). Change them here to match the wiring.
 * Header pin numbers and alternate functions: docs/pico2w-pinout.svg.
 * Wiring diagrams: docs/wiring-coproc.svg and docs/wiring-coproc-full.svg, the
 * main unit with the network coprocessor (firmware/tools/wiring_coproc_svg.py);
 * docs/wiring.svg, the earlier one-board unit (firmware/tools/wiring_svg.py).
 * Update both scripts and all three drawings when a pin here changes.
 *
 *   GP0   UART0 TX  -> TM210 RXD   or  I2C0 SDA <> ISM330DHCX SDA
 *   GP1   UART0 RX  <- TM210 TXD   or  I2C0 SCL -> ISM330DHCX SCL
 *                      (one IMU or the other, found at boot: app/roof_imu.c,
 *                      plans/imu-ism330dhcx.md)
 *   GP2   I2C1 SDA  <> BMP581, TF-Luna (rodless pole, optional)
 *   GP3   I2C1 SCL  -> BMP581, TF-Luna
 *   GP4   UART1 TX  -> UM980 COM1 RX (or COM2 / COM3, found at boot)
 *   GP5   UART1 RX  <- UM980 COM1 TX (the same port)
 *   GP6   GPIO in   <- UM980 PPS
 *   GP7   GPIO in   <- BMP581 INT
 *   GP8             free
 *   GP9   GPIO out  -> microSD CS          (SD card logging, when fitted)
 *   GP10, GP11      free (the camera unit talks over the network only)
 *   GP12  GPIO in   <- speed input A: wheel / ISO 11786 pulses, or encoder A
 *   GP13  GPIO in   <- speed input B: quadrature encoder B (unused for one Hall)
 *                      (both behind an opto-isolated 12 V input stage,
 *                      plans/wheel-odometry-aiding.md)
 *   GP14  SPI1 SCK  -> microSD CLK
 *   GP15  SPI1 TX   -> microSD DI (CMD)
 *   GP16  SPI0 RX   <- W5500 MISO   (Ethernet, when fitted)
 *   GP17  GPIO out  -> W5500 CS
 *   GP18  SPI0 SCK  -> W5500 SCLK
 *   GP19  SPI0 TX   -> W5500 MOSI
 *   GP20  GPIO out  -> W5500 RSTn
 *   GP21  GPIO in   <- W5500 INTn   (not used yet, polled)
 *         GP16-21 carry the network coprocessor's link instead of the
 *         W5500 in the split (PIN_LINK_*, plans/coprocessor-split.md)
 *   GP22            reserved: web-mode switch (plans/web-config-server.md),
 *                   Pico 2 W only
 *   GP26  GPIO in   <- ISM330DHCX INT1 (FIFO watermark; ISM330 only)
 *   GP28  SPI1 RX   <- microSD DO (DAT0)  (plans/sd-card-logging.md)
 *   GP23/24/25/29   Pico 2 W: used by the CYW43439. Plain Pico 2: the board's
 *                   own SMPS power-save, VBUS sense, LED and VSYS/3 (ADC3);
 *                   not used by the firmware either way
 *
 * Both boards (cmake -DPICO_BOARD=pico2_w|pico2,
 * plans/pico-variants-and-options.md) use the same pins.
 *
 * The UM980 module runs from 5 V. Check its UART and PPS logic level against
 * the Pico's 3.3 V GPIO before connecting it.
 */
#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include "hardware/i2c.h"
#include "hardware/spi.h"
#include "hardware/uart.h"

/* TM210 IMU on UART0 (plans/imu-tm210.md). */
#define PIN_TM210_UART        uart0
#define PIN_TM210_TX          0
#define PIN_TM210_RX          1
#define TM210_BAUD            921600

/* Or the ISM330DHCX breakout on the same two pins as I2C0
 * (plans/imu-ism330dhcx.md), with its INT1 on GP26. Adafruit's board has
 * its own 10 kOhm pull-ups and level shifters; 400 kHz until 1 MHz is
 * checked on the bench. */
#define PIN_ISM330_I2C        i2c0
#define PIN_ISM330_SDA        PIN_TM210_TX
#define PIN_ISM330_SCL        PIN_TM210_RX
#define PIN_ISM330_INT        26
#define ISM330_I2C_HZ         400000

/* BMP581 barometer on I2C1 (firmware/drivers/bmp581). */
#define PIN_BMP581_I2C        i2c1
#define PIN_BMP581_SDA        2
#define PIN_BMP581_SCL        3
#define PIN_BMP581_INT        7
#define BMP581_I2C_HZ         400000

/* TF-Luna lidar for the rodless survey pole (plans/rodless-pole.md,
 * firmware/drivers/tfluna) on the same I2C1 bus as the BMP581, in its I2C
 * mode (its pin 5 to GND before power-on), powered from 5 V; no data-ready
 * pin, it is polled. */
#define PIN_TFLUNA_I2C        PIN_BMP581_I2C
#define PIN_TFLUNA_SDA        PIN_BMP581_SDA
#define PIN_TFLUNA_SCL        PIN_BMP581_SCL
#define TFLUNA_I2C_HZ         BMP581_I2C_HZ
#define TFLUNA_I2C_ADDR       0x10

/* The UM980 on UART1 (plans/gnss-um98x-config.md). */
#define PIN_UM980_UART        uart1
#define PIN_UM980_TX          4
#define PIN_UM980_RX          5
#define PIN_UM980_PPS         6
#define UM980_BAUD            460800

/* Wheel / ground-speed pulses (plans/wheel-odometry-aiding.md). One Hall
 * sensor or ISO 11786 signal on A, or a quadrature encoder on A and B. */
#define PIN_SPEED_A           12
#define PIN_SPEED_B           13

/* W5500 Ethernet on SPI0 (plans/ethernet-w5500-agopenweb.md), the pins of
 * WIZnet's W5500-EVB-Pico. Driven only while the web setting "Ethernet
 * fitted" is on; otherwise left as inputs. Do not assign them to anything
 * else. */
#define PIN_W5500_SPI         spi0
#define PIN_W5500_MISO        16
#define PIN_W5500_CS          17
#define PIN_W5500_SCK         18
#define PIN_W5500_MOSI        19
#define PIN_W5500_RST         20
#define PIN_W5500_INT         21

/* The network coprocessor on the same six pins, in place of the W5500
 * (plans/coprocessor-split.md, "Pins"): a PIO UART with flow control
 * (drivers/link_pio), its reset and the sync line. Used by the main unit's
 * link (app/link_main.c), never together with the W5500. Active low: CTS
 * low = the coprocessor can take bytes, RTS low = we can. */
#define PIN_LINK_TX           16  /* -> co RX (Pico 2 W GP1)                */
#define PIN_LINK_RX           17  /* <- co TX (Pico 2 W GP0)                */
#define PIN_LINK_CTS          18  /* <- co RTS (Pico 2 W GP3)               */
#define PIN_LINK_RTS          19  /* -> co CTS (Pico 2 W GP2)               */
#define PIN_LINK_CO_RESET     20  /* -> co RUN, open drain                  */
#define PIN_LINK_SYNC         21  /* -> co sync in (Pico 2 W GP4)           */
#define LINK_BAUD             4000000

/* microSD card on SPI1 (plans/sd-card-logging.md, drivers/sd_card), its own
 * bus: SPI0 is the W5500's. GP28 is the only free SPI1 RX pin, which left
 * GP26 / GP27 free as ADC inputs (GP26 is now the ISM330DHCX's INT1). No card-detect pin: the card is probed. */
#define PIN_SD_SPI            spi1
#define PIN_SD_SCK            14
#define PIN_SD_MOSI           15
#define PIN_SD_MISO           28
#define PIN_SD_CS             9
#define SD_SPI_HZ             25000000

/* Reserved, not used by this build. Do not assign it to anything else. */
#define PIN_WEB_MODE_SWITCH   22

#endif /* BOARD_PINS_H */
