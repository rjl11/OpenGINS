/*
 * Pins of the Pico 2 W network coprocessor (plans/coprocessor-split.md,
 * "Coprocessor (Pico 2 W)"; docs/wiring-coproc.svg). Nothing else in
 * firmware/coproc_pico names a GPIO number. The main unit's side is in
 * firmware/app/board_pins.h (PIN_LINK_*).
 *
 *   GP0   UART0 TX   -> main GP17 (link RX)
 *   GP1   UART0 RX   <- main GP16 (link TX)
 *   GP2   UART0 CTS  <- main GP19 (its RTS; low = send)
 *   GP3   GPIO out   -> main GP18 (its CTS; low = we can take bytes),
 *                       driven from the receive ring's fill level
 *   GP4   GPIO in    <- main GP21, the sync line (rising edge stamped)
 *   GP5   GPIO in    <- the receiver's PPS, also on main GP6
 *   RUN   (pin 30)   <- main GP20, open drain
 *   GP10  SPI1 SCK   -> W5500 SCLK   (Ethernet, when fitted on the web page)
 *   GP11  SPI1 TX    -> W5500 MOSI
 *   GP12  SPI1 RX    <- W5500 MISO
 *   GP13  GPIO out   -> W5500 CS
 *   GP14  GPIO out   -> W5500 RSTn
 *   GP15  GPIO in    <- W5500 INTn   (NTP and front-unit arrival stamps)
 *
 * The W5500 is on SPI1, not on SPI0 at GP16-21 as on the old one-board
 * unit: SPI0's pins GP0-3 are the link's, so an SPI link (plans/
 * coprocessor-split.md, "SPI or UART") needs no rewiring of either.
 */
#ifndef CO_BOARD_PINS_H
#define CO_BOARD_PINS_H

#define CO_LINK_UART       uart0
#define PIN_CO_LINK_TX     0
#define PIN_CO_LINK_RX     1
#define PIN_CO_LINK_CTS    2
#define PIN_CO_LINK_RTS    3
#define PIN_CO_SYNC        4
#define PIN_CO_PPS         5
#define CO_LINK_BAUD       4000000

/* W5500 Ethernet (app/eth.c, drivers/w5500), names as on the main board. */
#define PIN_W5500_SPI      spi1
#define PIN_W5500_SCK      10
#define PIN_W5500_MOSI     11
#define PIN_W5500_MISO     12
#define PIN_W5500_CS       13
#define PIN_W5500_RST      14
#define PIN_W5500_INT      15

#endif
