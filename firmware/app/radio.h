/*
 * The CYW43439 on a Pico 2 W, started once for whoever needs it first: the
 * Wi-Fi web server (web/web.c) and Bluetooth (bt/bt_nus.c) share the chip
 * and its cyw43_arch background context. Core 0 only.
 */
#ifndef RADIO_H
#define RADIO_H

#include <stdbool.h>

/* cyw43_arch_init() on the first call (it loads the chip's firmware and
 * blocks for a few hundred ms, so call it before the sensor UARTs start);
 * later calls return the first result. */
bool radio_init(void);

#endif
