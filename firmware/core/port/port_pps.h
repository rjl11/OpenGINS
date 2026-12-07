/* The receiver's PPS on a GPIO, one handler for every receiver driver.
 *
 * The platform's edge interrupt (firmware/port/<platform>/port_pps.c) takes
 * port_time_us() at the rising edge and calls port_pps_edge(); the drivers
 * read the last edge through port_pps_read(), passed to them as a callback
 * in their config. */
#ifndef PORT_PPS_H
#define PORT_PPS_H

#include <stdbool.h>
#include <stdint.h>

/* Rising-edge capture with a pull-down (no edges from an unconnected pin).
 * False for pin < 0. Call once. */
bool port_pps_init(int pin);

/* The edge count since boot; *t_us gets the last edge's time, left as it
 * was while the count is 0. */
uint32_t port_pps_read(uint64_t *t_us);

/* One rising edge at t_us, from the platform's interrupt. */
void port_pps_edge(uint64_t t_us);

#endif
