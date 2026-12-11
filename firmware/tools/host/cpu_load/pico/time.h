/* Host stand-in for pico/time.h, for test_cpu_load.c. */
#ifndef HOST_PICO_TIME_H
#define HOST_PICO_TIME_H
#include <stdint.h>
extern uint64_t host_time_us;
static inline uint64_t time_us_64(void) { return host_time_us; }
#endif
