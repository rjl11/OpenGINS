/* Host stand-in for the Pico SDK's SysTick registers, for test_cpu_load.c:
 * the test sets cvr (counting down) and the time before each pass. */
#ifndef HOST_SYSTICK_H
#define HOST_SYSTICK_H
#include <stdint.h>
typedef struct {
    uint32_t csr, rvr, cvr, calib;
} host_systick_t;
extern host_systick_t host_systick;
#define systick_hw (&host_systick)
#define M33_SYST_CSR_CLKSOURCE_BITS 0x4u
#define M33_SYST_CSR_ENABLE_BITS    0x1u
#endif
