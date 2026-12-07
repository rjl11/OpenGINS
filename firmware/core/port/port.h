/* The platform layer the shared core (firmware/core) is written against
 * (plans/teensy41-aio-port.md, "Code layout"). Each platform has its own
 * port_impl.h on the include path: firmware/port/pico for the Pico SDK,
 * firmware/tools/host for the host tests, later the Teensy's.
 *
 * Every port_impl.h provides:
 *
 *   uint64_t port_time_us(void)
 *       Microseconds since boot, monotonic, the clock every sample and
 *       epoch time in the firmware is on. Safe from any context.
 *
 *   port_irq_t port_irq_save(void)
 *   void port_irq_restore(port_irq_t s)
 *       Mask the interrupts that may touch shared state on this core and
 *       restore them. Short sections only (a few copies).
 *
 *   CORE_ROM         on a const table that may stay in flash (the Teensy
 *                    would copy it to RAM otherwise); empty on the Pico.
 *   CORE_COLD        on a function that may run from flash, off the
 *                    filter's and the ISRs' path; empty on the Pico.
 *   CORE_NOINIT(n)   a variable left out of the zeroing at boot.
 */
#ifndef PORT_H
#define PORT_H

#include <stdbool.h>
#include <stdint.h>

#include "port_impl.h"

#endif
