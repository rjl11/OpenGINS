/* port.h for the host tests: time is a variable the test sets, no
 * interrupts. */
#ifndef PORT_IMPL_H
#define PORT_IMPL_H

#include <stdint.h>

extern uint64_t host_time_us;   /* defined by each test that uses it */

static inline uint64_t port_time_us(void) { return host_time_us; }

typedef uint32_t port_irq_t;
static inline port_irq_t port_irq_save(void) { return 0; }
static inline void port_irq_restore(port_irq_t s) { (void)s; }

#define CORE_ROM
#define CORE_COLD
#define CORE_NOINIT(name) name

#endif
