/* port.h on the Pico SDK (RP2350). */
#ifndef PORT_IMPL_H
#define PORT_IMPL_H

#include <stdint.h>

#include "hardware/sync.h"
#include "pico/platform.h"
#include "pico/time.h"

static inline uint64_t port_time_us(void) { return time_us_64(); }

typedef uint32_t port_irq_t;
static inline port_irq_t port_irq_save(void) { return save_and_disable_interrupts(); }
static inline void port_irq_restore(port_irq_t s) { restore_interrupts(s); }

#define CORE_ROM
#define CORE_COLD
#define CORE_NOINIT(name) __uninitialized_ram(name)

#endif
