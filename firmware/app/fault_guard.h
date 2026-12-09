/*
 * Stack guard and fault reboot (both cores).
 *
 * Each core's MSPLIM (the Cortex-M33 stack limit) is set to the bottom of its
 * stack: a push below it faults instead of writing over whatever lies there
 * (core 0's room ends at the top of the heap, `__StackLimit`). The SDK's own
 * guard (PICO_USE_STACK_GUARDS) would put core 0's limit at `__StackBottom`,
 * only the 2 KB the linker reserves, while the stack really uses up to 6 KB
 * of the 8 KB in the two scratch banks; reserving all 8 KB in PICO_STACK_SIZE
 * doesn't fit the 4 KB scratch bank.
 *
 * Any hard fault (a stack overflow escalates to one, UsageFault being off)
 * records the core and CFSR in watchdog scratch 0 and 1 (the SDK uses 4 to 7)
 * and reboots the chip through the watchdog, instead of hanging in the SDK's
 * breakpoint loop. reset_reason.c reads the record at the next boot.
 */
#ifndef FAULT_GUARD_H
#define FAULT_GUARD_H

#include <stdbool.h>
#include <stdint.h>

#define FAULT_GUARD_MAGIC     0xFA170000u /* scratch 0: magic | core          */
#define FAULT_GUARD_MAGIC_MSK 0xFFFF0000u
#define FAULT_GUARD_CFSR_STKOF (1u << 20) /* UFSR.STKOF in the CFSR           */

/* Sets the calling core's stack limit. Inline, so core 1 runs it from SRAM. */
static inline void fault_guard_set_limit(const void *stack_bottom)
{
    uintptr_t lim = ((uintptr_t)stack_bottom + 7u) & ~(uintptr_t)7u;
    __asm volatile("msr msplim, %0" : : "r"(lim) : "memory");
}

/* Core 0: limit at `__StackLimit`. Call first in main(). */
void fault_guard_init_core0(void);

/* A fault record left by the last boot, cleared once read. */
bool fault_guard_take(unsigned *core, uint32_t *cfsr);

#endif /* FAULT_GUARD_H */
