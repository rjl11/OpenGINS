#include "fault_guard.h"

#include "hardware/address_mapped.h"
#include "hardware/regs/m33.h"
#include "hardware/structs/psm.h"
#include "hardware/structs/watchdog.h"
#include "pico/platform/sections.h"

extern char __StackLimit; /* the end of the heap: core 0's stack room ends here */

/* A small stack per core for the fault handler: the faulting core's own
 * stack may be at its limit (or corrupt). Used by the naked handler below. */
uint32_t fault_guard_stack[2][64] __attribute__((aligned(8), used));

void fault_guard_init_core0(void) { fault_guard_set_limit(&__StackLimit); }

bool fault_guard_take(unsigned *core, uint32_t *cfsr)
{
    const uint32_t s0 = watchdog_hw->scratch[0];
    if ((s0 & FAULT_GUARD_MAGIC_MSK) != FAULT_GUARD_MAGIC) {
        return false;
    }
    *core = s0 & 0xFu;
    *cfsr = watchdog_hw->scratch[1];
    watchdog_hw->scratch[0] = 0;
    watchdog_hw->scratch[1] = 0;
    return true;
}

/* Records the fault and resets the chip as watchdog_reboot() does, but with
 * register writes only, so nothing here runs from flash (a fault while the
 * flash is being written would otherwise fault again). */
void __attribute__((used, noreturn)) __not_in_flash_func(fault_guard_record)(uint32_t core)
{
    const uint32_t cfsr = *(volatile uint32_t *)(PPB_BASE + M33_CFSR_OFFSET);
    watchdog_hw->scratch[0] = FAULT_GUARD_MAGIC | (core & 0xFu);
    watchdog_hw->scratch[1] = cfsr;
    watchdog_hw->scratch[4] = 0; /* not a reboot into a given PC */
    hw_set_bits(&psm_hw->wdsel, PSM_WDSEL_BITS & ~(PSM_WDSEL_ROSC_BITS | PSM_WDSEL_XOSC_BITS));
    hw_set_bits(&watchdog_hw->ctrl, WATCHDOG_CTRL_TRIGGER_BITS);
    for (;;) {
        __asm volatile("nop");
    }
}

/* Replaces the SDK's weak handler (a breakpoint loop). Naked: the faulting
 * core's stack may be at its limit, so it first lifts the limit and moves to
 * this core's fault stack before calling anything. */
void __attribute__((naked, noreturn)) __not_in_flash_func(isr_hardfault)(void)
{
    __asm volatile(
        "movs r1, #0                \n"
        "msr  msplim, r1            \n"
        "ldr  r1, =0xd0000000       \n" /* SIO CPUID */
        "ldr  r0, [r1]              \n"
        "ldr  r1, =fault_guard_stack\n"
        "lsls r2, r0, #8            \n" /* 256 B per core */
        "add  r1, r1, r2            \n"
        "add  r1, r1, #256          \n"
        "msr  msp, r1               \n"
        "b    fault_guard_record    \n");
}
