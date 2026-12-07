#include "mem_stats.h"

#include <malloc.h>
#include <unistd.h>

#define STACK_FILL 0xC3C3C3C3u
#define STACK_GUARD_B 64u /* below the current frame: left alone by the fill */

/* Linker symbols (the Pico SDK's memmap): the end of the static data, the
 * heap limit, and core 0's stack. */
extern char __end__;
extern char __HeapLimit;
extern char __StackTop;
extern char __StackBottom; /* the 2 KB the linker reserves (PICO_STACK_SIZE) */
extern char __StackLimit;  /* the end of the heap: the stack may use the room down to here */

void mem_stats_init(void)
{
    volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)&__StackLimit;
    volatile uint32_t *stop = (volatile uint32_t *)((uintptr_t)__builtin_frame_address(0) - STACK_GUARD_B);
    while (p < stop) {
        *p++ = STACK_FILL;
    }
}

void mem_stats_get(mem_stats_t *m)
{
    m->heap_size = (uint32_t)(&__HeapLimit - &__end__);
    uint32_t peak = (uint32_t)((char *)sbrk(0) - &__end__);
    m->heap_peak = peak;
    m->heap_free = m->heap_size > peak ? m->heap_size - peak : 0;
    struct mallinfo mi = mallinfo();
    m->heap_used = (uint32_t)mi.uordblks;

    m->stack0_size = (uint32_t)(&__StackTop - &__StackLimit);
    m->stack0_reserved = (uint32_t)(&__StackTop - &__StackBottom);
    const volatile uint32_t *p = (const volatile uint32_t *)(uintptr_t)&__StackLimit;
    const volatile uint32_t *top = (const volatile uint32_t *)(uintptr_t)&__StackTop;
    while (p < top && *p == STACK_FILL) {
        p++;
    }
    m->stack0_used = (uint32_t)((uintptr_t)top - (uintptr_t)p);
}
