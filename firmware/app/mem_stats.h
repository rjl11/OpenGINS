/* Heap and core 0 stack use, for the status report (core 1's stack is
 * nav_stack_used() in nav_core1.h). The Pico's SRAM is static data first, then
 * the heap (malloc: lwIP's mem_malloc is its own static pool, BTstack and the
 * CYW43 driver use malloc) up to the stacks; this shows how much of the heap
 * was ever taken and how deep core 0's stack ever went.
 *
 * Core 0 only. */
#ifndef MEM_STATS_H
#define MEM_STATS_H

#include <stdint.h>

typedef struct {
    uint32_t heap_size;  /* bytes between the end of the static data and the heap limit */
    uint32_t heap_peak;  /* most the heap has grown to (the break; newlib rarely gives it back) */
    uint32_t heap_used;  /* allocated by malloc right now */
    uint32_t heap_free;  /* size not yet taken (heap_size - heap_peak) */
    uint32_t stack0_size; /* the room core 0's stack has: down to the end of the heap, bytes */
    uint32_t stack0_reserved; /* what the linker reserves of it (PICO_STACK_SIZE, 2 KB); deeper is unguarded */
    uint32_t stack0_used; /* deepest it has gone, bytes (stack0_size if it filled up) */
} mem_stats_t;

/* Fill core 0's unused stack with a pattern. Call first in main(), while the
 * stack is still shallow. */
void mem_stats_init(void);

void mem_stats_get(mem_stats_t *m);

#endif
