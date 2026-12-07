/* The result of the CPU load meter (cpu_load.h), on its own so the filter's
 * output type (nav_types.h) needs no platform header. */
#ifndef CPU_LOAD_RESULT_H
#define CPU_LOAD_RESULT_H

#include <stdint.h>

typedef struct {
    uint16_t load_permille;  /* 0..1000                                  */
    uint32_t max_pass_us;    /* longest loop pass in the window          */
    uint32_t idle_pass_ns;   /* typical idle pass (the cost used)        */
    uint32_t idle_min_ns;    /* shortest idle pass                       */
    uint32_t idle_per_s;     /* idle passes per second                   */
    uint32_t work_per_s;     /* work passes per second                   */
} cpu_load_result_t;

#endif /* CPU_LOAD_RESULT_H */
