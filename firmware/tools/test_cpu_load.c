/*
 * Host test for app/cpu_load.h (the main-loop load meter), with SysTick and
 * time_us_64() stood in by firmware/tools/host/cpu_load/.
 *
 *   gcc -O2 -Wall -Wextra -I firmware/tools/host/cpu_load -I firmware/app -I firmware/core firmware/tools/test_cpu_load.c -lm -o temp/test_cpu_load && temp/test_cpu_load
 *
 * Covers the case seen on the bench (2026-12-10): core 0's idle pass grew to
 * about 45 us, past the 16-cycle bins' 8192-cycle range, and the load read
 * 100 % with idle_pass_ns 0.
 */
#include <math.h>
#include <stdio.h>

#include "cpu_load.h"

host_systick_t host_systick;
uint64_t host_time_us;

static int s_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

#define CLK_HZ 266000000u

/* The simulated core's cycle count; the clock in us follows it. */
static uint64_t s_cyc;

static void run_cycles(uint64_t n)
{
    s_cyc += n;
    host_systick.cvr = (uint32_t)(0x00FFFFFFu - (s_cyc & 0x00FFFFFFu)); /* counts down */
    host_time_us = s_cyc * 1000000u / CLK_HZ;
}

/* One window of passes: per idle pass idle_cyc cycles (every jit-th one
 * jit_cyc longer, as if an interrupt landed in it), per work pass work_cyc,
 * one work pass after every idle_per_work idle passes. Returns the true
 * load: the work passes' and the interrupts' share of the window. */
static double window(cpu_load_t *c, cpu_load_result_t *r, uint32_t idle_cyc, uint32_t jit, uint32_t jit_cyc,
                     uint32_t work_cyc, uint32_t idle_per_work, uint64_t win_cyc)
{
    const uint64_t t0 = s_cyc;
    uint64_t busy = 0;
    uint32_t k = 0;
    bool worked = true; /* the zero-length pass before the first: not an idle one */
    while (s_cyc - t0 < win_cyc) {
        cpu_load_pass(c, worked);
        if (idle_per_work && ++k % (idle_per_work + 1u) == 0) {
            run_cycles(work_cyc);
            busy += work_cyc;
            worked = true;
        } else {
            uint32_t n = idle_cyc;
            if (jit && k % jit == 0) {
                n += jit_cyc;
                busy += jit_cyc;
            }
            run_cycles(n);
            worked = false;
        }
    }
    cpu_load_take(c, host_time_us, r);
    return (double)busy / (double)(s_cyc - t0);
}

static void start(cpu_load_t *c, uint32_t shift)
{
    s_cyc = 0;
    run_cycles(0);
    cpu_load_init(c, CLK_HZ, shift);
    run_cycles(0); /* init's write cleared the stand-in register */
    c->last_cvr = host_systick.cvr;
}

static cpu_load_t s_c;

int main(void)
{
    cpu_load_result_t r;
    double want;

    /* Core 1: a 196-cycle idle pass, 16-cycle bins. */
    start(&s_c, CPU_LOAD_SHIFT_CORE1);
    window(&s_c, &r, 196, 0, 0, 0, 0, CLK_HZ / 10);
    want = window(&s_c, &r, 196, 50, 300, 30000, 1500, CLK_HZ);
    printf("core 1: load %u permille (true %.1f), idle pass %u ns\n", r.load_permille, want * 1000, r.idle_pass_ns);
    CHECK(fabs(r.load_permille - want * 1000) < 5);
    CHECK(r.idle_pass_ns >= 730 && r.idle_pass_ns <= 745);

    /* Core 0 on the 2026-12-10 bench: 45 us idle passes (11970 cycles),
     * 900 work passes a second of 300 us, an interrupt of 30000 cycles in
     * every 20th idle pass (past twice the median, so charged as busy). */
    start(&s_c, CPU_LOAD_SHIFT_CORE0);
    want = window(&s_c, &r, 11970, 20, 30000, 80000, 13, CLK_HZ);
    printf("core 0, 45 us idle pass: load %u permille (true %.1f), idle pass %u ns, min %u ns\n", r.load_permille,
           want * 1000, r.idle_pass_ns, r.idle_min_ns);
    CHECK(r.load_permille < 1000);
    CHECK(fabs(r.load_permille - want * 1000) < 5);
    CHECK(r.idle_pass_ns >= 44900 && r.idle_pass_ns <= 45100);
    CHECK(r.idle_min_ns >= 44900 && r.idle_min_ns <= 45100);

    /* The same with 16-cycle bins (the old range): the median lands in the
     * top bin, and the fallback (the mean of all known idle passes) keeps
     * the figure off 100 %; the interrupts inside idle passes count as idle. */
    start(&s_c, CPU_LOAD_SHIFT_CORE1);
    want = window(&s_c, &r, 11970, 20, 30000, 80000, 13, CLK_HZ);
    printf("core 0, 45 us idle pass, 16-cycle bins: load %u permille (true %.1f), idle pass %u ns\n",
           r.load_permille, want * 1000, r.idle_pass_ns);
    CHECK(r.idle_pass_ns > 44900);
    CHECK(r.load_permille < 1000);
    CHECK(r.load_permille < want * 1000);
    CHECK(r.load_permille > 0);

    /* Idle passes longer than the top bin (150 us) on core 0's bins: the
     * fallback again. */
    start(&s_c, CPU_LOAD_SHIFT_CORE0);
    want = window(&s_c, &r, 39900, 0, 0, 80000, 13, CLK_HZ);
    printf("core 0, 150 us idle pass: load %u permille (true %.1f), idle pass %u ns\n", r.load_permille,
           want * 1000, r.idle_pass_ns);
    CHECK(fabs(r.load_permille - want * 1000) < 5);

    /* Every idle pass 2 ms long: cycles unknown (SysTick may have wrapped),
     * nothing to charge, all busy. */
    start(&s_c, CPU_LOAD_SHIFT_CORE0);
    window(&s_c, &r, 532000, 0, 0, 0, 0, CLK_HZ);
    CHECK(r.load_permille == 1000);
    CHECK(r.idle_pass_ns == 0);

    if (s_fail) {
        printf("test_cpu_load: %d failure(s)\n", s_fail);
        return 1;
    }
    printf("test_cpu_load: all passed\n");
    return 0;
}
