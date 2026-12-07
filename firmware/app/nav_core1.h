/*
 * The INSLIB nav_suite filter on core 1 (plans/inslib-nav-suite.md,
 * plans/rtos-decision.md).
 *
 * Core 0 pushes sensor samples into three queues. Core 1 runs a plain loop
 * with nothing that preempts it: one nav_suite_update() per IMU sample, with
 * any GNSS epoch and barometer sample that arrived attached to it. Every
 * 100 ms it publishes its outputs for core 0 to read.
 *
 * All functions here are called from core 0.
 */
#ifndef NAV_CORE1_H
#define NAV_CORE1_H

#include <stdint.h>

#include "nav_api.h"
#include "nav_types.h"

/* Creates the queues and starts core 1. The filter starts at once with the
 * antenna-mode setting, which sets automotive_mode. Core 1 also registers
 * for flash lockout, so settings_save() can pause it. */
void nav_start(nav_antenna_t mode, const nav_params_t *params);

/* Highest core 1 stack use so far [bytes], and the stack size. */
uint32_t nav_stack_used(void);
uint32_t nav_stack_size(void);

#endif /* NAV_CORE1_H */
