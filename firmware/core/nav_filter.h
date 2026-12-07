/*
 * The filter logic around INSLIB's nav_suite (plans/inslib-nav-suite.md):
 * one epoch per IMU sample with the queued GNSS, barometer and speed
 * samples attached, the survey-pole aiding, the restart and live-apply
 * rules for new settings, the epochs without IMU that let INSLIB see a
 * loss, and the published output.
 *
 * The platform owns the queues, the lock and the loop that calls these:
 * core 1 on the Pico (app/nav_core1.c), a software interrupt on the Teensy.
 * All calls from that one context. Not reentrant, one filter.
 */
#ifndef NAV_FILTER_H
#define NAV_FILTER_H

#include <stdbool.h>
#include <stdint.h>

#include "nav_types.h"

/* The platform's queues to the filter, and the pole-episode sink. Each pop
 * returns false when its queue is empty. */
typedef struct {
    bool (*pop_gnss)(nav_gnss_t *g);
    bool (*pop_baro)(nav_baro_t *b);
    bool (*pop_speed)(nav_speed_t *s);
    void (*pole_episode)(const pole_episode_t *ep);
} nav_filter_io_t;

/* Starts the filter with the antenna mode and settings. io is kept. */
void nav_filter_start(nav_antenna_t mode, const nav_params_t *p, uint64_t now, const nav_filter_io_t *io);

/* New antenna mode or settings. Restarts the filter if the mode or any
 * setting but max_deadreckoning_s, gnss_pos_decim and the pole aiding
 * changed; those alone are applied to the running filter. */
void nav_filter_set(nav_antenna_t mode, const nav_params_t *p, uint64_t now);

/* One IMU sample: one nav_suite_update() with the queued samples. */
void nav_filter_imu(const nav_imu_t *imu);

/* Call when no IMU sample is waiting: once the IMU has been silent for 50 ms
 * it runs an epoch without one every 50 ms, so INSLIB notices the loss.
 * True when it ran an epoch. */
bool nav_filter_idle(uint64_t now);

/* The output as of now (o->load is the platform's), and restarts the
 * update-time figures for the next interval. */
void nav_filter_output(uint64_t now, nav_output_t *o);

#endif /* NAV_FILTER_H */
