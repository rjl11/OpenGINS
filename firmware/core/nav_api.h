/*
 * The filter's interface for the rest of the firmware: push samples, set
 * the settings, read the published output. Each platform implements it
 * (the Pico in nav_core1.c, which adds nav_start() in nav_core1.h).
 *
 * All functions here are called from core 0 (the Pico) or loop() (the
 * Teensy).
 */
#ifndef NAV_API_H
#define NAV_API_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "nav_types.h"

/* New filter settings: core 1 picks them up before its next sample and
 * re-initialises the filter (re-align, then navigate). Output pauses until
 * then; n_reinit counts it. A change to max_deadreckoning_s,
 * gnss_pos_decim or the pole aiding (pole_aid, tip_leverarm_m: the antenna
 * height) alone is applied to the running filter instead. */
void nav_set_params(const nav_params_t *params);

/* Each returns false if the queue was full and the sample was dropped. */
bool nav_push_imu(const nav_imu_t *s);
bool nav_push_gnss(const nav_gnss_t *s);
bool nav_push_baro(const nav_baro_t *s);
bool nav_push_speed(const nav_speed_t *s);

/* The effective antenna mode, once the receiver is identified. Core 1
 * re-initialises the filter only if it differs from the mode it runs with
 * (dual set, but a UM980 fitted). */
void nav_set_antenna_mode(nav_antenna_t mode);

void nav_get_output(nav_output_t *out);

/* How often core 1 publishes, NAV_PUBLISH_PERIOD_US (10 Hz) by default.
 * Core 0 shortens it only while an output runs faster than 10 Hz (the NMEA
 * stream on USB / Ethernet, settings_t.nmea_rate_hz); it stays a divisor
 * of 100 ms, so the 10 Hz outputs take every n-th publish. Takes effect at
 * the next publish. */
#define NAV_PUBLISH_PERIOD_US 100000u
#define NAV_PUBLISH_MIN_US    20000u /* 50 Hz */
void nav_set_publish_period(uint32_t period_us);

/* Counts core 1's publishes (10 per second by default). A poller compares it with the
 * value it saw last and calls nav_get_output() only when it changed: the
 * copy takes the output lock with interrupts off, which is too costly to
 * repeat on every main-loop pass. */
uint32_t nav_output_seq(void);

/* Core 0 only (the counters are written by the nav_push_*() calls). */
void nav_queue_drops(nav_drops_t *out);

/* Startup counts: samples queue up (and get dropped or arrive late) while
 * the filter has no IMU data yet, at boot while the TM210 is detected and
 * after a settings change. Core 1 clears its late counts NAV_SETTLE_US after
 * the first IMU sample of each filter run and sets nav_output_t.t_settled_us;
 * core 0 then calls nav_queue_drops_settle() to clear the drop counts. */
#define NAV_SETTLE_US 1000000u
void nav_queue_drops_settle(void);

/* Next survey-pole episode record for the pole-axis fit (pole_mount.h). */
bool nav_pop_pole_episode(pole_episode_t *out);

/* Next INSLIB log message, if any. Print it from core 0. */
bool nav_pop_log(char *buf, size_t len);

const char *nav_mode_name(int mode);

#endif /* NAV_API_H */
