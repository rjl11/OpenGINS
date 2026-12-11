#include "cpu_load.h"
#include "fault_guard.h"
#include "nav_core1.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "hardware/clocks.h"
#include "pico/critical_section.h"
#include "pico/flash.h"
#include "pico/multicore.h"
#include "pico/time.h"
#include "pico/util/queue.h"

#include "log.h"
#include "nav_suite.h"

#include "app_config.h"
#include "nav_filter.h"

#define IMU_QUEUE_LEN       128 /* 160 ms at 800 Hz */
#define GNSS_QUEUE_LEN      8
#define BARO_QUEUE_LEN      32
#define SPEED_QUEUE_LEN     16
#define LOG_QUEUE_LEN       8
#define POLE_QUEUE_LEN      4   /* pole_episode_t, one per planted episode */
#define LOG_MSG_LEN         200 /* the longest INSLIB line, its 3D gate breakdown, is about 170 */
#define STACK_FILL          0xA5A5A5A5u

static queue_t s_imu_q, s_gnss_q, s_baro_q, s_speed_q, s_log_q, s_pole_q;
static critical_section_t s_out_lock;
static nav_output_t s_out;                 /* guarded by s_out_lock */
static volatile uint32_t s_out_seq;        /* bumped by core 1 after each publish */
static volatile nav_antenna_t s_mode;
static nav_drops_t s_drops;                /* core 0 only */
static nav_params_t s_params_new;          /* guarded by s_out_lock */
static volatile uint32_t s_params_seq;     /* bumped by core 0 on a change */
static volatile uint32_t s_publish_us = NAV_PUBLISH_PERIOD_US; /* set by core 0 */

/* AAPCS wants the stack pointer on an 8-byte boundary. */
static uint32_t s_stack[APP_CORE1_STACK_BYTES / sizeof(uint32_t)] __attribute__((aligned(8)));

/* Core 1 only. */
static cpu_load_t s_load;
static uint32_t s_clk_hz;                  /* set by core 0 before the launch */

/* ---- Core 1 ------------------------------------------------------------ */

/* INSLIB's messages are formatted here and printed by core 0, so core 1
 * never waits for USB. */
static void log_sink(int level, const char *file, int line, const char *fmt, va_list args)
{
    static const char *const k_level[] = { "", "FATAL", "ERROR", "WARN", "INFO" };
    char msg[LOG_MSG_LEN];
    /* File name only: the build's absolute path would fill the message. */
    for (const char *p = file; *p != '\0'; p++) {
        if (*p == '/' || *p == '\\') {
            file = p + 1;
        }
    }
    int n = snprintf(msg, sizeof msg, "%s %s:%d: ", k_level[(level >= 1 && level <= 4) ? level : 0],
                     file, line);
    if (n > 0 && (size_t)n < sizeof msg) {
        vsnprintf(msg + n, sizeof msg - (size_t)n, fmt, args);
    }
    queue_try_add(&s_log_q, msg);
}

static nav_output_t s_work;
static cpu_load_result_t s_load_res;

/* The filter's io (nav_filter.h): the queues from core 0, and the pole
 * episodes back to it. */
static bool pop_gnss(nav_gnss_t *g) { return queue_try_remove(&s_gnss_q, g); }
static bool pop_baro(nav_baro_t *b) { return queue_try_remove(&s_baro_q, b); }
static bool pop_speed(nav_speed_t *s) { return queue_try_remove(&s_speed_q, s); }
static void pole_episode(const pole_episode_t *ep) { queue_try_add(&s_pole_q, ep); }

static void publish(uint64_t now)
{
    nav_filter_output(now, &s_work);
    if (now - s_load.win_start_us >= 1000000u) {
        cpu_load_take(&s_load, now, &s_load_res);
    }
    s_work.load = s_load_res;

    critical_section_enter_blocking(&s_out_lock);
    s_out = s_work;
    critical_section_exit(&s_out_lock);
    s_out_seq++; /* after the copy, so a reader that sees it gets the new output */
}

static void core1_main(void)
{
    static const nav_filter_io_t k_io = { pop_gnss, pop_baro, pop_speed, pole_episode };
    nav_imu_t imu;
    nav_params_t p;

    fault_guard_set_limit(s_stack); /* overflow faults and reboots (fault_guard.h) */
    log_set_sink(log_sink);
    /* Lets core 0 pause this core while it writes the settings to flash. */
    flash_safe_execute_core_init();

    /* The antenna mode is a setting known at boot, so the filter starts at
     * once. It restarts if the receiver can't do that mode, or when the
     * settings change. */
    uint32_t params_seq = s_params_seq;
    critical_section_enter_blocking(&s_out_lock);
    p = s_params_new;
    critical_section_exit(&s_out_lock);
    nav_antenna_t mode = s_mode;
    nav_filter_start(mode, &p, time_us_64(), &k_io);
    uint64_t next_publish = time_us_64() + s_publish_us;
    cpu_load_init(&s_load, s_clk_hz, CPU_LOAD_SHIFT_CORE1);
    bool worked = false; /* this pass did work (cpu_load.h) */

    for (;;) {
        cpu_load_pass(&s_load, worked);
        worked = false;
        nav_antenna_t new_mode = s_mode;
        uint32_t new_seq = s_params_seq;
        if (new_mode != mode || new_seq != params_seq) {
            if (new_seq != params_seq) {
                params_seq = new_seq;
                critical_section_enter_blocking(&s_out_lock);
                p = s_params_new;
                critical_section_exit(&s_out_lock);
            }
            mode = new_mode;
            nav_filter_set(mode, &p, time_us_64());
            worked = true;
        }

        if (queue_try_remove(&s_imu_q, &imu)) {
            nav_filter_imu(&imu);
            worked = true;
        } else if (nav_filter_idle(time_us_64())) {
            worked = true;
        }

        uint64_t now = time_us_64();
        if (now >= next_publish) {
            publish(now);
            worked = true;
            uint32_t period = s_publish_us;
            next_publish += period;
            if (next_publish < now) {
                next_publish = now + period;
            }
        }
    }
}

/* ---- Core 0 ------------------------------------------------------------ */

void nav_set_params(const nav_params_t *params)
{
    critical_section_enter_blocking(&s_out_lock);
    s_params_new = *params;
    critical_section_exit(&s_out_lock);
    s_params_seq++;
}

void nav_start(nav_antenna_t mode, const nav_params_t *params)
{
    s_mode = mode;
    s_params_new = *params;
    queue_init(&s_imu_q, sizeof(nav_imu_t), IMU_QUEUE_LEN);
    queue_init(&s_gnss_q, sizeof(nav_gnss_t), GNSS_QUEUE_LEN);
    queue_init(&s_baro_q, sizeof(nav_baro_t), BARO_QUEUE_LEN);
    queue_init(&s_speed_q, sizeof(nav_speed_t), SPEED_QUEUE_LEN);
    queue_init(&s_log_q, LOG_MSG_LEN, LOG_QUEUE_LEN);
    queue_init(&s_pole_q, sizeof(pole_episode_t), POLE_QUEUE_LEN);
    critical_section_init(&s_out_lock);
    s_clk_hz = clock_get_hz(clk_sys);

    for (size_t i = 0; i < sizeof s_stack / sizeof s_stack[0]; i++) {
        s_stack[i] = STACK_FILL;
    }
    multicore_launch_core1_with_stack(core1_main, s_stack, sizeof s_stack);
}

static bool push(queue_t *q, const void *item, uint32_t *drops)
{
    if (queue_try_add(q, item)) {
        return true;
    }
    (*drops)++;
    return false;
}

/* A dropped sample's dt is added to the next one, so the filter integrates
 * over the whole interval and not only over the last sample period. */
bool nav_push_imu(const nav_imu_t *s)
{
    static float s_lost_dt_s; /* core 0 only */
    nav_imu_t n = *s;

    n.dt_s += s_lost_dt_s;
    if (push(&s_imu_q, &n, &s_drops.imu)) {
        s_lost_dt_s = 0.0f;
        return true;
    }
    s_lost_dt_s = n.dt_s;
    return false;
}

bool nav_push_gnss(const nav_gnss_t *s) { return push(&s_gnss_q, s, &s_drops.gnss); }
bool nav_push_baro(const nav_baro_t *s) { return push(&s_baro_q, s, &s_drops.baro); }
bool nav_push_speed(const nav_speed_t *s) { return push(&s_speed_q, s, &s_drops.speed); }

void nav_set_antenna_mode(nav_antenna_t mode) { s_mode = mode; }

void nav_set_publish_period(uint32_t period_us)
{
    if (period_us < NAV_PUBLISH_MIN_US) period_us = NAV_PUBLISH_MIN_US;
    if (period_us > NAV_PUBLISH_PERIOD_US) period_us = NAV_PUBLISH_PERIOD_US;
    s_publish_us = period_us;
}

uint32_t nav_output_seq(void)
{
    return s_out_seq;
}

void nav_get_output(nav_output_t *out)
{
    critical_section_enter_blocking(&s_out_lock);
    *out = s_out;
    critical_section_exit(&s_out_lock);
}

void nav_queue_drops(nav_drops_t *out) { *out = s_drops; }

void nav_queue_drops_settle(void)
{
    static uint64_t s_done_for;
    nav_output_t o;
    nav_get_output(&o);
    if (o.t_settled_us != 0 && o.t_settled_us != s_done_for) {
        memset(&s_drops, 0, sizeof s_drops);
        s_done_for = o.t_settled_us;
    }
}

bool nav_pop_pole_episode(pole_episode_t *out) { return queue_try_remove(&s_pole_q, out); }

bool nav_pop_log(char *buf, size_t len)
{
    char msg[LOG_MSG_LEN];
    if (!queue_try_remove(&s_log_q, msg)) {
        return false;
    }
    msg[LOG_MSG_LEN - 1] = '\0';
    snprintf(buf, len, "%s", msg);
    return true;
}

uint32_t nav_stack_used(void)
{
    /* The stack grows down from the end of the array. */
    size_t n = sizeof s_stack / sizeof s_stack[0];
    size_t untouched = 0;
    while (untouched < n && s_stack[untouched] == STACK_FILL) {
        untouched++;
    }
    return (uint32_t)((n - untouched) * sizeof(uint32_t));
}

uint32_t nav_stack_size(void) { return (uint32_t)sizeof s_stack; }

const char *nav_mode_name(int mode)
{
    switch (mode) {
    case NAV_SUITE_MODE_NONE:          return "NONE";
    case NAV_SUITE_MODE_ATTITUDE_ONLY: return "ATTITUDE_ONLY";
    case NAV_SUITE_MODE_COASTING:      return "COASTING";
    case NAV_SUITE_MODE_FULL:          return "FULL";
    default:                           return "?";
    }
}
