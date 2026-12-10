/* The receiver's and the roof IMU's data on their way to the filter on core
 * 1 (moved from main.c): the GNSS epoch with its sigma floors, the dual
 * antenna heading through the baseline length gate, and the IMU sample
 * with the learned gyro correction. Core 0 only; not thread safe. Host
 * test firmware/tools/test_ins_glue.c. */
#ifndef INS_GLUE_H
#define INS_GLUE_H

#include <stdbool.h>
#include <stdint.h>

#include "nav_types.h"
#include "settings.h"
#include "imu_types.h"
#include "um980_bin.h"

/* Position sigma floors for the fix type (APP_GNSS_FLOOR_*); RTK fixed gets
 * 0, leaving only INSLIB's own floor. */
void glue_sd_floor(uint32_t pos_type, float *hor_m, float *ver_m);

/* The fix type's name for the status: "rtk-fixed", "single", ... */
const char *glue_fix_name(uint32_t pos_type);

/* The median of n <= GLUE_BASELINE_HIST values (the upper middle of an even
 * count). */
#define GLUE_BASELINE_HIST 31
float glue_median(const float *v, unsigned n);

/* A receiver epoch to the filter (nav_push_gnss()), and its course and
 * position to imu_calib. */
void glue_gnss(const um980_nav_t *n);

/* A fixed dual-antenna heading to the filter as the body yaw, when its
 * baseline length agrees with the running median within
 * s->baseline_gate_m; s->baseline_yaw_deg is the baseline's direction. */
void glue_heading(const um980_heading_t *h, const settings_t *s);

/* The heading gate's figures for the status: the baseline median [m], the
 * headings used and those gated out. */
typedef struct {
    float    median_m;
    uint32_t used, gated;
} glue_heading_stats_t;
void glue_heading_stats(glue_heading_stats_t *out);

/* A TM210 sample as the filter's input, the gyro corrected by imu_calib.
 * imu_calib_push() takes the raw sample before this. */
void glue_imu_to_nav(const imu_sample_t *is, const imu_info_t *st, nav_imu_t *out);

#endif
