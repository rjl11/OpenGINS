/*
 * Does the magnetometer set in use still fit? (plans/imu-auto-calibration.md,
 * Phase 6.) The unit may be moved to another vehicle or platform with no
 * setting changed; its hard and soft iron then belong to the old one.
 *
 * Each magnetometer group, corrected with the set in use (v = M (raw - b)),
 * is judged against the WMM field: its strength, and with a down direction
 * its dip. Each epoch with a heading from GNSS compares the horizontal part
 * of v with the WMM vector in the body frame. Good and bad time is summed
 * per direction bin and for the heading, decaying with a time constant, and
 * mchk_verdict() says whether the set no longer fits, fits, or neither yet.
 *
 * Plain C with no Pico SDK headers, so it can be built and tested on a host.
 */
#ifndef IMU_CALIB_MAGCHK_H
#define IMU_CALIB_MAGCHK_H

#include <stdbool.h>

#define MCHK_DIRS 54 /* the magnetometer bins of imu_calib.c */

typedef struct {
    float norm_tol;      /* | |v| - F | / F above which a group is bad      */
    float dip_tol_rad;   /* dip difference above which a group is bad      */
    float hdg_tol_rad;   /* heading difference above which an epoch is bad */
    float dir_min_s;     /* time in a bin for it to count as a direction   */
    int   min_dirs;      /* directions for the turning rule                */
    float multi_min_s;   /* time in all for the turning rule               */
    float single_min_s;  /* time in all for the rule in any directions     */
    float hdg_min_s;     /* heading time for the heading rule              */
    float ratio;         /* the winning side must outweigh the other this much */
    float tau_s;         /* decay time constant                            */
} mchk_cfg_t;

typedef struct {
    float bad_s[MCHK_DIRS], good_s[MCHK_DIRS];
    float hdg_bad_s, hdg_good_s;
} mchk_t;

typedef enum {
    MCHK_UNDECIDED = 0,
    MCHK_FITS,
    MCHK_NO_FIT,
} mchk_verdict_t;

typedef struct {
    int   bad_dirs, good_dirs;  /* bins over dir_min_s with that side winning */
    float bad_s, good_s;        /* summed over the bins                       */
    float hdg_bad_s, hdg_good_s;
    const char *rule;           /* which rule decided, NULL if undecided      */
} mchk_summary_t;

void mchk_reset(mchk_t *c);

/* Judges one group corrected with m (row-major) and b against the field F
 * and inclination incl_rad (positive down). down: body-frame unit vector or
 * NULL. Returns true if bad. norm_err (relative) and dip_err_rad (NAN
 * without down) may be NULL. */
bool mchk_judge(const mchk_cfg_t *cfg, const float m[9], const float b[3], const float raw[3],
                const float *down, float field_ut, float incl_rad, float *norm_err, float *dip_err_rad);

/* Angle [rad, 0..pi] between the horizontal parts of the corrected field
 * and ref (the true field in the body frame), horizontal being the plane
 * normal to down (body frame). NAN if either is near vertical. */
float mchk_heading_err(const float m[9], const float b[3], const float raw[3], const float ref[3],
                       const float down[3]);

void mchk_add(mchk_t *c, int dir, bool bad, float dt_s);
void mchk_add_heading(mchk_t *c, bool bad, float dt_s);

/* Lets the sums decay over dt_s. */
void mchk_decay(mchk_t *c, const mchk_cfg_t *cfg, float dt_s);

mchk_verdict_t mchk_verdict(const mchk_t *c, const mchk_cfg_t *cfg, mchk_summary_t *sum);

#endif /* IMU_CALIB_MAGCHK_H */
