/*
 * Host test of firmware/core/imu_calib_magchk.c (plans/imu-auto-calibration.md,
 * Phase 6). Build and run on any host with a C compiler:
 *
 *   gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_imu_calib_magchk.c \
 *       firmware/core/imu_calib_magchk.c -lm -o test_imu_calib_magchk && ./test_imu_calib_magchk
 *
 * Exit code 0 = all checks passed.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "imu_calib_magchk.h"

static int s_fail;

#define CHECK(cond, ...)                                    \
    do {                                                    \
        if (!(cond)) {                                      \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);     \
            printf(__VA_ARGS__);                            \
            printf("\n");                                   \
            s_fail++;                                       \
        }                                                   \
    } while (0)

#define D2R ((float)M_PI / 180.0f)

static unsigned long long s_seed = 11;
static double urand(void)
{
    s_seed = s_seed * 6364136223846793005ull + 1442695040888963407ull;
    return ((double)(s_seed >> 11) + 0.5) / 9007199254740992.0;
}
static float grand(void) { return (float)(sqrt(-2.0 * log(urand())) * cos(2.0 * M_PI * urand())); }

/* The defaults of app_config.h (APP_CALIB_MAG_CHK_*). */
static const mchk_cfg_t k_cfg = {
    .norm_tol = 0.15f, .dip_tol_rad = 6.0f * D2R, .hdg_tol_rad = 10.0f * D2R, .dir_min_s = 10.0f,
    .min_dirs = 3, .multi_min_s = 60.0f, .single_min_s = 900.0f, .hdg_min_s = 30.0f, .ratio = 4.0f,
    .tau_s = 1800.0f,
};

static const float k_f = 51.4f;
static const float k_incl = 72.5f * D2R;
static const float k_ident[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
static const float k_b_use[3] = { -1.2f, -15.1f, -47.1f }; /* the set in use */

/* Body frame from roll, pitch, yaw (ZYX): the NED field and down in it. */
static void body_field(float r, float p, float y, const float hard[3], float raw[3], float down[3],
                       float ref[3])
{
    const float bn[3] = { k_f * cosf(k_incl), 0.0f, k_f * sinf(k_incl) };
    const float cr = cosf(r), sr = sinf(r), cp = cosf(p), sp = sinf(p), cy = cosf(y), sy = sinf(y);
    const float cnb[3][3] = {
        { cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy },
        { cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy },
        { -sp, sr * cp, cr * cp },
    };
    for (int j = 0; j < 3; j++) {
        ref[j] = cnb[0][j] * bn[0] + cnb[1][j] * bn[1] + cnb[2][j] * bn[2];
        down[j] = cnb[2][j];
        raw[j] = ref[j] + hard[j] + 0.3f * grand();
    }
}

/* Bin by direction as imu_calib.c's mag_bin(). */
static int dir_bin(const float m[3])
{
    int ax = 0;
    for (int i = 1; i < 3; i++) {
        if (fabsf(m[i]) > fabsf(m[ax])) ax = i;
    }
    const float big = fabsf(m[ax]);
    const int face = 2 * ax + (m[ax] < 0.0f ? 1 : 0);
    int cell = 0;
    for (int k = 0; k < 2; k++) {
        float a = m[(ax + 1 + k) % 3] / big;
        int q = (int)((a + 1.0f) * 1.5f);
        cell = cell * 3 + (q < 0 ? 0 : q > 2 ? 2 : q);
    }
    return face * 9 + cell;
}

/* secs of groups (45 ms each) with the attitude from att(t), the field
 * from hard; decays once a second. Returns the verdict at the end, or the
 * first time it is `stop`. */
typedef void (*att_fn)(float t, float *r, float *p, float *y);
static mchk_verdict_t run(mchk_t *c, float secs, att_fn att, const float hard[3], mchk_verdict_t stop,
                          float *t_stop, mchk_summary_t *sum)
{
    const float dt = 0.045f;
    float next_decay = 1.0f;
    mchk_verdict_t v = MCHK_UNDECIDED;
    for (float t = 0.0f; t < secs; t += dt) {
        float r, p, y, raw[3], down[3], ref[3];
        att(t, &r, &p, &y);
        body_field(r, p, y, hard, raw, down, ref);
        bool bad = mchk_judge(&k_cfg, k_ident, k_b_use, raw, down, k_f, k_incl, NULL, NULL);
        mchk_add(c, dir_bin(raw), bad, dt);
        if (t >= next_decay) {
            next_decay += 1.0f;
            mchk_decay(c, &k_cfg, 1.0f);
            v = mchk_verdict(c, &k_cfg, sum);
            if (v == stop && stop != MCHK_UNDECIDED) {
                if (t_stop) *t_stop = t;
                return v;
            }
        }
    }
    if (t_stop) *t_stop = secs;
    return mchk_verdict(c, &k_cfg, sum);
}

/* A pole turned by hand: every attitude, slowly. */
static void att_tumble(float t, float *r, float *p, float *y)
{
    *r = 1.3f * sinf(0.11f * t);
    *p = 1.2f * sinf(0.07f * t + 1.0f);
    *y = 0.23f * t;
}
/* A tractor driving circles on level ground. */
static void att_circles(float t, float *r, float *p, float *y)
{
    *r = 0.03f * sinf(0.5f * t);
    *p = 0.02f;
    *y = 0.15f * t;
}
/* Standing still. */
static void att_still(float t, float *r, float *p, float *y)
{
    (void)t;
    *r = -0.09f;
    *p = 0.08f;
    *y = -0.58f;
}

static void test_judge(void)
{
    float raw[3], down[3], ref[3], ne, de;
    body_field(0.1f, -0.2f, 1.0f, k_b_use, raw, down, ref);
    bool bad = mchk_judge(&k_cfg, k_ident, k_b_use, raw, down, k_f, k_incl, &ne, &de);
    CHECK(!bad && fabsf(ne) < 0.02f && fabsf(de) < 1.0f * D2R, "right set judged bad (norm %.3f dip %.2f)",
          (double)ne, (double)(de / D2R));

    /* The flow bench, 2026-12-06: |B| 27 uT read against 51.4 uT. */
    const float half[9] = { 0.53f, 0, 0, 0, 0.53f, 0, 0, 0, 0.53f };
    bad = mchk_judge(&k_cfg, half, k_b_use, raw, down, k_f, k_incl, &ne, NULL);
    CHECK(bad && ne < -0.4f, "half the field not judged bad (%.3f)", (double)ne);

    /* Right strength, dip off by 10 deg: down tilted towards the field's
     * horizontal part. */
    const float t = 10.0f * D2R;
    const float dr = ref[0] * down[0] + ref[1] * down[1] + ref[2] * down[2];
    float h[3] = { ref[0] - dr * down[0], ref[1] - dr * down[1], ref[2] - dr * down[2] };
    const float hn = sqrtf(h[0] * h[0] + h[1] * h[1] + h[2] * h[2]);
    const float td[3] = { down[0] * cosf(t) + h[0] / hn * sinf(t), down[1] * cosf(t) + h[1] / hn * sinf(t),
                          down[2] * cosf(t) + h[2] / hn * sinf(t) };
    bad = mchk_judge(&k_cfg, k_ident, k_b_use, raw, td, k_f, k_incl, &ne, &de);
    CHECK(bad && fabsf(de) > 6.0f * D2R, "dip off not judged bad (%.2f deg)", (double)(de / D2R));

    /* No down: the dip isn't judged. */
    bad = mchk_judge(&k_cfg, k_ident, k_b_use, raw, NULL, k_f, k_incl, &ne, &de);
    CHECK(!bad && isnan(de), "no down: dip judged");
}

static void test_heading(void)
{
    float raw[3], down[3], ref[3];
    body_field(0.05f, 0.02f, 0.7f, k_b_use, raw, down, ref);
    float e = mchk_heading_err(k_ident, k_b_use, raw, ref, down);
    CHECK(e < 2.0f * D2R, "right set: heading off %.2f deg", (double)(e / D2R));

    /* A set with a 15 deg yaw rotation (a new mounting): strength and dip
     * pass, the heading doesn't. Rotation about body z, unit nearly level. */
    const float a = 15.0f * D2R;
    const float rz[9] = { cosf(a), -sinf(a), 0, sinf(a), cosf(a), 0, 0, 0, 1 };
    float ne, de;
    bool bad = mchk_judge(&k_cfg, rz, k_b_use, raw, down, k_f, k_incl, &ne, &de);
    e = mchk_heading_err(rz, k_b_use, raw, ref, down);
    CHECK(!bad, "yaw-rotated set judged bad by strength / dip (%.3f, %.2f deg)", (double)ne,
          (double)(de / D2R));
    CHECK(fabsf(e - a) < 2.0f * D2R, "heading error %.2f deg, expected 15", (double)(e / D2R));

    mchk_t c;
    mchk_reset(&c);
    mchk_summary_t s;
    int k;
    for (k = 1; k <= 60; k++) {
        mchk_add_heading(&c, e > k_cfg.hdg_tol_rad, 1.0f);
        mchk_decay(&c, &k_cfg, 1.0f);
        if (mchk_verdict(&c, &k_cfg, &s) == MCHK_NO_FIT) break;
    }
    CHECK(k >= 30 && k <= 32 && s.rule && strcmp(s.rule, "heading") == 0,
          "heading rule after %d epochs (%s)", k, s.rule ? s.rule : "none");
}

static void test_turning(void)
{
    mchk_t c;
    mchk_summary_t s;
    float t;

    /* The set fits: a pole turned for 3 min says so, never the opposite. */
    mchk_reset(&c);
    mchk_verdict_t v = run(&c, 180.0f, att_tumble, k_b_use, MCHK_NO_FIT, &t, &s);
    CHECK(v == MCHK_FITS, "right set, tumbling: verdict %d (good %.0f s in %d dirs)", v, (double)s.good_s,
          s.good_dirs);

    /* Moved to another vehicle: 40 uT more hard iron. */
    const float moved[3] = { k_b_use[0] + 30.0f, k_b_use[1] - 20.0f, k_b_use[2] + 15.0f };
    mchk_reset(&c);
    v = run(&c, 600.0f, att_tumble, moved, MCHK_NO_FIT, &t, &s);
    CHECK(v == MCHK_NO_FIT && t < 150.0f && s.rule && strcmp(s.rule, "directions") == 0,
          "moved, tumbling: verdict %d after %.0f s (%s, bad %.0f s in %d dirs)", v, (double)t,
          s.rule ? s.rule : "none", (double)s.bad_s, s.bad_dirs);

    /* A tractor on its new vehicle, driving circles. */
    mchk_reset(&c);
    v = run(&c, 600.0f, att_circles, moved, MCHK_NO_FIT, &t, &s);
    CHECK(v == MCHK_NO_FIT && t < 200.0f, "moved, circles: verdict %d after %.0f s (%d dirs)", v, (double)t,
          s.bad_dirs);

    /* And back: once judged, the right set wins again in the same way. */
    v = run(&c, 1200.0f, att_circles, k_b_use, MCHK_FITS, &t, &s);
    CHECK(v == MCHK_FITS, "back on the old vehicle: verdict %d after %.0f s", v, (double)t);
}

static void test_still(void)
{
    mchk_t c;
    mchk_summary_t s;
    float t;
    const float moved[3] = { k_b_use[0] + 30.0f, k_b_use[1] - 20.0f, k_b_use[2] + 15.0f };

    /* Standing still, one direction: no verdict for 10 min, then one
     * through the time rule (decay included) within 30 min. */
    mchk_reset(&c);
    mchk_verdict_t v = run(&c, 600.0f, att_still, moved, MCHK_NO_FIT, &t, &s);
    CHECK(v == MCHK_UNDECIDED, "still 10 min: verdict %d (%s)", v, s.rule ? s.rule : "none");
    v = run(&c, 1200.0f, att_still, moved, MCHK_NO_FIT, &t, &s);
    CHECK(v == MCHK_NO_FIT && s.rule && strcmp(s.rule, "time") == 0, "still 30 min: verdict %d (%s)", v,
          s.rule ? s.rule : "none");

    /* Steel nearby for 20 s in the middle of good turning: no alarm. */
    mchk_reset(&c);
    run(&c, 120.0f, att_tumble, k_b_use, MCHK_UNDECIDED, NULL, NULL);
    v = run(&c, 20.0f, att_tumble, moved, MCHK_NO_FIT, &t, &s);
    CHECK(v != MCHK_NO_FIT, "20 s of steel raised the alarm");
    v = run(&c, 60.0f, att_tumble, k_b_use, MCHK_NO_FIT, &t, &s);
    CHECK(v == MCHK_FITS, "after the steel: verdict %d", v);
}

int main(void)
{
    test_judge();
    test_heading();
    test_turning();
    test_still();
    if (s_fail) {
        printf("%d check(s) FAILED\n", s_fail);
        return 1;
    }
    printf("all magnetometer check tests passed\n");
    return 0;
}
