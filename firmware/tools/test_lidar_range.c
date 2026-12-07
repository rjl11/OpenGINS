/* Host test for firmware/core/lidar_range.c (the rodless pole's range).
 * Build and run from the repo root:
 *   gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_lidar_range.c firmware/core/lidar_range.c -lm -o temp/test_lidar_range && temp/test_lidar_range
 */
#include <math.h>
#include <stdio.h>

#include "lidar_range.h"

static int s_fail;

static void check(int ok, const char *what)
{
    printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) s_fail = 1;
}

static int near(float a, float b, float tol) { return fabsf(a - b) <= tol; }

#define WINDOW_US 100000u
#define MAX_AGE_US 200000u

int main(void)
{
    lidar_range_t r;
    lidar_range_out_t o;

    /* Nothing yet. */
    lidar_range_init(&r, WINDOW_US, MAX_AGE_US);
    check(!lidar_range_get(&r, 1000000, &o) && o.n == 0, "empty: not valid");

    /* 100 Hz at 1.50 m with one 3 m outlier: the median ignores it. */
    uint64_t t = 1000000;
    for (int i = 0; i < 10; i++, t += 10000) lidar_range_push(&r, t, i == 4 ? 3.0f : 1.50f, true);
    uint64_t now = t - 10000 + 2000;
    check(lidar_range_get(&r, now, &o), "steady 1.5 m: valid");
    check(near(o.range_m, 1.50f, 1e-6f), "median ignores the outlier");
    check(o.n == 10 && o.n_ok == 10, "window holds the last 100 ms");
    check(o.age_us == 2000, "age of the newest good reading");
    check(o.sd_m > 0.06f, "sd from the scatter when it beats the spec (outlier)");

    /* Even count: the mean of the middle two. */
    lidar_range_init(&r, WINDOW_US, MAX_AGE_US);
    lidar_range_push(&r, 1000000, 1.0f, true);
    lidar_range_push(&r, 1010000, 1.2f, true);
    lidar_range_get(&r, 1010000, &o);
    check(near(o.range_m, 1.1f, 1e-6f), "even count: middle two averaged");
    check(near(o.sd_m, 0.1414f, 1e-3f), "scatter of 1.0 and 1.2");

    /* Spec floor: identical readings still get the datasheet's 6 cm, 1 % at 8 m. */
    lidar_range_init(&r, WINDOW_US, MAX_AGE_US);
    for (int i = 0; i < 10; i++) lidar_range_push(&r, 1000000 + i * 10000, 1.0f, true);
    lidar_range_get(&r, 1090000, &o);
    check(near(o.sd_m, 0.06f, 1e-6f), "sd floor 6 cm");
    check(near(lidar_range_spec_sd(8.0f), 0.08f, 1e-6f), "spec 1 % beyond 6 m");

    /* Stale: the newest good reading older than 200 ms (the window then
     * holds nothing either). */
    check(!lidar_range_get(&r, 1090000 + 250000, &o), "stale: not valid");

    /* Mostly weak returns: fewer than half the window good. */
    lidar_range_init(&r, WINDOW_US, MAX_AGE_US);
    for (int i = 0; i < 10; i++) lidar_range_push(&r, 1000000 + i * 10000, i < 4 ? 1.3f : 0.0f, i < 4);
    check(!lidar_range_get(&r, 1095000, &o) && o.n_ok == 4 && o.n == 10, "4 of 10 good: not valid");
    /* Half good is enough. */
    lidar_range_init(&r, WINDOW_US, MAX_AGE_US);
    for (int i = 0; i < 10; i++) lidar_range_push(&r, 1000000 + i * 10000, 1.3f, (i & 1) != 0);
    check(lidar_range_get(&r, 1095000, &o) && near(o.range_m, 1.3f, 1e-6f), "5 of 10 good: valid");

    /* Bad readings older than the window drop out: recovery after a gap. */
    lidar_range_init(&r, WINDOW_US, MAX_AGE_US);
    for (int i = 0; i < 20; i++) lidar_range_push(&r, 1000000 + i * 10000, 0.0f, false);
    check(!lidar_range_get(&r, 1195000, &o), "all weak: not valid");
    for (int i = 20; i < 31; i++) lidar_range_push(&r, 1000000 + i * 10000, 2.0f, true);
    check(lidar_range_get(&r, 1300000, &o) && near(o.range_m, 2.0f, 1e-6f), "recovers once the window is good");

    /* A non-finite range never counts as good. */
    lidar_range_init(&r, WINDOW_US, MAX_AGE_US);
    lidar_range_push(&r, 1000000, NAN, true);
    check(!lidar_range_get(&r, 1000000, &o) && o.n_ok == 0, "NaN is not a good reading");

    /* Ring wrap: more pushes than LIDAR_RANGE_N keep working. */
    lidar_range_init(&r, WINDOW_US, MAX_AGE_US);
    for (int i = 0; i < 3 * LIDAR_RANGE_N; i++) lidar_range_push(&r, 1000000 + i * 10000, 0.8f, true);
    check(lidar_range_get(&r, 1000000 + (3 * LIDAR_RANGE_N - 1) * 10000, &o) && o.n == 11,
          "ring wrap: window still 100 ms (11 readings, both ends)");

    /* The antenna height: offset plus range. */
    check(near(lidar_rodless_height(1.42f, 0.08f), 1.50f, 1e-6f), "height = offset + range");

    printf(s_fail ? "FAILED\n" : "all passed\n");
    return s_fail;
}
