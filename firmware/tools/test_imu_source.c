/* Host test of the roof / front IMU switch (core/imu_source.c). Exits 0
 * when all checks pass. */
#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "imu_source.h"

static int s_fail;

#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

#define B ((uint64_t)APP_FRONT_IMU_BACKUP_AFTER_MS * 1000u)
#define K ((uint64_t)APP_FRONT_IMU_BACKUP_BACK_MS * 1000u)
#define W ((uint64_t)APP_FRONT_IMU_BOOT_WAIT_US)

int main(void)
{
    imu_source_t s;
    memset(&s, 0, sizeof s);

    /* Roof live from 1 s, lost at 3 s, front live: no switch before the
     * boot wait, then after B of loss. */
    uint64_t t = 1000000u;
    CHECK(!imu_source_step(&s, t, true, true, true));
    const uint64_t lost = 3000000u;
    const uint64_t at = (W > lost + B ? W : lost + B);
    for (t = lost; t <= at; t += 10000u) {
        CHECK(!imu_source_step(&s, t, false, true, true) && s.src == IMU_SRC_ROOF);
    }
    CHECK(imu_source_step(&s, t, false, true, true) && s.src == IMU_SRC_FRONT);
    CHECK(s.switches == 1);

    /* Roof back: FRONT until K of roof live, then ROOF. */
    const uint64_t back = t + 1000000u;
    for (t = back; t < back + K; t += 10000u) {
        CHECK(!imu_source_step(&s, t, true, true, true) && s.src == IMU_SRC_FRONT);
    }
    CHECK(imu_source_step(&s, back + K, true, true, true) && s.src == IMU_SRC_ROOF);
    CHECK(s.switches == 2);

    /* On FRONT again, then the backup switched off with the roof live:
     * ROOF at the next step. */
    t = back + K + 1000000u;
    imu_source_step(&s, t, false, true, true);
    t += B + 10000u;
    CHECK(imu_source_step(&s, t, false, true, true) && s.src == IMU_SRC_FRONT);
    t += 10000u;
    CHECK(imu_source_step(&s, t, true, true, false) && s.src == IMU_SRC_ROOF);
    CHECK(s.switches == 4);

    if (s_fail == 0) printf("ok: imu_source\n");
    return s_fail != 0;
}
