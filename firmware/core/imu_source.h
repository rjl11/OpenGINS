/* The IMU core 1 runs on: the roof TM210, or the front unit's TM171 as its
 * backup (plans/front-camera-unit.md, "Backup IMU for the roof TM210").
 * The TM210 lost for APP_FRONT_IMU_BACKUP_AFTER_MS with the TM171 live and
 * the backup on (never in the first APP_FRONT_IMU_BOOT_WAIT_US after boot):
 * the TM171. Back to the TM210 once it has run for
 * APP_FRONT_IMU_BACKUP_BACK_MS, or at once if the TM171 is gone or the
 * backup switched off. Host test firmware/tools/test_imu_source.c. */
#ifndef IMU_SOURCE_H
#define IMU_SOURCE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { IMU_SRC_ROOF = 0, IMU_SRC_FRONT } imu_src_t;

/* Zero it to start on the roof TM210. */
typedef struct {
    imu_src_t src;
    uint64_t  roof_live_since, roof_lost_since; /* 0 = not now */
    uint32_t  switches;
} imu_source_t;

/* One step with the IMUs' state at now [us since boot]; true when src
 * changed (the caller rebuilds the filter parameters). */
bool imu_source_step(imu_source_t *s, uint64_t now, bool roof_live, bool front_live, bool backup_on);

#endif
