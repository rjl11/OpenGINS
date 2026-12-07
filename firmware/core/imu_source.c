#include "imu_source.h"

#include "app_config.h"

bool imu_source_step(imu_source_t *s, uint64_t now, bool roof_live, bool front_live, bool backup_on)
{
    if (roof_live) {
        if (s->roof_live_since == 0) s->roof_live_since = now;
        s->roof_lost_since = 0;
    } else {
        if (s->roof_lost_since == 0) s->roof_lost_since = now;
        s->roof_live_since = 0;
    }
    imu_src_t want = s->src;
    if (s->src == IMU_SRC_ROOF) {
        if (!roof_live && front_live && backup_on && now > APP_FRONT_IMU_BOOT_WAIT_US &&
            now - s->roof_lost_since >= APP_FRONT_IMU_BACKUP_AFTER_MS * 1000u) {
            want = IMU_SRC_FRONT;
        }
    } else if (roof_live && (!front_live || !backup_on ||
                             now - s->roof_live_since >= APP_FRONT_IMU_BACKUP_BACK_MS * 1000u)) {
        want = IMU_SRC_ROOF;
    }
    if (want == s->src) return false;
    s->src = want;
    s->switches++;
    return true;
}
