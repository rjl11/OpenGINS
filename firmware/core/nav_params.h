/* The filter's parameters (nav_params_t) from the settings, the learned
 * IMU calibration (imu_calib.h), the pole axis (pole_mount.h) and the IMU
 * in use (imu_source.h). Moved from main.c. */
#ifndef NAV_PARAMS_H
#define NAV_PARAMS_H

#include "imu_source.h"
#include "nav_types.h"
#include "settings.h"

/* boot_platform: APP_PLATFORM_*, the one in effect since boot (not the
 * saved one: it changes at a reboot, so a save never restarts the filter
 * for it). p is zeroed first, so two results compare with memcmp. */
void nav_params_build(nav_params_t *p, const settings_t *s, int boot_platform, imu_src_t src);

#endif
