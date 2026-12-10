#include "nav_params.h"

#include <string.h>

#include "app_config.h"
#include "imu_calib.h"
#include "pole_mount.h"

static imu_type_t s_roof = IMU_TYPE_TM210;

void nav_params_set_roof_imu(imu_type_t t)
{
    s_roof = t;
}

void nav_params_build(nav_params_t *p, const settings_t *s, int boot_platform, imu_src_t src)
{
    /* Zeroed first: apply_live() compares two of these with memcmp, and the
     * bools leave padding. */
    memset(p, 0, sizeof *p);
    /* Withheld while a new magnetometer set is learned after a move
     * (imu_calib.h, Phase 6): a wrong one is worse than none. */
    p->use_mag = s->sensor_mag != 0 && !imu_calib_mag_withheld();
    p->use_baro = s->sensor_baro != 0;
    for (int i = 0; i < 3; i++) {
        p->leverarm_m[i] = s->leverarm_m[i];
    }
    p->acc_psd = s->acc_psd;
    p->gyr_psd = s->gyr_psd;
    p->gyr_bias_rw = s->gyr_bias_rw;
    p->acc_bias_rw = s->acc_bias_rw;
    p->automotive_min_speed = s->automotive_min_speed;
    p->max_deadreckoning_s = s->max_deadreckoning_s;
    p->gnss_pos_decim = (int)s->gnss_pos_decim;
    const unsigned plat = (unsigned)boot_platform;
    /* INSLIB's automotive_mode only on the tractor: it assumes the body
     * points where it travels, which a fixed wing in a crosswind does not
     * (crab angle). imu_calib still takes the course on a fixed wing. */
    p->course_yaw = plat == APP_PLATFORM_TRACTOR;
    /* The web setting height_src; auto = GNSS height on the pole. A change
     * restarts the filter (INSLIB picks the height source at INS start). */
    p->baro_height_off = settings_ins_gnss_height(s, plat);
    /* The offset filter, with either height source. */
    p->offset_interval_s = s->offset_interval_s;
    p->offset_inflation = s->offset_inflation;
    p->offset_rw_mps = s->offset_rw_mps;
    p->offset_baro_sd_m = s->offset_baro_sd_m;
    /* Pole aiding: the tip is the antenna height below the antenna, along
     * the pole axis (body down, or the learned axis, pole_mount.h). Not
     * while rodless: a hand-held unit has no planted tip, and the lidar's
     * moving range must never reach the tip constraint on core 1. */
    float h_ant = settings_rodless(s, plat) ? 0.0f : settings_ant_height(s, plat);
    p->pole_aid = plat == APP_PLATFORM_POLE && h_ant > 0.0f;
    float u[3];
    pole_mount_axis(u);
    for (int i = 0; i < 3; i++) p->tip_leverarm_m[i] = s->leverarm_m[i] + h_ant * u[i];
    imu_calib_gyr_fixed_bias(p->gyr_fixed_bias);
    imu_calib_acc_calibration(p->acc_misalignment, p->acc_fixed_bias);
    imu_calib_mag_calibration(p->mag_misalignment, p->mag_fixed_bias);
    imu_calib_gyr_misalignment(p->gyr_misalignment);
    if (src == IMU_SRC_ROOF && s_roof == IMU_TYPE_ISM330) {
        /* No magnetometer on the ISM330DHCX; its own noise figures (the
         * saved ones were measured on the TM210). */
        p->use_mag = false;
        p->acc_psd = APP_ISM330_ACC_PSD;
        p->gyr_psd = APP_ISM330_GYR_PSD;
        p->gyr_bias_rw = APP_ISM330_GYR_BIAS_RW;
        p->acc_bias_rw = APP_ISM330_ACC_BIAS_RW;
    }
    if (src == IMU_SRC_FRONT) {
        /* On the TM171: the antenna seen from it, and none of the TM210's
         * learned calibration or magnetometer (all zero = identity). The
         * cab sway between the antenna and the chassis is not modelled. */
        for (int i = 0; i < 3; i++) p->leverarm_m[i] = s->leverarm_m[i] - s->front_imu_lever_m[i];
        memset(p->gyr_fixed_bias, 0, sizeof p->gyr_fixed_bias);
        memset(p->gyr_misalignment, 0, sizeof p->gyr_misalignment);
        memset(p->acc_misalignment, 0, sizeof p->acc_misalignment);
        memset(p->acc_fixed_bias, 0, sizeof p->acc_fixed_bias);
        memset(p->mag_misalignment, 0, sizeof p->mag_misalignment);
        memset(p->mag_fixed_bias, 0, sizeof p->mag_fixed_bias);
        p->use_mag = false;
        p->pole_aid = false;
    }
}
