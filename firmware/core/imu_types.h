/* The roof IMU's sample and state, whichever IMU is fitted: the TM210 or the
 * ISM330DHCX (plans/imu-ism330dhcx.md). The drivers fill these; ins_glue.c,
 * imu_calib.c and main.c read them. */
#ifndef IMU_TYPES_H
#define IMU_TYPES_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    IMU_TYPE_NONE = 0,       /* not known yet                                 */
    IMU_TYPE_TM210,          /* SYD Dynamics TM210 on UART0                   */
    IMU_TYPE_ISM330,         /* ST ISM330DHCX on I2C0, the same pins          */
} imu_type_t;

/* One raw sample, already in INSLIB's frame (FRD) and units. */
typedef struct {
    uint64_t t_us;           /* sample time on the Pico clock                 */
    float    dt_s;           /* spacing to the previous sample, IMU clock     */
    float    gyr[3];         /* rad/s                                         */
    float    acc[3];         /* specific force, m/s^2                         */
    float    mag[3];         /* uT (approximate scale until calibrated)       */
    bool     mag_new;        /* the magnetometer value changed (TM210 only)   */
    bool     gap;            /* one or more samples were lost before this one */
} imu_sample_t;

/* What the calibration needs to know about the IMU now. */
typedef struct {
    imu_type_t type;
    bool     running;        /* samples flow (driver in its run state)        */
    bool     id_known;       /* id names this IMU (TM210: Setting read)       */
    uint16_t id;             /* TM210 node ID, or IMU_ID_ISM330               */
    bool     temp_valid;
    float    temperature_c;
} imu_info_t;

/* The ISM330DHCX has no serial number: its calibration record carries this
 * id, outside the TM210's 11-bit node IDs, so a TM210 set never applies to
 * it and the other way round. */
#define IMU_ID_ISM330 0xF330u

#endif
