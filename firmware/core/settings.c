#include "settings.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "flash_rec.h"
#include "rtcm_src.h"

#define REC_MAGIC       0x46435347u /* "GSCF" */

_Static_assert(sizeof(settings_t) <= FLASH_REC_MAX_PAYLOAD, "settings must fit in one flash record");
/* platform_p1 went into the padding byte at the end of version 1: records
 * from before it have the same size. Version 2 appends the flow geometry,
 * so a version 1 record is an exact prefix of it. */
_Static_assert(offsetof(settings_t, flow_height_m) == SETTINGS_V1_SIZE, "version 1 must be a prefix");
_Static_assert(offsetof(settings_t, sensor_baro) == SETTINGS_V2_SIZE, "version 2 must be a prefix");
_Static_assert(offsetof(settings_t, max_deadreckoning_s) == SETTINGS_V3_SIZE, "version 3 must be a prefix");
_Static_assert(offsetof(settings_t, ant_height_m) == SETTINGS_V4_SIZE, "version 4 must be a prefix");
_Static_assert(offsetof(settings_t, height_src) == SETTINGS_V5_SIZE, "version 5 must be a prefix");
_Static_assert(offsetof(settings_t, offset_interval_s) == SETTINGS_V6_SIZE, "version 6 must be a prefix");
_Static_assert(offsetof(settings_t, gnss_pos_decim) == SETTINGS_V7_SIZE, "version 7 must be a prefix");
_Static_assert(offsetof(settings_t, offset_baro_sd_m) == SETTINGS_V8_SIZE, "version 8 must be a prefix");
_Static_assert(offsetof(settings_t, eth_fitted) == SETTINGS_V9_SIZE, "version 9 must be a prefix");
_Static_assert(offsetof(settings_t, front_imu_rpy_deg) == SETTINGS_V10_SIZE, "version 10 must be a prefix");
_Static_assert(offsetof(settings_t, front_imu_lever_m) == SETTINGS_V11_SIZE, "version 11 must be a prefix");
_Static_assert(offsetof(settings_t, nmea_usb) == SETTINGS_V12_FIELDS, "version 12's fields must be a prefix");
_Static_assert(offsetof(settings_t, pole_len_src) == SETTINGS_V13_FIELDS, "version 13's fields must be a prefix");
_Static_assert(offsetof(settings_t, lidar_offset_m) == SETTINGS_V13_SIZE, "version 13 must be a prefix");
_Static_assert(offsetof(settings_t, nmea_rate_hz) == SETTINGS_V14_SIZE, "version 14 must be a prefix");
_Static_assert(offsetof(settings_t, ntp_server) == SETTINGS_V15_SIZE, "version 15 must be a prefix");
_Static_assert(offsetof(settings_t, sd_log) == SETTINGS_V16_FIELDS, "version 16's fields must be a prefix");
_Static_assert(offsetof(settings_t, gnss_raw_obs_hz) == SETTINGS_V17_SIZE, "version 17 must be a prefix");
_Static_assert(offsetof(settings_t, ntrip_on) == SETTINGS_V18_FIELDS, "version 18's fields must be a prefix");
_Static_assert(offsetof(settings_t, ntrip_port) == SETTINGS_V18_SIZE, "version 18 must be a prefix");
_Static_assert(offsetof(settings_t, net_console) >= SETTINGS_V19_SIZE - 3u, "version 19 must be a prefix");
_Static_assert(offsetof(settings_t, eth_addr) == SETTINGS_V20_SIZE, "version 20 must be a prefix");
_Static_assert(offsetof(settings_t, upl_on) == SETTINGS_V21_FIELDS, "version 21's fields must be a prefix");
_Static_assert(offsetof(settings_t, upl_net) == SETTINGS_V21_SIZE, "version 21 must be a prefix");
_Static_assert(offsetof(settings_t, upl_tls) == SETTINGS_V22_SIZE, "version 22 must be a prefix");
_Static_assert(sizeof(settings_t) == 612, "settings_t size changed: bump SETTINGS_VERSION");

static flash_rec_t s_rec;
static unsigned s_loaded_version; /* of the record settings_load() read, 0 = none */

unsigned settings_loaded_version(void) { return s_loaded_version; }

static void rec_init(void)
{
    if (s_rec.magic == 0) {
        flash_rec_init(&s_rec, FLASH_REC_SETTINGS, REC_MAGIC, SETTINGS_VERSION, (uint16_t)sizeof(settings_t));
    }
}

void settings_defaults(settings_t *s)
{
    memset(s, 0, sizeof *s);
    s->leverarm_m[0] = APP_GNSS_LEVERARM_X_M;
    s->leverarm_m[1] = APP_GNSS_LEVERARM_Y_M;
    s->leverarm_m[2] = APP_GNSS_LEVERARM_Z_M;
    s->acc_psd = APP_ACC_PSD;
    s->gyr_psd = APP_GYR_PSD;
    s->gyr_bias_rw = APP_GYR_BIAS_RW;
    s->acc_bias_rw = APP_ACC_BIAS_RW;
    s->automotive_min_speed = APP_AUTOMOTIVE_MIN_SPEED;
    s->baseline_yaw_deg = APP_BASELINE_YAW_DEG;
    s->baseline_gate_m = APP_BASELINE_GATE_M;
    s->antenna_dual = APP_GNSS_ANTENNA_MODE == APP_ANTENNA_DUAL;
    s->wifi_mode = APP_WIFI_MODE;
    snprintf(s->sta_ssid, sizeof s->sta_ssid, "%s", APP_WIFI_STA_SSID);
    snprintf(s->sta_password, sizeof s->sta_password, "%s", APP_WIFI_STA_PASSWORD);
    s->platform_p1 = (uint8_t)(APP_PLATFORM + 1);
    s->flow_height_m = APP_FLOW_HEIGHT_M;
    s->flow_cam_yaw_deg = APP_FLOW_CAM_YAW_DEG;
    s->flow_leverarm_m[0] = APP_FLOW_LEVERARM_X_M;
    s->flow_leverarm_m[1] = APP_FLOW_LEVERARM_Y_M;
    s->flow_leverarm_m[2] = APP_FLOW_LEVERARM_Z_M;
    s->sensor_baro = APP_SENSOR_BARO;
    s->sensor_mag = APP_FEED_MAG;
    s->sensor_flow = APP_SENSOR_FLOW;
    s->sensor_wheel = APP_SENSOR_WHEEL;
    s->max_deadreckoning_s = APP_MAX_DEADRECKONING_SEC;
    s->ant_height_m = APP_ANT_HEIGHT_M;
    s->height_src = SETTINGS_HEIGHT_AUTO;
    s->offset_interval_s = APP_HEIGHT_OFFSET_INTERVAL_S;
    s->offset_inflation = APP_HEIGHT_OFFSET_INFLATION;
    s->offset_rw_mps = APP_HEIGHT_OFFSET_RW_MPS;
    s->gnss_pos_decim = (float)APP_GNSS_POS_DECIMATION;
    s->offset_baro_sd_m = APP_HEIGHT_OFFSET_BARO_SD_M;
    static const uint8_t k_ip[4] = APP_ETH_IP, k_mask[4] = APP_ETH_MASK, k_gw[4] = APP_ETH_GW;
    s->eth_fitted = APP_ETH_FITTED;
    memcpy(s->eth_ip, k_ip, 4);
    memcpy(s->eth_mask, k_mask, 4);
    memcpy(s->eth_gw, k_gw, 4);
    s->rtcm_src = RTCM_SRC_MODE_AUTO;
    s->front_imu_rpy_deg[0] = APP_FRONT_IMU_ROLL_DEG;
    s->front_imu_rpy_deg[1] = APP_FRONT_IMU_PITCH_DEG;
    s->front_imu_rpy_deg[2] = APP_FRONT_IMU_YAW_DEG;
    s->front_imu_lever_m[0] = APP_FRONT_IMU_LEVER_X_M;
    s->front_imu_lever_m[1] = APP_FRONT_IMU_LEVER_Y_M;
    s->front_imu_lever_m[2] = APP_FRONT_IMU_LEVER_Z_M;
    s->front_imu_backup = APP_FRONT_IMU_BACKUP;
    s->cab_roll_centre_m = APP_CAB_ROLL_CENTRE_M;
    s->nmea_usb = APP_NMEA_USB;
    s->pole_len_src = APP_POLE_LEN_SRC;
    s->lidar_offset_m = APP_LIDAR_OFFSET_M;
    s->nmea_rate_hz = APP_NMEA_RATE_HZ;
    s->nmea_eth = APP_NMEA_ETH;
    s->nmea_eth_port = (uint16_t)APP_NMEA_ETH_PORT;
    s->ntp_server = APP_NTP_SERVER;
    s->net_console = APP_NET_CONSOLE;
    s->net_console_port = (uint16_t)APP_NET_CONSOLE_PORT;
    s->sd_log = APP_SD_LOG;
    s->sd_raw_imu = APP_SD_RAW_IMU;
    s->sd_raw_gnss = APP_SD_RAW_GNSS;
    s->sd_rtcm = APP_SD_RTCM;
    s->sd_file_mib = APP_SD_FILE_MIB;
    s->gnss_raw_obs_hz = APP_GNSS_RAW_OBS_HZ;
    s->ntrip_on = APP_NTRIP_ON;
    s->ntrip_net = APP_NTRIP_NET;
    s->ntrip_mode = SETTINGS_NTRIP_MODE_NTRIP;
    s->ntrip_port = APP_NTRIP_PORT;
    s->ntrip_gga_s = APP_NTRIP_GGA_S;
    s->upl_port = APP_UPL_PORT;
    s->upl_rate_kbs = APP_UPL_RATE_KBS;
    s->upl_status_s = APP_UPL_STATUS_S;
    memcpy(s->eth_dns, k_gw, 4);
    s->eth_addr = APP_ETH_DHCP ? SETTINGS_ADDR_DHCP : SETTINGS_ADDR_STATIC;
    s->wifi_addr = SETTINGS_ADDR_DHCP;
    static const uint8_t k_wifi_mask[4] = { 255, 255, 255, 0 };
    memcpy(s->wifi_mask, k_wifi_mask, 4);
}

void settings_public(const settings_t *s, settings_t *out)
{
    memcpy(out, s, sizeof *out);
    memset(out->sta_password, 0, sizeof out->sta_password);
    memset(out->ntrip_pass, 0, sizeof out->ntrip_pass);
    memset(out->upl_key, 0, sizeof out->upl_key);
}

bool settings_upl_key_set(const settings_t *s)
{
    uint8_t any = 0;
    for (size_t i = 0; i < sizeof s->upl_key; i++) any |= s->upl_key[i];
    return any != 0;
}

bool settings_eth_dhcp(const settings_t *s) { return APP_ETH_DHCP && s->eth_addr == SETTINGS_ADDR_DHCP; }
bool settings_wifi_static(const settings_t *s) { return APP_WIFI_STATIC && s->wifi_addr == SETTINGS_ADDR_STATIC; }

bool settings_nmea_rate_ok(unsigned rate_hz)
{
    static const uint8_t k_rates[] = SETTINGS_NMEA_RATES;
    for (size_t i = 0; i < sizeof k_rates; i++) {
        if (k_rates[i] == rate_hz) return true;
    }
    return false;
}

bool settings_ins_gnss_height(const settings_t *s, unsigned platform)
{
    switch (s->height_src) {
    case SETTINGS_HEIGHT_BARO: return false;
    case SETTINGS_HEIGHT_GNSS: return true;
    default:                   return platform == APP_PLATFORM_POLE;
    }
}

const char *settings_height_src_name(unsigned height_src)
{
    switch (height_src) {
    case SETTINGS_HEIGHT_AUTO: return "auto";
    case SETTINGS_HEIGHT_BARO: return "baro";
    case SETTINGS_HEIGHT_GNSS: return "gnss";
    default:                   return NULL;
    }
}

unsigned settings_platform(const settings_t *s)
{
    return s->platform_p1 == 0 ? (unsigned)APP_PLATFORM : (unsigned)(s->platform_p1 - 1u);
}

float settings_ant_height(const settings_t *s, unsigned platform)
{
    return platform == APP_PLATFORM_TRACTOR || platform == APP_PLATFORM_POLE ? s->ant_height_m : 0.0f;
}

bool settings_rodless(const settings_t *s, unsigned platform)
{
    return platform == APP_PLATFORM_POLE && s->pole_len_src == SETTINGS_POLE_LEN_LIDAR;
}

const char *settings_platform_name(unsigned platform)
{
    switch (platform) {
    case APP_PLATFORM_TRACTOR:    return "tractor";
    case APP_PLATFORM_POLE:       return "pole";
    case APP_PLATFORM_MULTIROTOR: return "multirotor";
    case APP_PLATFORM_FIXED_WING: return "fixed_wing";
    default:                      return "?";
    }
}

bool settings_load(settings_t *s)
{
    rec_init();
    if (flash_rec_load(&s_rec, s)) {
        s_loaded_version = SETTINGS_VERSION;
    } else {
        /* An older record: its fields over the defaults of the newer ones.
         * The next save writes the current version. Newest first. */
        /* size: the record as stored; fields: the bytes that hold values
         * (versions 12 and 13 end in padding). */
        static const struct { uint16_t version, size, fields; } k_old[] = {
            { 22, SETTINGS_V22_SIZE, 0 },
            { 21, SETTINGS_V21_SIZE, SETTINGS_V21_FIELDS },
            { 20, SETTINGS_V20_SIZE, 0 },
            { 19, SETTINGS_V19_SIZE, (uint16_t)offsetof(settings_t, net_console) },
            { 18, SETTINGS_V18_SIZE, SETTINGS_V18_FIELDS },
            { 17, SETTINGS_V17_SIZE, 0 },
            { 16, SETTINGS_V16_SIZE, SETTINGS_V16_FIELDS },
            { 15, SETTINGS_V15_SIZE, 0 },
            { 14, SETTINGS_V14_SIZE, 0 },
            { 13, SETTINGS_V13_SIZE, SETTINGS_V13_FIELDS },
            { 12, SETTINGS_V12_SIZE, SETTINGS_V12_FIELDS },
            { 11, SETTINGS_V11_SIZE, 0 },
            { 10, SETTINGS_V10_SIZE, 0 },
            { 9, SETTINGS_V9_SIZE, 0 },
            { 8, SETTINGS_V8_SIZE, 0 },
            { 7, SETTINGS_V7_SIZE, 0 },
            { 6, SETTINGS_V6_SIZE, 0 },
            { 5, SETTINGS_V5_SIZE, 0 },
            { 4, SETTINGS_V4_SIZE, 0 },
            { 3, SETTINGS_V3_SIZE, 0 },
            { 2, SETTINGS_V2_SIZE, 0 },
            { 1, SETTINGS_V1_SIZE, 0 },
        };
        settings_t old;
        size_t i;
        for (i = 0; i < sizeof k_old / sizeof k_old[0]; i++) {
            if (flash_rec_load_as(&s_rec, k_old[i].version, k_old[i].size, &old)) {
                break;
            }
        }
        if (i == sizeof k_old / sizeof k_old[0]) {
            s_loaded_version = 0;
            settings_defaults(s);
            return false;
        }
        settings_defaults(s);
        memcpy(s, &old, k_old[i].fields != 0 ? k_old[i].fields : k_old[i].size);
        s_loaded_version = k_old[i].version;
        /* An Ethernet address somebody set before there was a choice stays
         * in use. */
        static const uint8_t k_ip[4] = APP_ETH_IP;
        if (k_old[i].version < 21 && memcmp(s->eth_ip, k_ip, 4) != 0) {
            s->eth_addr = SETTINGS_ADDR_STATIC;
        }
    }
    /* Make sure the strings end, whatever is in flash. */
    s->sta_ssid[SETTINGS_SSID_MAX] = '\0';
    s->sta_password[SETTINGS_PW_MAX] = '\0';
    s->ntrip_host[SETTINGS_NTRIP_HOST_MAX] = '\0';
    s->ntrip_mount[SETTINGS_NTRIP_STR_MAX] = '\0';
    s->ntrip_user[SETTINGS_NTRIP_STR_MAX] = '\0';
    s->ntrip_pass[SETTINGS_NTRIP_STR_MAX] = '\0';
    s->upl_host[SETTINGS_UPL_HOST_MAX] = '\0';
#if !APP_UNIT_HAS_WIFI
    /* A plain Pico 2 needs the W5500, also with a record saved on a
     * Pico 2 W with Ethernet off. The Wi-Fi fields stay as they are, so the
     * record moves back unchanged. No Bluetooth either: a Bluetooth
     * correction source becomes auto, so the record still passes
     * settings_validate(). */
    s->eth_fitted = 1;
    if (s->rtcm_src == RTCM_SRC_MODE_BT) {
        s->rtcm_src = RTCM_SRC_MODE_AUTO;
    }
#endif
    return true;
}

static bool in_range(float v, float lo, float hi) { return isfinite(v) && v >= lo && v <= hi; }

static uint32_t ip_u32(const uint8_t a[4])
{
    return ((uint32_t)a[0] << 24) | ((uint32_t)a[1] << 16) | ((uint32_t)a[2] << 8) | a[3];
}

/* What is wrong with a static address and its network. */
typedef enum { ADDR_OK, ADDR_BAD_MASK, ADDR_BAD_IP, ADDR_BAD_GW } addr_check_t;
static addr_check_t addr_check(const uint8_t a[4], const uint8_t m[4], const uint8_t g[4])
{
    const uint32_t ip = ip_u32(a), mask = ip_u32(m), gw = ip_u32(g);
    /* A contiguous mask, /8 .. /30. */
    if ((~mask & (~mask + 1u)) != 0 || mask < 0xFF000000u || mask > 0xFFFFFFFCu) {
        return ADDR_BAD_MASK;
    }
    if (a[0] == 0 || a[0] == 127 || a[0] >= 224 || (ip & ~mask) == 0 || (ip & ~mask) == ~mask) {
        return ADDR_BAD_IP;
    }
    return gw != 0 && ((gw & mask) != (ip & mask) || gw == ip) ? ADDR_BAD_GW : ADDR_OK;
}

/* NULL if the Ethernet addresses make sense together. */
static const char *eth_validate(const settings_t *s)
{
    if (s->eth_fitted > 1) {
        return "Ethernet fitted: on or off";
    }
#if !APP_UNIT_HAS_WIFI
    if (s->eth_fitted != 1) {
        return "Ethernet fitted: always on on this board (no Wi-Fi; the pages are served over it)";
    }
#endif
    if (s->eth_addr > SETTINGS_ADDR_DHCP) {
        return "Ethernet address: dhcp or static";
    }
    switch (addr_check(s->eth_ip, s->eth_mask, s->eth_gw)) {
    case ADDR_BAD_MASK: return "Ethernet subnet mask: contiguous, 255.0.0.0 .. 255.255.255.252";
    case ADDR_BAD_IP:   return "Ethernet IP address: a host address (not the network or broadcast address)";
    case ADDR_BAD_GW:   return "Ethernet gateway: 0.0.0.0 (none) or another address in the same subnet";
    default:            return NULL;
    }
}

/* The same for the Wi-Fi station's, which matter only while they are used. */
static const char *wifi_addr_validate(const settings_t *s)
{
    if (s->wifi_addr > SETTINGS_ADDR_DHCP) {
        return "Wi-Fi address: dhcp or static";
    }
    if (!settings_wifi_static(s)) {
        return NULL;
    }
    switch (addr_check(s->wifi_ip, s->wifi_mask, s->wifi_gw)) {
    case ADDR_BAD_MASK: return "Wi-Fi subnet mask: contiguous, 255.0.0.0 .. 255.255.255.252";
    case ADDR_BAD_IP:   return "Wi-Fi IP address: a host address (not the network or broadcast address)";
    case ADDR_BAD_GW:   return "Wi-Fi gateway: 0.0.0.0 (none) or another address in the same subnet";
    default:            return NULL;
    }
}

#define RANGE(k, m, lo, hi, msg) { k, (uint16_t)offsetof(settings_t, m), lo, hi, msg }
#define LEVER_MSG "lever arm: each axis must be within -10 .. 10 m"
#define FLOW_LEVER_MSG "flow camera lever arm: each axis must be within -10 .. 10 m"
#define FRONT_RPY_MSG "front unit TM171 mounting: each angle must be within -180 .. 360 deg"
#define FRONT_LEVER_MSG "front unit TM171 position: each axis must be within -20 .. 20 m"
const settings_range_t settings_ranges[] = {
    RANGE("lever_x", leverarm_m[0], -10.0f, 10.0f, LEVER_MSG),
    RANGE("lever_y", leverarm_m[1], -10.0f, 10.0f, LEVER_MSG),
    RANGE("lever_z", leverarm_m[2], -10.0f, 10.0f, LEVER_MSG),
    RANGE("acc_psd", acc_psd, 1e-9f, 1e-1f, "acc_psd: must be within 1e-9 .. 1e-1 (m/s^2)^2/Hz"),
    RANGE("gyr_psd", gyr_psd, 1e-12f, 1e-3f, "gyr_psd: must be within 1e-12 .. 1e-3 (rad/s)^2/Hz"),
    RANGE("gyr_bias_rw", gyr_bias_rw, 1e-9f, 1e-2f, "gyr_bias_rw: must be within 1e-9 .. 1e-2 rad/s/sqrt(s)"),
    RANGE("acc_bias_rw", acc_bias_rw, 1e-7f, 1e-1f, "acc_bias_rw: must be within 1e-7 .. 1e-1 m/s^2/sqrt(s)"),
    RANGE("automotive_min_speed", automotive_min_speed, 0.0f, 20.0f,
          "automotive_min_speed: must be within 0 .. 20 m/s"),
    RANGE("max_deadreckoning_s", max_deadreckoning_s, 0.0f, 3600.0f,
          "max_deadreckoning_s: must be within 0 .. 3600 s (0 = INSLIB default, 10 s)"),
    RANGE("ant_height_m", ant_height_m, 0.0f, 10.0f,
          "antenna height over ground: must be within 0 .. 10 m (0 = antenna position)"),
    RANGE("baseline_yaw_deg", baseline_yaw_deg, -180.0f, 360.0f, "baseline_yaw_deg: must be within -180 .. 360"),
    RANGE("baseline_gate_m", baseline_gate_m, 0.001f, 1.0f, "baseline_gate_m: must be within 0.001 .. 1 m"),
    RANGE("flow_height_m", flow_height_m, 0.1f, 10.0f, "flow camera height: must be within 0.1 .. 10 m"),
    RANGE("flow_cam_yaw_deg", flow_cam_yaw_deg, -180.0f, 360.0f, "flow camera yaw: must be within -180 .. 360"),
    RANGE("flow_lever_x", flow_leverarm_m[0], -10.0f, 10.0f, FLOW_LEVER_MSG),
    RANGE("flow_lever_y", flow_leverarm_m[1], -10.0f, 10.0f, FLOW_LEVER_MSG),
    RANGE("flow_lever_z", flow_leverarm_m[2], -10.0f, 10.0f, FLOW_LEVER_MSG),
    RANGE("offset_interval_s", offset_interval_s, 0.0f, 600.0f,
          "offset fusion interval: must be within 0 .. 600 s (0 = INSLIB default, 10 s)"),
    RANGE("offset_inflation", offset_inflation, 0.0f, 10.0f,
          "offset sigma inflation: must be within 0 .. 10 (0 = INSLIB default, 3)"),
    RANGE("offset_rw_mps", offset_rw_mps, 0.0f, 10.0f,
          "offset random walk: must be within 0 .. 10 m/sqrt(s) (0 = INSLIB default, 0.3)"),
    RANGE("offset_baro_sd_m", offset_baro_sd_m, 0.0f, 10.0f,
          "offset barometer sigma: must be within 0 .. 10 m (0 = INSLIB default, 2 m)"),
    RANGE("gnss_pos_decim", gnss_pos_decim, 0.0f, 100.0f,
          "GNSS position decimation: a whole number 0 .. 100 (0 = INSLIB default, 1)"),
    RANGE("front_imu_roll_deg", front_imu_rpy_deg[0], -180.0f, 360.0f, FRONT_RPY_MSG),
    RANGE("front_imu_pitch_deg", front_imu_rpy_deg[1], -180.0f, 360.0f, FRONT_RPY_MSG),
    RANGE("front_imu_yaw_deg", front_imu_rpy_deg[2], -180.0f, 360.0f, FRONT_RPY_MSG),
    RANGE("front_imu_lever_x", front_imu_lever_m[0], -20.0f, 20.0f, FRONT_LEVER_MSG),
    RANGE("front_imu_lever_y", front_imu_lever_m[1], -20.0f, 20.0f, FRONT_LEVER_MSG),
    RANGE("front_imu_lever_z", front_imu_lever_m[2], -20.0f, 20.0f, FRONT_LEVER_MSG),
    RANGE("cab_roll_centre_m", cab_roll_centre_m, 0.0f, 10.0f, "cab roll centre: must be within 0 .. 10 m (0 = off)"),
    RANGE("lidar_offset_m", lidar_offset_m, 0.0f, 1.0f,
          "lidar offset below the antenna: must be within 0 .. 1 m"),
};
const unsigned settings_n_ranges = sizeof settings_ranges / sizeof settings_ranges[0];

const char *settings_validate(const settings_t *s)
{
    for (unsigned i = 0; i < settings_n_ranges; i++) {
        const settings_range_t *r = &settings_ranges[i];
        float v;
        memcpy(&v, (const char *)s + r->offset, sizeof v);
        if (!in_range(v, r->lo, r->hi)) {
            return r->msg;
        }
    }
    if (s->antenna_dual > 1) {
        return "antenna: must be single or dual";
    }
    if (s->platform_p1 > APP_PLATFORM_FIXED_WING + 1) {
        return "platform: tractor, pole, multirotor or fixed_wing";
    }
    if (s->sensor_baro > 1 || s->sensor_mag > 1 || s->sensor_flow > 1 || s->sensor_wheel > 1) {
        return "sensors: each must be on or off";
    }
    if (s->gnss_pos_decim != (float)(int)s->gnss_pos_decim) {
        return "GNSS position decimation: a whole number 0 .. 100 (0 = INSLIB default, 1)";
    }
    if (rtcm_src_mode_name(s->rtcm_src) == NULL) {
        return "correction source: auto, ethernet, bluetooth or usb";
    }
#if !APP_UNIT_HAS_WIFI
    if (s->rtcm_src == RTCM_SRC_MODE_BT) {
        return "correction source: auto, ethernet or usb (this board has no Bluetooth)";
    }
#endif
    if (s->front_imu_backup > 1) {
        return "front unit TM171 backup: on or off";
    }
    if (s->nmea_usb > 1) {
        return "NMEA on USB: on or off";
    }
    if (!settings_nmea_rate_ok(s->nmea_rate_hz)) {
        return "NMEA rate: 1, 2, 5, 10, 20 or 50 Hz";
    }
    if (s->nmea_eth > 1) {
        return "NMEA on Ethernet: on or off";
    }
    if (s->nmea_eth_port == 0) {
        return "NMEA UDP port: 1 .. 65535";
    }
    if (s->ntp_server > 1) {
        return "NTP server: on or off";
    }
    if (s->net_console > 1) {
        return "Network console: on or off";
    }
    if (s->net_console_port == 0) {
        return "Network console port: 1 .. 65535";
    }
    if (s->sd_log > 1 || s->sd_raw_imu > 1 || s->sd_raw_gnss > 1 || s->sd_rtcm > 1) {
        return "SD log: on or off";
    }
    if (s->sd_file_mib < 16 || s->sd_file_mib > 4095) {
        return "SD file size: 16 .. 4095 MiB";
    }
    if (s->gnss_raw_obs_hz != 0 && s->gnss_raw_obs_hz != 1 && s->gnss_raw_obs_hz != 2 && s->gnss_raw_obs_hz != 5 &&
        s->gnss_raw_obs_hz != 10) {
        return "raw observations: off, 1, 2, 5 or 10 Hz";
    }
    if (s->ntrip_on > 1) {
        return "NTRIP client: on or off";
    }
    if (s->ntrip_net > 2) {
        return "NTRIP network: auto, wifi or ethernet";
    }
    if (s->ntrip_mode > SETTINGS_NTRIP_MODE_TCP) {
        return "NTRIP mode: ntrip or tcp";
    }
    if (s->ntrip_port == 0) {
        return "NTRIP port: 1 .. 65535";
    }
    if (s->ntrip_gga_s > 600) {
        return "NTRIP GGA interval: 0 (never) .. 600 s";
    }
    if (s->ntrip_on && s->ntrip_host[0] == '\0') {
        return "NTRIP caster: a name or an address";
    }
    if (s->ntrip_on && s->ntrip_mode == SETTINGS_NTRIP_MODE_NTRIP && s->ntrip_mount[0] == '\0') {
        return "NTRIP mount point: needed in NTRIP mode";
    }
    if (s->upl_on > 1 || s->upl_logs > SETTINGS_UPL_ALL || s->upl_net > 2 || s->upl_tls > 1) {
        return "Log upload: a value out of range";
    }
    if (s->upl_port == 0) {
        return "Log server port: 1 .. 65535";
    }
    if (s->upl_status_s > 3600) {
        return "Log server status interval: 0 (never) .. 3600 s";
    }
    if (s->upl_on && s->upl_host[0] == '\0') {
        return "Log server: a name or an address";
    }
    if (s->upl_on && !settings_upl_key_set(s)) {
        return "Log server: this unit's key (admin unit-add on the server)";
    }
    if (s->pole_len_src > SETTINGS_POLE_LEN_LIDAR) {
        return "pole length: fixed or lidar";
    }
    const char *eth = eth_validate(s);
    if (eth != NULL) {
        return eth;
    }
    const char *wifi = wifi_addr_validate(s);
    if (wifi != NULL) {
        return wifi;
    }
    if (settings_height_src_name(s->height_src) == NULL) {
        return "INS height source: auto, baro or gnss";
    }
    if (s->wifi_mode > APP_WIFI_AP) {
        return "wifi_mode: must be auto, sta or ap";
    }
    size_t n = strnlen(s->sta_ssid, sizeof s->sta_ssid);
    if (n == 0 || n > SETTINGS_SSID_MAX) {
        return "sta_ssid: 1 .. 32 characters";
    }
    n = strnlen(s->sta_password, sizeof s->sta_password);
    if (n != 0 && (n < 8 || n > SETTINGS_PW_MAX)) {
        return "sta_password: empty (open network) or 8 .. 63 characters";
    }
    return NULL;
}

int settings_save(const settings_t *s)
{
    rec_init();
    return flash_rec_save(&s_rec, s);
}

int settings_erase(void)
{
    rec_init();
    return flash_rec_erase(&s_rec);
}

uint32_t settings_seq(void) { return flash_rec_seq(&s_rec); }

bool settings_reboot_fields_differ(const settings_t *a, const settings_t *b)
{
    return a->antenna_dual != b->antenna_dual || a->wifi_mode != b->wifi_mode ||
           settings_platform(a) != settings_platform(b) ||
           strcmp(a->sta_ssid, b->sta_ssid) != 0 || strcmp(a->sta_password, b->sta_password) != 0;
}

void settings_unit_cfg(const settings_t *s, uint32_t seq, flow_msg_unit_cfg_t *out)
{
    const float k = 0.017453293f;
    memset(out, 0, sizeof *out);
    out->seq = seq;
    out->height_m = s->flow_height_m;
    out->cam_yaw_rad = s->flow_cam_yaw_deg * k;
    for (int i = 0; i < 3; i++) out->imu_rpy_rad[i] = s->front_imu_rpy_deg[i] * k;
    out->flags = s->sensor_flow ? FLOW_CFG_F_FLOW_ON : 0u;
}
