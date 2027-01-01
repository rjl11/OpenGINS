/*
 * OpenGINS demo: sensor bring-up and INSLIB fused output.
 *
 * Core 0 (this file): UART DMA, the TM210 and UM980 drivers with their boot
 * provisioning, the BMP581, and a status report on USB once a second.
 * Core 1 (nav_core1.c): the INSLIB nav_suite filter.
 *
 * Wi-Fi and the web server (app/web/) run when built with WEB_MODE=always:
 * station or open AP, status page with /status.json, config page with
 * /config.json and POST /config (plans/web-config-server.md, Phases 2-4).
 * Settings come from flash or the build defaults (settings.h).
 *
 * Bluetooth LE (bt/bt_nus.h) on a Pico 2 W on the survey pole: NMEA to SW Maps,
 * RTCM back (plans/rtcm-over-bluetooth.md). Pins are in board_pins.h, other
 * settings in app_config.h.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "hardware/clocks.h"
#include "pico/stdlib.h"

#include "app_config.h"
#include "board_pins.h"
#include "bmp581.h"
#include "die_temp.h"
#include "eth.h"
#if APP_ETH_LWIP
#include "eth_netif.h"
#endif
#include "rtcm_src.h"
#include "field_io.h"
#include "front_imu.h"
#include "front_link.h"
#include "fw_version.h"
#include "geoid.h"
#include "ground_point.h"
#include "imu_calib.h"
#include "imu_source.h"
#include "ins_glue.h"
#include "lidar_range.h"
#include "cpu_load.h"
#include "mem_stats.h"
#include "nav_core1.h"
#include "nav_params.h"
#include "nav_suite.h"
#include "nmea_out.h"
#include "paogi.h"
#include "pole_mount.h"
#include "position.h"
#include "fault_guard.h"
#include "reset_reason.h"
#if APP_OTA
#include "ota.h"
#endif
#include "settings.h"
#include "tfluna.h"
#include "tm210.h"
#include "roof_imu.h"
#include "uart_dma.h"
#include "gnss_rx.h"
#include "gnss_time.h"
#include "ntp_server.h"
#include "port_pps.h"
#include "um980.h"
#include "log_rec.h"
#include "sd_log.h"
#include "net_console.h"
#include "usb_log.h"
#if APP_BT_BUILT
#include "bt/bt_nus.h"
#include "radio.h"
#endif
#if APP_WEB_BUILT
#include "hardware/watchdog.h"
#include "web/config_web.h"
#include "web/jsonw.h"
#include "web/web.h"
#if APP_WEB_BUILT && APP_BOARD_HAS_WIFI
#include "web/front_wifi.h"
#include "web/ntp_wifi.h"
#define APP_FRONT_WIFI 1 /* the front unit and the NTP server on Wi-Fi too */
#else
#define APP_FRONT_WIFI 0
#endif
#if APP_NET_COPROC
/* The network coprocessor serves the pages (web/web_link.c) and runs the
 * NTRIP client, Bluetooth and the UDP broadcasts; ntrip.h and bt_nus.h are
 * svc_link.c here (plans/coprocessor-split.md). */
#include "svc_link.h"
#include "web/web_link.h"
#if APP_OTA
#include "ota_link.h"
#endif
#endif
/* The NTRIP client runs on the web server's lwIP (app/ntrip.h), or on the
 * coprocessor. */
#include "ntrip.h"
#if APP_UPLOAD
#include "upload.h"
#endif
#define APP_NTRIP_BUILT 1
#else
#define APP_NTRIP_BUILT 0
#endif

#define IMU_RX_BITS         13 /* 8 KB, about 146 ms at 56 kB/s (raw + Status) */
#define GNSS_RX_BITS        12 /* 4 KB */
#define IMU_TX_BITS         9  /* 512 B: configuration commands only */
#define GNSS_TX_BITS        11 /* 2 KB: a whole RTCM frame (<= 1029 B) and room for the next */
#define USB_WAIT_MS         3000
#define STATUS_PERIOD_US    1000000u
#define BARO_RETRY_US       5000000u
#define DEG                 (180.0 / M_PI)

static uint8_t s_imu_rx[1u << IMU_RX_BITS] __attribute__((aligned(1u << IMU_RX_BITS)));
static uint8_t s_gnss_rx[1u << GNSS_RX_BITS] __attribute__((aligned(1u << GNSS_RX_BITS)));
static uint8_t s_imu_tx[1u << IMU_TX_BITS];
static uint8_t s_gnss_tx[1u << GNSS_TX_BITS];

static uart_dma_t s_imu_port, s_gnss_port;
static bmp581_t s_baro;
static bool s_baro_ok;

/* Rodless survey pole (plans/rodless-pole.md): the TF-Luna on I2C1 beside
 * the BMP581, polled only while settings_rodless(); its readings in a short
 * median window (lidar_range.h) set the pole length in best_position(). */
static tfluna_t s_lidar;
static bool s_lidar_ok;
static lidar_range_t s_lidar_rng;
static tfluna_sample_t s_last_lidar;
static bool s_have_lidar;
static uint32_t s_lidar_hz; /* readings in the last status second */

static imu_sample_t s_last_imu;

/* The IMU core 1 runs on: the roof TM210, or the front unit's TM171 as its
 * backup (imu_source.h, imu_source_poll()). The TM171 also gives the
 * chassis tilt for the cab-roll ground point (front_imu.h). */
static imu_source_t s_isrc;
static front_imu_t s_fimu;
static um980_nav_t s_last_nav;
/* UTC from the PPS and the epochs, for the NTP server (plans/ntp-server.md). */
static gnss_time_t s_gtime;
#if !APP_NET_COPROC
static ntp_server_t s_ntp; /* split: the server is the coprocessor's (co_ntp.h) */
#endif
static bmp581_sample_t s_last_baro;
static bool s_have_nav;

/* Geoid undulation (ellipsoid minus geoid height) from the receiver's last
 * usable fix: the fallback outside the geoid grid (geoid.h). It changes by
 * centimetres over kilometres, so an old value is still good. */
static float s_undulation_m;
static bool s_have_undulation;

/* Geoid height N at a point: the grid in flash (SWEN17, so h_ell - N is
 * RH 2000), else the receiver's own model. False before any usable fix
 * outside the grid. */
static bool undulation_at(double lat_deg, double lon_deg, float *n_m, const char **model)
{
    if (geoid_height_m(&geoid_grid, lat_deg, lon_deg, n_m)) {
        *model = geoid_grid.name;
        return true;
    }
    if (s_have_undulation) {
        *n_m = s_undulation_m;
        *model = "receiver";
        return true;
    }
    return false;
}

/* Core 0 main-loop load (cpu_load.h); core 1's comes in nav_output_t. */
static cpu_load_t s_load0;
static cpu_load_result_t s_load0_res;
static float s_die_c; /* RP2350 die temperature, read with the status report */

/* IMU noise at rest, the statistic behind INSLIB's stillness variance gate
 * (ahrs_static_variance_update / REQ-NAV-013): the per-axis sample stddev
 * over a 0.2 s window, RMS over the three axes, for gyro and accel. Each
 * status period reports the min / mean / max over its windows and how many
 * windows were under the limits core 1 gives INSLIB. Diagnostic only. */
#define NOISE_WINDOW_US     200000u
#define NOISE_MIN_SAMPLES   8u
#define NOISE_GATE_GYR_DPS  APP_STILL_GYR_STDDEV_DPS
#define NOISE_GATE_ACC      APP_STILL_ACC_STDDEV_MPS2
typedef struct {
    float min, max, sum;
} noise_acc_t;
typedef struct {
    uint32_t n;            /* samples in the current window */
    uint64_t t0;
    float mean[6], m2[6];
    uint32_t windows, pass;
    noise_acc_t gyr_dps, acc;
} noise_t;
static noise_t s_noise;
typedef struct {
    uint32_t windows, pass;
    float gyr_dps[3], acc[3]; /* min, mean, max */
} noise_report_t;
static noise_report_t s_noise_rep;

static void noise_acc_add(noise_acc_t *a, float x, bool first)
{
    if (first || x < a->min) a->min = x;
    if (first || x > a->max) a->max = x;
    a->sum = first ? x : a->sum + x;
}

static void noise_push(const imu_sample_t *s)
{
    noise_t *z = &s_noise;
    const float x[6] = { s->gyr[0], s->gyr[1], s->gyr[2], s->acc[0], s->acc[1], s->acc[2] };
    if (s->gap) {
        z->n = 0; /* a lost sample would hide in the window */
    }
    if (z->n == 0) {
        for (int i = 0; i < 6; i++) {
            z->mean[i] = x[i];
            z->m2[i] = 0.0f;
        }
        z->t0 = s->t_us;
        z->n = 1;
        return;
    }
    z->n++;
    for (int i = 0; i < 6; i++) {
        float d = x[i] - z->mean[i];
        z->mean[i] += d / (float)z->n;
        z->m2[i] += d * (x[i] - z->mean[i]);
    }
    if (z->n < NOISE_MIN_SAMPLES || s->t_us - z->t0 < NOISE_WINDOW_US) {
        return;
    }
    float inv = 1.0f / (3.0f * (float)(z->n - 1u));
    float g = sqrtf((z->m2[0] + z->m2[1] + z->m2[2]) * inv) * (float)DEG;
    float a = sqrtf((z->m2[3] + z->m2[4] + z->m2[5]) * inv);
    bool first = z->windows == 0;
    noise_acc_add(&z->gyr_dps, g, first);
    noise_acc_add(&z->acc, a, first);
    z->windows++;
    if (g <= NOISE_GATE_GYR_DPS && a <= NOISE_GATE_ACC) {
        z->pass++;
    }
    z->n = 0;
}

/* Close the status period: keep its figures for the report, start anew. */
static void noise_roll(void)
{
    noise_t *z = &s_noise;
    noise_report_t *r = &s_noise_rep;
    r->windows = z->windows;
    r->pass = z->pass;
    if (z->windows > 0) {
        r->gyr_dps[0] = z->gyr_dps.min;
        r->gyr_dps[1] = z->gyr_dps.sum / (float)z->windows;
        r->gyr_dps[2] = z->gyr_dps.max;
        r->acc[0] = z->acc.min;
        r->acc[1] = z->acc.sum / (float)z->windows;
        r->acc[2] = z->acc.max;
    }
    z->windows = 0;
    z->pass = 0;
}

/* Magnetometer samples core 1 handed to INSLIB in the last status period.
 * INSLIB fuses only some of them (see mag_fusion_age_ms). */
static uint32_t s_mag_hz;

static void mag_roll(void)
{
    static uint32_t s_prev;
    nav_output_t o;
    nav_get_output(&o);
    s_mag_hz = o.n_mag - s_prev;
    s_prev = o.n_mag;
}

static const char *att_source_name(int s)
{
    switch (s) {
    case NAV_ATT_INS:  return "INS";
    case NAV_ATT_AHRS: return "AHRS (magnetometer)";
    case NAV_ATT_ARS:  return "ARS (gyro, relative yaw)";
    default:           return "none";
    }
}

/* Which north the AHRS yaw points at. */
static const char *mag_north_name(const nav_output_t *o)
{
    if (!o->mag_declination) return "magnetic (no position, no declination)";
    if (o->mag_on_magnetic_north) return "magnetic (declination waiting to re-frame)";
    return "true";
}

#if APP_WEB_BUILT
/* Why the pole's magnetometer trust gate withholds the magnetometer, in
 * words for the web pages. Empty when trusted. Core 0 only (snprintf). */
static void mag_reason(const pole_aid_status_t *p, char *out, size_t n)
{
    size_t k = 0;
    out[0] = '\0';
    if (p->mag_trusted) return;
    if (p->mag_blocks == 0) {
        snprintf(out, n, "waiting for a field model (GNSS position)");
        return;
    }
#define WHY(...) do { if (k) k += (size_t)snprintf(out + k, n - k, "; "); \
                      if (k < n) k += (size_t)snprintf(out + k, n - k, __VA_ARGS__); } while (0)
    if (p->mag_norm_err_pct > POLE_MAG_NORM_TOL * 100.0f) {
        WHY("field strength off %.0f%% (max %.0f%%)", (double)p->mag_norm_err_pct,
            (double)(POLE_MAG_NORM_TOL * 100.0f));
    }
    if (p->mag_dip_err_deg > POLE_MAG_DIP_TOL_DEG) {
        WHY("dip error %.1f deg (max %.0f deg)", (double)p->mag_dip_err_deg, (double)POLE_MAG_DIP_TOL_DEG);
    }
    if (p->mag_tilt_range_deg < POLE_MAG_TILT_RANGE_DEG && p->mag_yaw_range_deg < POLE_MAG_YAW_RANGE_DEG) {
        WHY("pole not tilted or turned enough (tilt %.1f deg, yaw %.0f deg; needs %.0f or %.0f deg)",
            (double)p->mag_tilt_range_deg, (double)p->mag_yaw_range_deg, (double)POLE_MAG_TILT_RANGE_DEG,
            (double)POLE_MAG_YAW_RANGE_DEG);
    }
    if (!isnan(p->mag_res_mean_deg) && (fabsf(p->mag_res_mean_deg) > POLE_MAG_RES_MEAN_MAX_DEG ||
                                        p->mag_res_sd_deg > POLE_MAG_RES_SD_MAX_DEG)) {
        WHY("heading vs INS off by %.1f +- %.1f deg", (double)p->mag_res_mean_deg, (double)p->mag_res_sd_deg);
    }
    if (k == 0) snprintf(out, n, "collecting samples");
#undef WHY
}
#endif

static float mag_field_ut(void)
{
    const float *m = s_last_imu.mag;
    return sqrtf(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
}

/* Dual-antenna heading: the baseline-length gate is in ins_glue.c
 * (plans/gnss-um98x-config.md, "VARIABLELENGTH and the mount"). */
static um980_heading_t s_last_hdg;
static bool s_have_hdg;

/* Settings in use (settings.h): loaded at boot, live fields replaced by a
 * save from the web page. s_boot_settings keeps what this boot started with,
 * for the fields that only apply after a reboot. */
static settings_t s_settings, s_boot_settings;

/* The settings as the field inputs (field_io) and the front unit (eth's
 * FLOW_MSG_UNIT_CFG) get them. On the survey pole, the platform in effect
 * since boot, optical flow and wheel pulses are always off, whatever is
 * saved; the cab roll centre is tractor-only in best_position(). */
static const settings_t *io_settings(const settings_t *s)
{
    static settings_t t;
    if (settings_platform(&s_boot_settings) != APP_PLATFORM_POLE) {
        return s;
    }
    t = *s;
    t.sensor_flow = 0;
    t.sensor_wheel = 0;
    return &t;
}

/* Ethernet's settings (on the split eth_link.c ignores them: the whole
 * settings go to the coprocessor, whose W5500 they configure). */
#define eth_settings io_settings

/* The front unit's settings (FLOW_MSG_UNIT_CFG), sent from the next second on. */
static void front_cfg_apply(const settings_t *s)
{
    flow_msg_unit_cfg_t c;
    settings_unit_cfg(s, 0, &c);
    front_link_set_unit_cfg(&c);
}
static bool s_settings_from_flash;

#if APP_WEB_BUILT
/* Wi-Fi and the web server run this boot: always in WEB_MODE=always, in
 * WEB_MODE=switch only when GPIO22 was pulled to GND at boot. */
static bool s_web_on;
/* lwIP runs this boot (the web server started): the network console
 * listens on it too. */
static bool s_lwip_up;
#endif

static void nav_params_from_settings(nav_params_t *p, const settings_t *s)
{
    nav_params_build(p, s, (int)settings_platform(&s_boot_settings), s_isrc.src);
}

/* The noise figures the background calibration weights its fits with: the
 * settings' (TM210), or APP_ISM330_* with the ISM330DHCX (nav_params.c). */
static void calib_psd(const settings_t *s)
{
    if (roof_imu_type() == IMU_TYPE_ISM330) {
        imu_calib_set_psd(APP_ISM330_GYR_PSD, APP_ISM330_ACC_PSD);
    } else {
        imu_calib_set_psd(s->gyr_psd, s->acc_psd);
    }
}

static bool baro_start(void)
{
    bmp581_config_t cfg;
    bmp581_default_config(&cfg);
    cfg.i2c = PIN_BMP581_I2C;
    cfg.sda_pin = PIN_BMP581_SDA;
    cfg.scl_pin = PIN_BMP581_SCL;
    cfg.baud_hz = BMP581_I2C_HZ;
    cfg.int_pin = PIN_BMP581_INT;

    int rc = bmp581_init(&s_baro, &cfg);
    if (rc != BMP581_OK) {
        printf("[bmp581] init failed: %s (%d), retrying\n", bmp581_strerror(rc), rc);
        return false;
    }
    printf("[bmp581] running at 0x%02x\n", s_baro.cfg.addr);
    return true;
}

/* The rodless pole's TF-Luna on I2C1. The bus is the BMP581's: set up (and
 * a held SDA clocked free) here only while the barometer isn't running (off,
 * or not found); while it runs, a held bus stalls it too, and its own
 * re-init recovers the bus. */
static bool lidar_start(void)
{
    tfluna_config_t cfg;
    tfluna_default_config(&cfg);
    cfg.i2c = PIN_TFLUNA_I2C;
    if (!s_baro_ok) {
        cfg.sda_pin = PIN_TFLUNA_SDA;
        cfg.scl_pin = PIN_TFLUNA_SCL;
    }
    cfg.baud_hz = TFLUNA_I2C_HZ;
    cfg.addr = TFLUNA_I2C_ADDR;
    cfg.rate_hz = APP_LIDAR_RATE_HZ;
    lidar_range_reset(&s_lidar_rng);
    /* tfluna_init() clears the counters: keep them across a lost and found
     * sensor, so the status rate (samples per second) never steps back and
     * the error counts add up. */
    const tfluna_stats_t keep = s_lidar.stats;
    int rc = tfluna_init(&s_lidar, &cfg);
    _Static_assert(sizeof keep % sizeof(uint32_t) == 0, "tfluna_stats_t: all uint32_t");
    for (size_t i = 0; i < sizeof keep / sizeof(uint32_t); i++) {
        ((uint32_t *)&s_lidar.stats)[i] += ((const uint32_t *)&keep)[i];
    }
    if (rc != TFLUNA_OK) {
        static int s_last_rc = 1;
        if (rc != s_last_rc) printf("[tfluna] init failed: %s (%d), retrying\n", tfluna_strerror(rc), rc);
        s_last_rc = rc;
        return false;
    }
    printf("[tfluna] running at 0x%02x, firmware %u.%u.%u, %u Hz\n", cfg.addr, s_lidar.version[0],
           s_lidar.version[1], s_lidar.version[2], (unsigned)cfg.rate_hz);
    return true;
}

static const char *model_name(void)
{
    return gnss_rx_model();
}

static const char *calib_id_name(imu_calib_id_t s)
{
    switch (s) {
    case IMU_CALIB_ID_OK:      return "ok";
    case IMU_CALIB_ID_UNKNOWN: return "unknown (not learning)";
    default:                   return "waiting for the IMU";
    }
}

static void print_mag_cal(const char *lbl, const mcal_cal_t *m)
{
    printf("      %s  M %.3f %.3f %.3f / %.3f %.3f %.3f / %.3f %.3f %.3f  hard iron %.1f %.1f %.1f uT"
           "  (sd M %.3f, b %.1f)",
           lbl, (double)m->m[0], (double)m->m[1], (double)m->m[2], (double)m->m[3], (double)m->m[4],
           (double)m->m[5], (double)m->m[6], (double)m->m[7], (double)m->m[8], (double)m->b[0],
           (double)m->b[1], (double)m->b[2], (double)m->sd_m, (double)m->sd_b_ut);
}

/* Learned gyro scale / misalignment (imu_calib.h, Phase 4). */
static void print_calib_gyr_m(const imu_calib_status_t *c)
{
    printf("CALIB gyrM  %s  rotations %lu (this boot %lu, too small %lu, %s)  turns %lu (this boot %lu%s)\n",
           c->gyr_m_applied ? "applied" : "identity", (unsigned long)c->n_rot, (unsigned long)c->rot_boot,
           (unsigned long)c->rot_small, c->rot_state ? c->rot_state : "", (unsigned long)c->n_turn,
           (unsigned long)c->turn_boot, c->turn_active ? ", in a turn segment" : "");
    if (c->n_rot + c->n_turn > 0) {
        const float *d = c->gyr_learned.dm, *e = c->gyr_learned.sd;
        printf("      learned dM  scale %.5f %.5f %.5f (sd %.5f %.5f %.5f)  mis xy %.3f yx %.3f deg"
               "  -> next boot changes %d of 9%s%s\n",
               (double)d[0], (double)d[4], (double)d[8], (double)e[0], (double)e[4], (double)e[8],
               (double)d[1] * DEG, (double)d[3] * DEG, c->gyr_taken, c->gyr_next_bad ? "  REJECTED: " : "",
               c->gyr_next_bad ? c->gyr_next_bad : "");
    }
}

/* Learned magnetometer calibration (imu_calib.h, Phase 3). */
static void print_calib_mag(const imu_calib_status_t *c)
{
    printf("CALIB mag   %s  %s\n", c->mag_applied ? "applied" : "not applied",
           c->mag_state ? c->mag_state : "");
    printf("      samples %lu/54 (this boot %lu, outliers %lu, dropped by the fit %lu)  coverage %.3f"
           "  reference %lu (this boot %lu, yaw from %s)\n",
           (unsigned long)c->mag_bins, (unsigned long)c->mag_groups_boot,
           (unsigned long)c->mag_outliers, (unsigned long)c->mag_dropped, (double)c->mag_coverage, (unsigned long)c->mag_n_ref,
           (unsigned long)c->mag_ref_boot, c->mag_ref_source ? c->mag_ref_source : "no GNSS heading");
    printf("      check    %s  (bad %d dirs %.0f s, good %d dirs %.0f s, heading bad %.0f good %.0f s)"
           "  periods %lu\n",
           c->mag_check ? c->mag_check : "", c->mag_chk.bad_dirs, (double)c->mag_chk.bad_s,
           c->mag_chk.good_dirs, (double)c->mag_chk.good_s, (double)c->mag_chk.hdg_bad_s,
           (double)c->mag_chk.hdg_good_s, (unsigned long)c->mag_periods);
    if (c->mag_applied) {
        print_mag_cal("in use ", &c->mag_use);
        printf("\n");
    }
    if (c->mag_solved) {
        print_mag_cal("learned", &c->mag_learned);
        printf("  F %.1f uT  rms %.2f -> %.2f uT, dip rms %.2f (%d)%s%s\n", (double)c->mag_ell.field_ut,
               (double)c->mag_ell.rms_before, (double)c->mag_ell.rms_after,
               (double)c->mag_ell.rms_dip_ut, c->mag_ell.n_down,
               c->mag_learned_bad ? "  REJECTED: " : "", c->mag_learned_bad ? c->mag_learned_bad : "");
    }
}

/* Learned pole axis (pole_mount.h); nothing off the pole. */
static void print_calib_pole(void)
{
    pole_mount_status_t p;
    pole_mount_status(&p);
    if (!p.active) return;
    printf("CALIB pole  %s, %s  record %lu  episodes %lu (this boot %lu, dropped %lu)  twist %.0f deg\n",
           p.applied ? "learned axis" : "body down axis", p.hold ? "hold" : "auto", (unsigned long)p.rec_seq,
           (unsigned long)p.stats.n_ep, (unsigned long)p.ep_boot, (unsigned long)p.ep_rejected,
           (double)p.stats.twist_deg);
    if (p.applied) {
        printf("      in use   tilt %.2f deg toward %.0f deg\n", (double)p.use_tilt_deg, (double)p.use_azim_deg);
    }
    if (p.stats.n_ep > 0 && p.learned.ok) {
        const pm_result_t *r = &p.learned;
        printf("      learned  tilt %.2f deg (sd %.2f) toward %.0f deg  length %.3f +- %.3f m vs set %.3f m%s"
               "  rms %.3f m  next boot: %s%s%s\n",
               (double)r->tilt_deg, (double)r->tilt_sd_deg, (double)r->azim_deg, (double)r->len_m,
               (double)r->len_sd_m, (double)p.ant_height_m, p.len_differs ? " (CHECK the antenna height)" : "",
               (double)r->rms_m, p.next_boot, p.accept_why ? "; not yet: " : "", p.accept_why ? p.accept_why : "");
    }
    if (p.last_rms_m >= 0.0f) {
        printf("      last episode %s: rms %.3f m  twist %.0f deg\n", p.last_added ? "added" : "dropped",
               (double)p.last_rms_m, (double)p.last_twist_deg);
    }
}

/* Learned gyro bias vs temperature (imu_calib.h). */
static void print_calib(void)
{
    imu_calib_status_t c;
    imu_calib_status(&c);
    printf("CALIB gyro  %s  record %lu  id %s  chunks %lu (this boot %lu, unsaved %lu, skipped "
           "att %lu temp %lu)%s\n",
           c.applied ? "applied" : "not applied", (unsigned long)c.rec_seq, calib_id_name(c.id_state),
           (unsigned long)c.stats.n_chunks, (unsigned long)c.chunks_boot, (unsigned long)c.unsaved,
           (unsigned long)c.skip_att, (unsigned long)c.skip_temp,
           c.still ? "  (still)" : "");
    if (c.applied) {
        printf("      in use   b0 %.4f %.4f %.4f deg/s  k %.5f %.5f %.5f deg/s/C\n",
               (double)c.use.b0[0] * DEG, (double)c.use.b0[1] * DEG, (double)c.use.b0[2] * DEG,
               (double)c.use.k[0] * DEG, (double)c.use.k[1] * DEG, (double)c.use.k[2] * DEG);
    }
    if (c.stats.n_chunks > 0) {
        printf("      learned  b0 %.4f %.4f %.4f deg/s (sd %.4f)  k %.5f %.5f %.5f deg/s/C (sd %.5f)%s"
               "  T %.1f..%.1f C  %.0f s still%s%s\n",
               (double)c.learned.b0[0] * DEG, (double)c.learned.b0[1] * DEG,
               (double)c.learned.b0[2] * DEG, (double)c.learned.sd_b0 * DEG,
               (double)c.learned.k[0] * DEG, (double)c.learned.k[1] * DEG,
               (double)c.learned.k[2] * DEG, (double)c.learned.sd_k * DEG,
               c.k_off ? " (slope off for this IMU)" : c.learned.k_fitted ? "" : " (not fitted: span too small)",
               (double)c.stats.t_min_c, (double)c.stats.t_max_c, (double)c.stats.still_s,
               c.learned_bad ? "  REJECTED: " : "", c.learned_bad ? c.learned_bad : "");
    }
    printf("CALIB acc   %s  poses %lu/30 (this boot %lu, kept old %lu)  coverage %.3f of 0.333"
           "  not-rest windows %lu\n",
           c.acc_applied ? "applied" : "not applied", (unsigned long)c.acc_poses,
           (unsigned long)c.poses_boot, (unsigned long)c.poses_kept_old, (double)c.acc_coverage,
           (unsigned long)c.windows_not_rest);
    print_calib_mag(&c);
    print_calib_gyr_m(&c);
    print_calib_pole();
    const acal_result_t *ar[2] = { c.acc_applied ? &c.acc_use : NULL,
                                   c.acc_poses > 0 ? &c.acc_learned : NULL };
    const char *lbl[2] = { "in use ", "learned" };
    for (int k = 0; k < 2; k++) {
        if (!ar[k]) {
            continue;
        }
        const float *q = ar[k]->p;
        const float *e = ar[k]->sd;
        printf("      %s  scale %.4f %.4f %.4f (sd z %.4f)  mis %.3f %.3f %.3f deg (sd xy %.3f)"
               "  bias %.4f %.4f %.4f m/s2 (sd z %.4f)  rms %.4f -> %.4f%s%s\n",
               lbl[k], (double)q[ACAL_SX], (double)q[ACAL_SY], (double)q[ACAL_SZ],
               (double)e[ACAL_SZ], (double)q[ACAL_MXY] * DEG, (double)q[ACAL_MXZ] * DEG,
               (double)q[ACAL_MYZ] * DEG, (double)e[ACAL_MXY] * DEG, (double)q[ACAL_BX],
               (double)q[ACAL_BY], (double)q[ACAL_BZ], (double)e[ACAL_BZ],
               (double)ar[k]->rms_before, (double)ar[k]->rms_after,
               k == 1 && c.acc_learned_bad ? "  REJECTED: " : "",
               k == 1 && c.acc_learned_bad ? c.acc_learned_bad : "");
    }
}

/* now - t, 0 if t is later: the caller's now may be from before the
 * output or the epoch was taken. */
static uint64_t age_us(uint64_t now, uint64_t t) { return t > now ? 0 : now - t; }

/* The position the outputs use (position.h). */
static void best_position(const nav_output_t *o, uint64_t now, best_pos_t *b)
{
    const position_in_t in = { &s_settings, (int)settings_platform(&s_boot_settings), &s_last_nav,
                               &s_lidar_rng, s_lidar_ok, &s_fimu };
    position_best(&in, o, now, b);
}

/* The position outputs, all from one paogi_fix_t (paogi_fill()):
 *  - at 10 Hz: $PAOGI (paogi.h, plans/ethernet-w5500-agopenweb.md for the
 *    field rules) on the USB port on the tractor platform and over Ethernet
 *    (eth.h) while the W5500 is fitted and its link is up; GGA, RMC and GST
 *    to SW Maps on Bluetooth;
 *  - the NMEA stream at settings_t.nmea_rate_hz (up to 50 Hz): GGA, RMC and
 *    GST on USB in NMEA mode and over Ethernet (settings_t.nmea_eth).
 * Each goes out when core 1 publishes and its period is up, or on its own
 * timer while core 1 doesn't, so the receiver-only fallback keeps the rate.
 * Core 1 publishes at 10 Hz unless the NMEA stream runs faster
 * (nav_set_publish_period()). */
#define OUT_10HZ_US        100000u
#define OUT_FALLBACK_US    150000u  /* no publish for this long: the timers send */
#define PAOGI_DR_AFTER_US  1000000u /* INS with no fresh GNSS epoch: quality 6 */

/* Core 1's publish period in use (nav_set_publish_period()). */
static uint32_t s_pub_us = NAV_PUBLISH_PERIOD_US;

/* True, and *last = t, when an output with this period is due at t (a
 * publish time, or now on the fallback timer). Up to half a publish early
 * counts, so an output whose period is n publishes takes every n-th one
 * whatever the jitter. */
static bool out_due(uint64_t *last, uint64_t t, uint32_t period_us, uint32_t early_us)
{
    if (*last != 0 && t > *last && t - *last + early_us < period_us) return false;
    if (*last != 0 && t <= *last) return false;
    *last = t;
    return true;
}

/* RTCM to the receiver's COM1, one source at a time (rtcm_src.h), from
 * Ethernet (eth.h) and Bluetooth (bt/bt_nus.h). */
static rtcm_src_t s_rtcm_src;

static eth_rtcm_result_t rtcm_offer(unsigned src, const uint8_t *frame, size_t len)
{
    if (!rtcm_src_accept(&s_rtcm_src, src, time_us_64())) {
        return ETH_RTCM_NOT_SELECTED;
    }
    if (!gnss_rx_send_rtcm(frame, len)) return ETH_RTCM_REFUSED;
    log_rec_rtcm_in(time_us_64(), src, frame, (uint32_t)len);
    return ETH_RTCM_FORWARDED;
}

static eth_rtcm_result_t rtcm_from_eth(const uint8_t *frame, size_t len)
{
    return rtcm_offer(RTCM_SRC_ETH, frame, len);
}

static eth_rtcm_result_t rtcm_from_usb(const uint8_t *frame, size_t len)
{
    return rtcm_offer(RTCM_SRC_USB, frame, len);
}

#if APP_NTRIP_BUILT
static bool s_ntrip_on; /* the client was started (lwIP runs) */

static eth_rtcm_result_t rtcm_from_ntrip(const uint8_t *frame, size_t len)
{
    return rtcm_offer(RTCM_SRC_NTRIP, frame, len);
}
#endif

/* Raw UART bytes into LOG_RAW_IMU / LOG_RAW_GNSS (the SD log): what the
 * parsers read from the DMA ring this pass, taken from the ring after them,
 * so the bytes are recorded exactly once and in order. A flush, baud change
 * or lapped ring (rx_resets) skips the span. */
typedef struct {
    uint32_t rd, resets;
} raw_tap_t;
static raw_tap_t s_tap_imu, s_tap_gnss;

static void raw_tap(uart_dma_t *u, raw_tap_t *tp, unsigned type)
{
    uint32_t rd = u->rx_rd;
    if (u->rx_resets != tp->resets || !log_rec_wants(type)) {
        tp->resets = u->rx_resets;
        tp->rd = rd;
        return;
    }
    const uint64_t t = u->rx_snap_us;
    if (rd < tp->rd) { /* wrapped */
        log_rec_raw(type, t, &u->rx_buf[tp->rd], u->rx_mask + 1u - tp->rd);
        tp->rd = 0;
    }
    log_rec_raw(type, t, &u->rx_buf[tp->rd], rd - tp->rd);
    tp->rd = rd;
}

/* The ISM330DHCX's FIFO reads into LOG_RAW_IMU: the read's start time and
 * its 7-byte words (84 bytes, one record). firmware/tools/field_log.py
 * writes them to raw_imu.bin, ism330_to_imu_csv.py turns that into imu.csv. */
static void raw_ism330(uint64_t t_us, const uint8_t *words, uint32_t n)
{
    if (log_rec_wants(LOG_RAW_IMU)) {
        log_rec_raw(LOG_RAW_IMU, t_us, words, n);
    }
}

/* CONFIG records at the start of each SD file (sd_log.h): who wrote the log
 * and with which settings. */
static void sd_config_records(log_sink_t *sink)
{
    char t[512];
    char fw[32];
    const char *fws = gnss_rx_firmware(fw, sizeof fw);
    int n = snprintf(t, sizeof t,
                     "fw=%s\nfw_date=%s\nboard=%s\nplatform=%s\nsys_hz=%lu\ngnss_model=%s\ngnss_firmware=%s\n"
                     "gnss_antenna=%s\nimu=%s\nimu_freq_fine=%d\nsettings_version=%u\n",
                     app_fw_version, app_fw_date, APP_BOARD_NAME,
                     settings_platform_name(settings_platform(&s_boot_settings)),
                     (unsigned long)clock_get_hz(clk_sys), model_name() ? model_name() : "",
                     fws ? fws : "", gnss_rx_dual() ? "dual" : "single", roof_imu_name(),
                     roof_imu_ism330() ? ism330dhcx_stats(roof_imu_ism330())->freq_fine : 0,
                     (unsigned)SETTINGS_VERSION);
    if (n > 0) log_rec_config(sink, LOG_CFG_TEXT, (const uint8_t *)t, (uint32_t)(n < (int)sizeof t ? n : (int)sizeof t - 1));
    uint8_t b[2u + sizeof(settings_t)];
    const uint16_t v = SETTINGS_VERSION;
    memcpy(b, &v, 2);
    /* Logs leave the unit: no passwords in them. */
    static settings_t pub;
    settings_public(&s_settings, &pub);
    memcpy(&b[2], &pub, sizeof pub);
    log_rec_config(sink, LOG_CFG_SETTINGS, b, sizeof b);
}

/* File times on the card from the GNSS time (FAT layout, local = UTC). */
static uint32_t sd_fattime(void)
{
    gnss_time_utc_t u;
    uint64_t now = time_us_64();
    if (gnss_time_utc(&s_gtime, now, now, &u) == GNSS_TIME_NONE) return 0;
    time_t unix_s = (time_t)(u.ntp_s - 2208988800u);
    struct tm tm;
    if (gmtime_r(&unix_s, &tm) == NULL || tm.tm_year < 80) return 0;
    return ((uint32_t)(tm.tm_year - 80) << 25) | ((uint32_t)(tm.tm_mon + 1) << 21) | ((uint32_t)tm.tm_mday << 16) |
           ((uint32_t)tm.tm_hour << 11) | ((uint32_t)tm.tm_min << 5) | ((uint32_t)tm.tm_sec / 2u);
}

static void sd_apply(const settings_t *s)
{
    sd_log_config_t c = {
        .on = s->sd_log != 0,
        .raw_imu = s->sd_raw_imu != 0,
        .raw_gnss = s->sd_raw_gnss != 0,
        .rtcm = s->sd_rtcm != 0,
        .file_mib = s->sd_file_mib,
    };
    sd_log_configure(&c);
    gnss_rx_set_obs(s->gnss_raw_obs_hz);
}

/* Bluetooth runs this boot: a Pico 2 W on the survey pole (the platform in
 * effect since boot) whose radio started. */
static bool s_bt_on;

/* NMEA on the USB port (settings_t.nmea_usb), any platform. The USB
 * command "nmea on|off" overrides it until the next save or reboot
 * (usb_log.h). */
static void usb_nmea_apply(const settings_t *s)
{
    usb_log_set_nmea(s->nmea_usb != 0);
}

/* Where NMEA goes this pass: SW Maps on Bluetooth with a subscribed phone
 * (10 Hz), the NMEA stream on USB in NMEA mode (not while the log is on). */
static bool nmea_to_bt(void)
{
#if APP_BT_BUILT
    return s_bt_on && bt_subscribed();
#else
    return false;
#endif
}
static bool nmea_to_usb(void)
{
    return usb_log_nmea_on() && !usb_log_on();
}

#if APP_BT_BUILT
/* The receiver's GSA / GSV to Bluetooth at low priority (bt_nus.h): dropped
 * first when the link falls behind, and a GSV group whole or not at all
 * from its first part on (a skyplot from half a group is wrong). */
static void bt_pass_line(const char *b, size_t n)
{
    static bool s_gsv_skip;
    static char s_gsv_talker[2];
    bool gsv = n > 12 && memcmp(&b[3], "GSV,", 4) == 0;
    if (!gsv) {
        bt_send_low(b, n, false);
        return;
    }
    /* $ttGSV,<total>,<num>,... */
    const char *num = memchr(&b[7], ',', n - 7);
    bool first = num != NULL && num[1] == '1' && num[2] == ',';
    if (first || memcmp(s_gsv_talker, &b[1], 2) != 0) {
        memcpy(s_gsv_talker, &b[1], 2);
        s_gsv_skip = !bt_send_low(b, n, false);
    } else if (!bt_send_low(b, n, s_gsv_skip)) {
        s_gsv_skip = true;
    }
}
#endif

/* The receiver's own GSA / GSV (1 Hz, um980.h), for SW Maps' skyplot (and
 * any other NMEA reader on USB). */
static void gnss_nmea_line(const char *line, size_t len)
{
    bool bt = nmea_to_bt(), usb = nmea_to_usb();
    if (!bt && !usb) return;
    char b[UM980_LINE_MAX + 2];
    if (len > UM980_LINE_MAX) return;
    memcpy(b, line, len);
    b[len] = '\r';
    b[len + 1] = '\n';
#if APP_BT_BUILT
    if (bt) bt_pass_line(b, len + 2);
#endif
    if (usb) usb_log_nmea(b, len + 2);
}

#if APP_BT_BUILT
static eth_rtcm_result_t rtcm_from_bt(const uint8_t *frame, size_t len)
{
    return rtcm_offer(RTCM_SRC_BT, frame, len);
}
#endif

static bool     s_paogi_on;     /* on USB: tractor platform in effect since boot */
static double   s_paogi_gyr[3]; /* corrected gyro summed since the last sentence */
static uint32_t s_paogi_gyr_n;

static void paogi_gyro(const float g[3])
{
    if (!s_paogi_on && !s_settings.eth_fitted && !APP_NET_COPROC) return;
    for (int i = 0; i < 3; i++) s_paogi_gyr[i] += g[i];
    s_paogi_gyr_n++;
}

/* The receiver's position type on the GGA quality scale. PPP counts as a
 * single fix: its accuracy while converging is not known from the type. */
static int gga_quality(uint32_t pos_type)
{
    switch (pos_type) {
    case UM980_TYPE_NONE:           return 0;
    case UM980_TYPE_PSRDIFF:
    case UM980_TYPE_SBAS:           return 2;
    case UM980_TYPE_L1_FLOAT:
    case UM980_TYPE_IONOFREE_FLOAT:
    case UM980_TYPE_NARROW_FLOAT:   return 5;
    case UM980_TYPE_L1_INT:
    case UM980_TYPE_WIDE_INT:
    case UM980_TYPE_NARROW_INT:     return 4;
    default:                        return 1;
    }
}

/* The output fields for now from core 1's output o. take_gyro: the
 * $PAOGI yaw rate, from the gyro summed since the last $PAOGI (the sums
 * restart); else no yaw rate, and the sums are left alone. Returns whether
 * the position is the INS's. */
static bool out_fix(const nav_output_t *o, uint64_t now, bool take_gyro, paogi_fix_t *f)
{
    best_pos_t bp;
    best_position(o, now, &bp);
    bool ins = bp.source[0] == 'i';

    /* The inputs; the field rules are in paogi_fill() (host-tested). */
    paogi_in_t in;
    memset(&in, 0, sizeof in);
    in.have_pos = bp.source[0] != 'n';
    in.pos_from_ins = ins;
    /* The ground point when there is one, else the antenna (paogi.h). */
    in.lat_deg = bp.ground ? bp.lat_deg : bp.ant_lat_deg;
    in.lon_deg = bp.ground ? bp.lon_deg : bp.ant_lon_deg;
    in.h_ell_m = bp.ground ? bp.h_ell_m : bp.ant_h_ell_m;
    in.have_undulation = s_have_undulation;
    in.undulation_m = s_undulation_m;
    /* 1-sigma for GST: the filter's, with the tilt's share at the pole tip
     * (the antenna height times the pole axis' 1-sigma), or the receiver's. */
    if (ins && o->pos_sd_valid) {
        in.have_sd = true;
        in.sd_n_m = o->pos_sd_ned[0];
        in.sd_e_m = o->pos_sd_ned[1];
        in.sd_d_m = o->pos_sd_ned[2];
    } else if (!ins && bp.source[0] == 'g') {
        in.have_sd = true;
        in.sd_n_m = s_last_nav.sd_lat_m;
        in.sd_e_m = s_last_nav.sd_lon_m;
        in.sd_d_m = s_last_nav.sd_hgt_m;
    }
    if (in.have_sd && bp.ground) {
        /* The ground point's own share, whichever source the antenna came
         * from: the antenna height times the pole axis' 1-sigma, and
         * rodless the range's error, mostly along the (near vertical) pole
         * axis. */
        if (bp.tilted && bp.axis_sd_deg > 0.0f) {
            float t = bp.ant_height_m * bp.axis_sd_deg * 0.017453293f;
            in.sd_n_m = sqrtf(in.sd_n_m * in.sd_n_m + t * t);
            in.sd_e_m = sqrtf(in.sd_e_m * in.sd_e_m + t * t);
        }
        if (bp.rodless) in.sd_d_m = sqrtf(in.sd_d_m * in.sd_d_m + bp.range_sd_m * bp.range_sd_m);
    }

    in.have_nav = s_have_nav;
    if (s_have_nav) {
        in.week = s_last_nav.week;
        in.tow_ms = s_last_nav.tow_ms;
        in.leap_s = s_last_nav.leap_s;
        in.ins_dt_ms = ((int64_t)o->t_us - (int64_t)s_last_nav.t_valid_us) / 1000;
        in.sats = s_last_nav.n_used;
        in.rx_quality = gga_quality(s_last_nav.pos_type);
        in.diff_age_s = s_last_nav.diff_age_s;
    }
    in.gnss_fresh = s_have_nav && s_last_nav.pos_usable && age_us(now, s_last_nav.t_valid_us) < PAOGI_DR_AFTER_US;
    gnss_rx_stats_t gs_s;
    gnss_rx_stats(&gs_s);
    const gnss_rx_stats_t *gs = &gs_s;
    in.hdop_valid = gs->dop_valid;
    in.hdop = gs->hdop;

    in.ins_vel_valid = o->vel_valid;
    in.vel_n_mps = o->vel_ned[0];
    in.vel_e_mps = o->vel_ned[1];
    in.rx_speed_valid = s_have_nav && s_last_nav.vel_usable && age_us(now, s_last_nav.t_valid_us) < POS_GNSS_FRESH_US;
    in.rx_speed_mps = (float)s_last_nav.hor_speed_mps;
    in.rx_track_deg = (float)s_last_nav.track_deg;

    bool out_live = o->t_us != 0 && age_us(now, o->t_us) < POS_OUT_FRESH_US && o->imu_age_ms >= 0 &&
                    o->imu_age_ms < POS_IMU_FRESH_MS;
    in.att_valid = out_live && o->rpy_valid;
    in.roll_rad = o->rpy_rad[0];
    in.pitch_rad = o->rpy_rad[1];
    in.yaw_rad = o->rpy_rad[2];
    in.heading_ok = o->att_source == NAV_ATT_INS &&
                    (o->mode == NAV_SUITE_MODE_FULL || o->mode == NAV_SUITE_MODE_COASTING);
    in.yaw_sd_deg = o->rpy_sd_valid ? (float)(o->rpy_sd_rad[2] * DEG) : -1.0f;
    in.heading_max_sd_deg = APP_PAOGI_HEADING_MAX_SD_DEG;

    for (int i = 0; i < 3; i++) in.gyr_bias[i] = o->gyr_bias[i];
    in.bias_valid = o->bias_valid;
    if (take_gyro) {
        in.gyr_n = s_paogi_gyr_n;
        for (int i = 0; i < 3; i++) in.gyr_sum[i] = s_paogi_gyr[i];
        s_paogi_gyr[0] = s_paogi_gyr[1] = s_paogi_gyr[2] = 0.0;
        s_paogi_gyr_n = 0;
    }

    paogi_fill(&in, f);
    return ins;
}

/* One epoch's GGA, RMC and GST into buf; returns the bytes (each sentence
 * with CR LF), lens[] each sentence's. */
static size_t nmea_epoch(const paogi_fix_t *f, char *buf, size_t cap, size_t lens[3])
{
    size_t (*const k_fmt[3])(const paogi_fix_t *, char *, size_t) = { nmea_out_gga, nmea_out_rmc, nmea_out_gst };
    size_t n = 0;
    for (int i = 0; i < 3; i++) {
        lens[i] = k_fmt[i](f, buf + n, cap - n);
        n += lens[i];
    }
    return n;
}

/* The UDP broadcasts ($PAOGI, the NMEA stream): the W5500, and with the
 * network coprocessor its Wi-Fi and its W5500 (svc_link.h), sent once. */
#if APP_NET_COPROC
static bool udp_up(void) { return eth_up() || svc_link_udp_up(); }
static void udp_paogi(const char *line, size_t n) { svc_link_udp_send((uint16_t)APP_ETH_PAOGI_PORT, line, n); }
static void udp_nmea(const char *buf, size_t n, uint16_t port) { svc_link_udp_send(port, buf, n); }
#else
#define udp_up    eth_up
#define udp_paogi eth_send_paogi
#define udp_nmea  eth_send_nmea
#endif

/* The 10 Hz outputs: $PAOGI to USB and Ethernet, SW Maps' NMEA to
 * Bluetooth. */
static void out_10hz(const paogi_fix_t *f, bool usb, bool eth, bool bt)
{
    if (usb || eth) {
        char line[PAOGI_MAX];
        size_t n = paogi_format(f, line, sizeof line);
        if (n > 0) {
            if (usb) printf("%s", line);
            if (eth) udp_paogi(line, n);
        }
    }
#if APP_BT_BUILT
    if (bt) {
        char buf[3 * NMEA_OUT_MAX];
        size_t lens[3];
        nmea_epoch(f, buf, sizeof buf, lens);
        for (size_t i = 0, at = 0; i < 3; at += lens[i], i++) {
            if (lens[i] > 0) bt_send(buf + at, lens[i]);
        }
    }
#else
    (void)bt;
#endif
}

/* The NMEA stream: USB in NMEA mode, one sentence at a time; Ethernet,
 * the epoch in one datagram. */
static void out_nmea(const paogi_fix_t *f, bool usb, bool eth)
{
    char buf[3 * NMEA_OUT_MAX];
    size_t lens[3];
    size_t n = nmea_epoch(f, buf, sizeof buf, lens);
    if (n == 0) return;
    if (usb) {
        for (size_t i = 0, at = 0; i < 3; at += lens[i], i++) {
            if (lens[i] > 0) usb_log_nmea(buf + at, lens[i]);
        }
    }
    if (eth) udp_nmea(buf, n, s_settings.nmea_eth_port);
}

/* The NMEA stream's rate this pass, and core 1's publish period to match:
 * faster than 10 Hz only while the stream has somewhere to go. */
static uint32_t nmea_period_us(bool nusb, bool neth)
{
    unsigned rate = settings_nmea_rate_ok(s_settings.nmea_rate_hz) ? s_settings.nmea_rate_hz : 10u;
    uint32_t period = 1000000u / rate;
    uint32_t pub = (nusb || neth) && period < NAV_PUBLISH_PERIOD_US ? period : NAV_PUBLISH_PERIOD_US;
    if (pub != s_pub_us) {
        s_pub_us = pub;
        nav_set_publish_period(pub);
    }
    return period;
}

/* Called every pass: decides which outputs are due. */
static bool output_poll(uint64_t now)
{
    static bool     s_init;
    static uint32_t s_seq;
    static uint64_t s_last_pub_us, s_last_10hz, s_last_nmea, s_nmea_utc_ms = UINT64_MAX;
    uint32_t seq = nav_output_seq();
    bool published = seq != s_seq;
    if (!s_init) {
        s_init = true;
        s_seq = seq;
        s_last_pub_us = now;
        return false;
    }
    if (published) {
        s_seq = seq;
        s_last_pub_us = now;
    }
    if (!published && now - s_last_pub_us < OUT_FALLBACK_US) return false;

    /* USB: held by 'paogi off', the log mode and NMEA mode. Ethernet:
     * neither. */
    bool usb = s_paogi_on && !usb_log_on() && !usb_log_nmea_on() && paogi_enabled();
    bool eth = udp_up();
    bool bt = nmea_to_bt();
    bool nusb = nmea_to_usb();
    bool neth = eth && s_settings.nmea_eth != 0;
    uint32_t nmea_us = nmea_period_us(nusb, neth);

    nav_output_t o;
    nav_get_output(&o);
    /* Due by core 1's publish times, which are free of this loop's jitter;
     * on the fallback timer by now. */
    uint64_t t = published && o.t_us != 0 ? o.t_us : now;
    uint32_t early = published ? s_pub_us / 2u : 0u;
    bool d10 = out_due(&s_last_10hz, t, OUT_10HZ_US, early);
    bool dn = out_due(&s_last_nmea, t, nmea_us, early);
    if (d10 && !usb && !eth && !bt) {
        /* Held: drop the gyro sums, or the first sentence after the hold
         * would carry the mean yaw rate of the whole hold. */
        s_paogi_gyr[0] = s_paogi_gyr[1] = s_paogi_gyr[2] = 0.0;
        s_paogi_gyr_n = 0;
        d10 = false;
    }
    dn = dn && (nusb || neth);
    if (!d10 && !dn) return false;

    paogi_fix_t f;
    bool ins = out_fix(&o, now, d10, &f);
    if (d10) out_10hz(&f, usb, eth, bt);
    if (dn) {
        /* The receiver's position (INSLIB not running) is new only once
         * per GNSS epoch: the stream sends each epoch once, not again at
         * its own rate. */
        bool same = !ins && f.time_valid && f.utc_ms == s_nmea_utc_ms;
        if (!same) out_nmea(&f, nusb, neth);
        s_nmea_utc_ms = !ins && f.time_valid ? f.utc_ms : UINT64_MAX;
    }
    return true;
}

/* Survey-pole aiding (pole_aid.h): one or two lines, nothing when off. */
static void print_pole(const pole_aid_status_t *p)
{
    if (!p->active) return;
    printf("POLE  %s  tip err %.3f m/s2  tip speed ", p->planted ? (p->latched ? "planted, tip held" : "planted")
                                                                  : "moving",
           (double)p->tip_err_ms2);
    if (p->tip_speed_ms < 0.0f) {
        printf("- (no INS)");
    } else {
        printf("%.2f m/s", (double)p->tip_speed_ms);
    }
    printf("  plants %lu  tip fusions %lu  yaw fits %lu (rejected %lu)\n", (unsigned long)p->plants,
           (unsigned long)p->tip_fusions, (unsigned long)p->yaw_fits, (unsigned long)p->yaw_rejects);
    if (p->fit_skipped) {
        printf("      last fit skipped, too little sway: n %u  spread %.3f m\n", p->fit_n,
               (double)p->fit_spread_m);
    } else if (p->fit_n > 0) {
        printf("      last fit %s: dpsi %.1f deg  sd %.1f  n %u  spread %.3f m  rms %.3f m  scale %.3f\n",
               p->fit_ok ? "used" : "rejected", (double)p->fit_dpsi_deg, (double)p->fit_sd_deg, p->fit_n,
               (double)p->fit_spread_m, (double)p->fit_rms_m, (double)p->fit_scale);
    }
    printf("      mag %s  |B| err %.1f %%  dip err %.1f deg  tilt range %.1f  yaw range %.0f deg",
           p->mag_trusted ? "trusted" : "withheld", (double)p->mag_norm_err_pct, (double)p->mag_dip_err_deg,
           (double)p->mag_tilt_range_deg, (double)p->mag_yaw_range_deg);
    if (!isnan(p->mag_res_mean_deg)) {
        printf("  vs INS %.1f +- %.1f deg", (double)p->mag_res_mean_deg, (double)p->mag_res_sd_deg);
    }
    printf("\n");
}

/* The ETH line of the status report: nothing while Ethernet is not fitted. */
static void print_eth(uint64_t now)
{
    eth_status_t e;
    eth_get_status(&e, now);
    if (e.state == ETH_OFF) return;
    printf("ETH   %-15s %u.%u.%u.%u", eth_state_name(e.state), e.ip[0], e.ip[1], e.ip[2], e.ip[3]);
    if (e.state == ETH_UP) printf("  %s", e.mbps100 ? "100M" : "10M");
    printf("  paogi %lu (err %lu)", (unsigned long)e.paogi_sent, (unsigned long)e.paogi_errors);
    if (e.nmea_sent || e.nmea_errors) {
        printf("  nmea %lu (err %lu)", (unsigned long)e.nmea_sent, (unsigned long)e.nmea_errors);
    }
    printf("  rtcm %lu frames", (unsigned long)e.rtcm_frames);
    if (e.rtcm_frames || e.rtcm_crc_errors) {
        printf(" (crc %lu, other source %lu, refused %lu, last %u, %ld ms ago from %u.%u.%u.%u)",
               (unsigned long)e.rtcm_crc_errors, (unsigned long)e.rtcm_dropped,
               (unsigned long)e.rtcm_refused, e.rtcm_last_type,
               (long)e.rtcm_age_ms, e.rtcm_src_ip[0], e.rtcm_src_ip[1], e.rtcm_src_ip[2], e.rtcm_src_ip[3]);
    }
    printf("\n");
#if APP_ETH_LWIP
    {
        eth_netif_stats_t ns;
        eth_netif_get_stats(&ns);
        printf("      lwIP on MACRAW: rx %lu frames (dropped %lu)  tx %lu (errors %lu)  queue full %lu\n",
               (unsigned long)ns.rx_frames, (unsigned long)ns.rx_dropped, (unsigned long)ns.tx_frames,
               (unsigned long)ns.tx_errors, (unsigned long)e.rx_queue_full);
    }
#endif
}

/* The BT line: nothing while Bluetooth is off. */
static void print_bt(uint64_t now)
{
#if APP_BT_BUILT
    if (!s_bt_on) return;
    bt_status_t b;
    bt_get_status(&b, now);
    printf("BT    %-15s %s", b.subscribed ? "NMEA on" : b.connected ? "connected" : "advertising", b.name);
    if (b.connected) printf("  MTU %u", (unsigned)b.mtu);
    printf("  nmea %lu (dropped %lu)  gsa/gsv %lu (dropped %lu)  late dropped %lu  rtcm %lu frames",
           (unsigned long)b.tx_lines, (unsigned long)b.tx_dropped, (unsigned long)b.tx_low_lines,
           (unsigned long)b.tx_low_dropped, (unsigned long)b.tx_trimmed, (unsigned long)b.rtcm_frames);
    if (b.rtcm_frames || b.rtcm_crc_errors || b.rx_overflow) {
        printf(" (crc %lu, other source %lu, refused %lu, overflow %lu B, last %u, %ld ms ago)",
               (unsigned long)b.rtcm_crc_errors, (unsigned long)b.rtcm_dropped, (unsigned long)b.rtcm_refused,
               (unsigned long)b.rx_overflow, b.rtcm_last_type, (long)b.rtcm_age_ms);
    }
    printf("\n");
#else
    (void)now;
#endif
}

/* The USB line: NMEA mode and RTCM read from the port, once there is any.
 * (In NMEA mode this text itself doesn't go out on USB; /status.json has it.) */
static void print_usb(uint64_t now)
{
    usb_log_status_t u;
    usb_log_status(&u, now);
    if (!u.nmea_on && u.rtcm_frames == 0 && u.rtcm_crc_errors == 0) return;
    printf("USB   NMEA %-10s lines %lu (dropped %lu)  rtcm %lu frames", u.nmea_on ? "on" : "off",
           (unsigned long)u.nmea_lines, (unsigned long)u.nmea_dropped, (unsigned long)u.rtcm_frames);
    if (u.rtcm_frames || u.rtcm_crc_errors) {
        printf(" (crc %lu, other source %lu, refused %lu, last %u, %ld ms ago)", (unsigned long)u.rtcm_crc_errors,
               (unsigned long)u.rtcm_dropped, (unsigned long)u.rtcm_refused, u.rtcm_last_type, (long)u.rtcm_age_ms);
    }
    printf("\n");
}

/* The NET line: the network console (net_console.h), while it is on. */
static void print_net(uint64_t now)
{
    net_console_status_t c;
    net_console_status(&c, now);
    if (!c.enabled) return;
    usb_log_net_status_t u;
    usb_log_net_status(&u);
    printf("NET   console TCP %u (%s%s%s)", (unsigned)c.port, c.lwip ? "lwip" : "",
           c.lwip && c.w5500 ? "+" : "", c.w5500 ? "w5500" : c.lwip ? "" : "not listening");
    if (c.connected) {
        printf("  client %u.%u.%u.%u on %s %lu s  %lu B/s", c.peer[0], c.peer[1], c.peer[2], c.peer[3], c.via,
               (unsigned long)c.connected_s, (unsigned long)c.out_per_s);
    } else {
        printf("  no client");
    }
    printf("  clients %lu (replaced %lu)  skipped %lu B in %lu  text dropped %lu", (unsigned long)c.clients,
           (unsigned long)c.replaced, (unsigned long)u.stream_skipped_bytes, (unsigned long)u.stream_skipped_units,
           (unsigned long)u.text_dropped);
    if (u.rtcm_frames || u.rtcm_crc_errors) {
        printf("  rtcm %lu (crc %lu, fwd %lu)", (unsigned long)u.rtcm_frames, (unsigned long)u.rtcm_crc_errors,
               (unsigned long)u.rtcm_forwarded);
    }
    printf("\n");
}

#if APP_UPLOAD
static void print_upload(void)
{
    upload_view_t v;
    upload_view(&v);
    if (strcmp(v.s.state, "off") == 0) return;
    printf("UPL   %-15s %s  %lu of %lu files left, %lu KiB  %lu B/s  sent %lu KiB in %lu files  losses %lu", v.s.state, v.net,
           (unsigned long)v.s.files_left, (unsigned long)v.files, (unsigned long)(v.s.bytes_left / 1024u),
           (unsigned long)v.s.rate_now, (unsigned long)(v.s.bytes_sent / 1024u), (unsigned long)v.s.files_done,
           (unsigned long)v.s.losses);
    if (v.s.error[0]) printf(" (%s)", v.s.error);
    printf("\n");
}
#endif

/* The SD line: the SD card log (sd_log.h), while it is on or has an error. */
static void print_sd(void)
{
    sd_log_status_t d;
    sd_log_status(&d);
    if (strcmp(d.state, "off") == 0 && d.errors == 0) return;
    printf("SD    %-15s", d.state);
    if (d.card) printf(" %lu MiB %s", (unsigned long)d.card_mib, d.fs);
    if (d.file_num) {
        printf("  LOG%05lu %lu/%lu MiB  %lu B/s  free %lu MiB", (unsigned long)d.file_num,
               (unsigned long)(d.file_used_kib / 1024u), (unsigned long)d.file_mib, (unsigned long)d.bytes_per_s,
               (unsigned long)d.free_mib);
    }
    printf("  ring %lu/%lu  busy max %lu us  fs max %lu us  dropped %lu B  errors %lu",
           (unsigned long)d.ring_max, (unsigned long)d.ring_size, (unsigned long)d.busy_max_us,
           (unsigned long)d.fs_step_max_us, (unsigned long)d.dropped_bytes, (unsigned long)d.errors);
    if (d.last_error[0] && strcmp(d.last_error, d.state) != 0) printf(" (%s)", d.last_error);
    printf("\n");
}

/* The FRONT line: the front camera unit on Ethernet or Wi-Fi, or the beacon
 * while there is none. */
static void print_front(uint64_t now)
{
    front_link_status_t f;
    front_link_get_status(&f, now);
    if (f.via == FRONT_VIA_NONE) {
        if (f.beacons) {
            printf("FRONT none yet, %lu beacons sent", (unsigned long)f.beacons);
            if (f.rejected) printf(" (%lu bad datagrams)", (unsigned long)f.rejected);
            printf("\n");
        }
        return;
    }
    printf("FRONT %u.%u.%u.%u:%u on %s  %lu datagrams (%lu bad, %lu from another sender), %ld ms ago",
           f.ip[0], f.ip[1], f.ip[2], f.ip[3], f.port, front_via_name(f.via), (unsigned long)f.datagrams,
           (unsigned long)f.rejected, (unsigned long)f.other, (long)f.age_ms);
    if (f.adoptions > 1) printf("  (unit %lu since boot)", (unsigned long)f.adoptions);
    printf("\n      clock sync %s", f.sync_valid ? "valid" : "not valid");
    if (f.sync_used) {
        printf("  offset %.0f us  drift %+.1f ppm  rtt min %lu us  rms %.0f us (%lu used)", f.sync_offset_us,
               (double)f.sync_drift_ppm, (unsigned long)f.sync_rtt_min_us, (double)f.sync_resid_us,
               (unsigned long)f.sync_used);
    }
    printf("  req %lu  replies %lu  lost %lu  restarts %lu", (unsigned long)f.sync_requests,
           (unsigned long)f.sync_replies, (unsigned long)f.sync_timeouts, (unsigned long)f.sync_resets);
    if (f.sync_send_errors) printf("  send errors %lu", (unsigned long)f.sync_send_errors);
    printf("  settings sent %lu\n", (unsigned long)f.unit_cfg_sent);
}

/* The RTCM line: which source feeds the receiver. Nothing until a frame came. */
/* The time model's PPS input: the last edge, before each epoch. */
static void gtime_pps(void)
{
    uint64_t t = 0;
    uint32_t n = port_pps_read(&t);
    gnss_time_pps(&s_gtime, n, t);
}

/* The NTP lines: UTC from the PPS (gnss_time.h) and the server's counters.
 * Nothing before the first PPS edge or request. */
static void print_ntp(uint64_t now)
{
#if APP_NET_COPROC
    link_ntp_status_t c;
    if (svc_link_ntp_status(&c, now) && (c.edges || c.requests)) {
        /* The server is the coprocessor's, on its own PPS input. */
        printf("NTP   coprocessor %-8s edges %lu  epochs paired %lu / %lu  anchors %lu  steps %lu",
               gnss_time_state_name((gnss_time_state_t)c.state), (unsigned long)c.edges,
               (unsigned long)c.matched, (unsigned long)c.epochs, (unsigned long)c.anchors,
               (unsigned long)c.steps);
        if (c.have_rate) printf("  crystal %+.2f ppm", (double)c.rate_ppb / 1000.0);
        if (c.state != GNSS_TIME_NONE) printf("  disp %lu us", (unsigned long)c.disp_us);
        printf("\n      server %s: requests %lu  replies %lu  unsynced %lu  bad %lu  kisses %lu  capped %lu"
               "  wifi %lu (queue full %lu, send errors %lu)\n",
               c.server_on ? "on" : "off", (unsigned long)c.requests, (unsigned long)c.replies,
               (unsigned long)c.unsynced, (unsigned long)c.bad, (unsigned long)c.kisses,
               (unsigned long)c.capped, (unsigned long)c.datagrams, (unsigned long)c.queue_full,
               (unsigned long)c.send_errors);
    }
#endif
    gnss_time_status_t t;
    gnss_time_status(&s_gtime, now, &t);
#if APP_NET_COPROC
    if (t.edges == 0) return;
#else
    if (t.edges == 0 && s_ntp.requests == 0) return;
#endif
    printf("NTP   %-8s edges %lu (%ld ms ago, run %lu, breaks %lu)", gnss_time_state_name(t.state),
           (unsigned long)t.edges, (long)t.edge_age_ms, (unsigned long)t.run_intervals,
           (unsigned long)t.run_breaks);
    if (t.have_rate) printf("  crystal %+.2f ppm", (double)t.rate_ppm);
    printf("  anchors %lu  pps-only %lu s  steps %lu", (unsigned long)t.anchors, (unsigned long)t.pps_only_s,
           (unsigned long)t.steps);
    if (t.leap_rx >= 0) {
        printf("  leap rx %ld", (long)t.leap_rx);
        if (t.leap_mismatch) printf(" (leap mismatch %lu)", (unsigned long)t.leap_mismatch);
    }
    gnss_time_utc_t u;
    if (gnss_time_utc(&s_gtime, now, now, &u) != GNSS_TIME_NONE) {
        uint32_t sod = (uint32_t)(u.ntp_s % 86400u);
        uint32_t us = (uint32_t)(((uint64_t)u.ntp_frac * 1000000u) >> 32);
        printf("  week %lu  utc %02lu:%02lu:%02lu.%06lu  disp %lu us", (unsigned long)t.gps_week,
               (unsigned long)(sod / 3600u), (unsigned long)(sod / 60u % 60u), (unsigned long)(sod % 60u),
               (unsigned long)us, (unsigned long)u.disp_us);
    }
    printf("\n");
#if !APP_NET_COPROC
    const ntp_server_t *n = &s_ntp;
    if (n->requests) {
        printf("      server %s: requests %lu  replies %lu  unsynced %lu  bad %lu  kisses %lu  capped %lu",
               n->enabled ? "on" : "off", (unsigned long)n->requests, (unsigned long)n->replies,
               (unsigned long)n->unsynced, (unsigned long)n->bad, (unsigned long)n->kisses,
               (unsigned long)n->capped);
        if (n->off) printf("  dropped while off %lu", (unsigned long)n->off);
#if APP_FRONT_WIFI
        ntp_wifi_stats_t ws;
        ntp_wifi_get_stats(&ws);
        printf("  wifi %lu (queue full %lu, send errors %lu)", (unsigned long)ws.datagrams,
               (unsigned long)ws.queue_full, (unsigned long)ws.send_errors);
#endif
        eth_status_t e;
        eth_get_status(&e, now);
        if (e.state != ETH_OFF) {
            printf("  eth %lu (INTn-timed %lu, send errors %lu)", (unsigned long)e.ntp_datagrams,
                   (unsigned long)e.ntp_int_stamps, (unsigned long)e.ntp_send_errors);
        }
        printf("\n");
    }
#endif
}

static void print_rtcm(uint64_t now)
{
    const rtcm_src_t *r = &s_rtcm_src;
    bool any = false;
    for (int k = 0; k < RTCM_SRC_N; k++) any |= r->s[k].t_last != 0;
    if (!any) return;
    int a = rtcm_src_active(r, now);
    gnss_rx_stats_t gs_s;
    gnss_rx_stats(&gs_s);
    const gnss_rx_stats_t *gs = &gs_s;
    printf("RTCM  %-15s mode %s", a < 0 ? "none" : rtcm_src_name(a), rtcm_src_mode_name(r->mode));
    for (int k = 0; k < RTCM_SRC_N; k++) {
        if (r->s[k].t_last == 0) continue;
        printf("  %s %lu (dropped %lu, %lu ms ago)", rtcm_src_name(k), (unsigned long)r->s[k].frames,
               (unsigned long)r->s[k].dropped, (unsigned long)((now - r->s[k].t_last) / 1000u));
    }
    printf("  to COM1 %lu (refused %lu)\n", (unsigned long)gs->rtcm_frames, (unsigned long)gs->rtcm_dropped);
}

static void print_status(uint64_t now, uint32_t baro_hz)
{
    gnss_rx_stats_t gs_s;
    gnss_rx_stats(&gs_s);
    const gnss_rx_stats_t *gs = &gs_s;
    const bmp581_stats_t *bs = bmp581_stats(&s_baro);
    nav_output_t o;

    nav_get_output(&o);

    printf("\n--- t=%.1f s ---\n", (double)now * 1e-6);

#if APP_WEB_BUILT && !APP_BOARD_HAS_WIFI && !APP_NET_COPROC
    {
        /* Plain Pico 2: the pages are on the W5500 (the ETH line below). */
        web_info_t wi;
        web_get_info(&wi);
        printf("WEB   on Ethernet: http://%u.%u.%u.%u/ (http://%s.local/)  busy %lu\n", s_settings.eth_ip[0],
               s_settings.eth_ip[1], s_settings.eth_ip[2], s_settings.eth_ip[3], APP_WEB_HOSTNAME,
               (unsigned long)wi.http_busy);
    }
#elif APP_WEB_BUILT
    web_info_t wi;
    web_get_info(&wi);
    const uint8_t *ip = (const uint8_t *)&wi.ip;
    if (!s_web_on) {
        printf("WIFI  off             (web-mode switch open at boot)\n");
    } else {
    printf("WIFI  %-15s %s", web_state_name(wi.state), web_ssid());
    if (wi.state == WEB_WIFI_UP) {
        printf("  http://%u.%u.%u.%u/  %ld dBm", ip[0], ip[1], ip[2], ip[3], (long)wi.rssi_dbm);
    } else if (wi.state == WEB_WIFI_AP) {
        printf("  http://%u.%u.%u.%u/  clients %lu", ip[0], ip[1], ip[2], ip[3],
               (unsigned long)wi.ap_clients);
    } else if (wi.state == WEB_WIFI_WAIT_RETRY) {
        printf("  retry in %lu s", (unsigned long)wi.retry_in_s);
    }
    printf("  joins %lu  drops %lu\n", (unsigned long)wi.joins, (unsigned long)wi.drops);
    }
#if APP_NET_COPROC
    {
        web_link_status_t ls;
        web_link_get_status(&ls, now);
        printf("LINK  %-15s co %s%s  sessions %lu resets %lu  docs %lu posts %lu (co timeouts %lu)  "
               "crc %lu retx %lu\n",
               ls.up ? "up" : "down", ls.co_fw[0] ? ls.co_fw : "-",
               (ls.up && !ls.proto_match) ? " PROTOCOL MISMATCH" : "", (unsigned long)ls.sessions,
               (unsigned long)ls.co_resets, (unsigned long)ls.docs_sent, (unsigned long)ls.posts,
               (unsigned long)ls.co_post_timeouts, (unsigned long)ls.rx_crc_err,
               (unsigned long)ls.tx_retx_frames);
    }
#endif
#endif
    print_eth(now);
    print_bt(now);
    print_usb(now);
    print_net(now);
    print_sd();
#if APP_UPLOAD
    print_upload();
#endif
    print_front(now);
    print_rtcm(now);
#if APP_NTRIP_BUILT
    if (s_ntrip_on) ntrip_client_print(now);
#endif
    print_ntp(now);

    printf("IMU   %-15s %4lu Hz  %s %lu  gaps %lu  ", roof_imu_state_name(), (unsigned long)roof_imu_rate_hz(),
           roof_imu_type() == IMU_TYPE_ISM330 ? "i2c err" : "crc", (unsigned long)roof_imu_errors(),
           (unsigned long)roof_imu_gaps());
    if (roof_imu_tm210()) {
        const tm210_stats_t *is = tm210_stats(roof_imu_tm210());
        if (is->status_valid) {
            printf("%.1f C  qos %u  status %lu Hz", (double)is->temperature_c, is->qos,
                   (unsigned long)is->status_rate_hz);
        }
    } else if (roof_imu_ism330()) {
        const ism330dhcx_t *im = roof_imu_ism330();
        const ism330dhcx_stats_t *st = ism330dhcx_stats(im);
        if (im->dec.temp_valid) printf("%.1f C  ", (double)im->dec.temperature_c);
        printf("ISM330DHCX %.1f Hz  overruns %lu  read max %lu us  unpaired %lu  steps %lu",
               (double)st->odr_hz, (unsigned long)st->overruns, (unsigned long)st->read_us_max,
               (unsigned long)im->dec.st.unpaired, (unsigned long)im->dec.st.time_steps);
    }
    if (roof_imu_error()) {
        printf("  [%s]", roof_imu_error());
    }
    printf("\n");
    if (roof_imu_running()) {
        printf("      acc %7.3f %7.3f %7.3f m/s2   gyr %7.4f %7.4f %7.4f rad/s\n",
               (double)s_last_imu.acc[0], (double)s_last_imu.acc[1], (double)s_last_imu.acc[2],
               (double)s_last_imu.gyr[0], (double)s_last_imu.gyr[1], (double)s_last_imu.gyr[2]);
        const noise_report_t *r = &s_noise_rep;
        if (r->windows > 0) {
            printf("      noise 0.2 s  gyr %.3f/%.3f/%.3f deg/s  acc %.3f/%.3f/%.3f m/s2"
                   "  (min/mean/max)  still %lu/%lu\n",
                   (double)r->gyr_dps[0], (double)r->gyr_dps[1], (double)r->gyr_dps[2],
                   (double)r->acc[0], (double)r->acc[1], (double)r->acc[2],
                   (unsigned long)r->pass, (unsigned long)r->windows);
        }
    }
    {
        const front_imu_stats_t *fs = &s_fimu.st;
        float r, p;
        const uint64_t tnow = time_us_64();
        if (fs->batches || s_isrc.src != IMU_SRC_ROOF) {
            printf("      source %s (switches %lu)  front TM171: %lu batches, %lu samples, lost %lu, unit gaps %lu,"
                   " synced %lu, %s",
                   s_isrc.src == IMU_SRC_FRONT ? "FRONT TM171" : "roof", (unsigned long)s_isrc.switches,
                   (unsigned long)fs->batches, (unsigned long)fs->samples, (unsigned long)fs->lost,
                   (unsigned long)fs->unit_gaps, (unsigned long)fs->synced,
                   front_imu_fresh(&s_fimu, tnow, APP_FRONT_IMU_FRESH_MS * 1000u) ? "live" : "not live");
            if (front_imu_tilt(&s_fimu, tnow, 500000u, &r, &p)) {
                printf(", chassis roll %+.2f pitch %+.2f deg", (double)r * DEG, (double)p * DEG);
            }
            printf("\n");
        }
    }
    print_calib();

    printf("GNSS  %-15s %4lu Hz  crc %lu  pps %lu", gnss_rx_state_name(),
           (unsigned long)gs->nav_rate_hz, (unsigned long)gs->crc_errors,
           (unsigned long)gs->pps_edges);
    if (model_name() != NULL) {
        char fw[32];
        const char *fws = gnss_rx_firmware(fw, sizeof fw);
        printf("  %s %s", model_name(), fws ? fws : "");
        printf("  %s antenna", gnss_rx_dual() ? "dual" : "single");
        if (gnss_rx_port() != 0) printf("  on its COM%u", gnss_rx_port());
    }
    if (gnss_rx_error() != NULL) {
        printf("  [%s]", gnss_rx_error());
    }
    printf("\n");
    if (gnss_rx_dual_refused()) {
        printf("      warning: dual antenna is set, but a %s is fitted: running single\n", model_name());
    }
    if (gnss_rx_dual() && s_have_hdg) {
        glue_heading_stats_t hs;
        glue_heading_stats(&hs);
        printf("      heading %.2f deg  sd %.2f  pitch %.2f  %s  baseline %.3f m (median %.3f)"
               "  used %lu  gated %lu\n",
               (double)s_last_hdg.heading_deg, (double)s_last_hdg.sd_heading_deg,
               (double)s_last_hdg.pitch_deg, glue_fix_name(s_last_hdg.pos_type),
               (double)s_last_hdg.length_m, (double)hs.median_m, (unsigned long)hs.used,
               (unsigned long)hs.gated);
    }
    if (s_have_nav) {
        printf("      %s  sv %u/%u  hdop %.1f  age %.1f s  time %s\n", glue_fix_name(s_last_nav.pos_type),
               s_last_nav.n_used, s_last_nav.n_tracked, gs->dop_valid ? (double)gs->hdop : 0.0,
               (double)s_last_nav.diff_age_s, s_last_nav.t_from_pps ? "pps" : "arrival");
        if (s_last_nav.pos_usable) {
            printf("      lat %.8f  lon %.8f  h %.3f m  sd %.3f %.3f %.3f m\n", s_last_nav.lat_deg,
                   s_last_nav.lon_deg, s_last_nav.hgt_msl_m + (double)s_last_nav.undulation_m,
                   (double)s_last_nav.sd_lat_m, (double)s_last_nav.sd_lon_m,
                   (double)s_last_nav.sd_hgt_m);
        }
    }

    if (!s_settings.sensor_baro) {
        printf("BARO  off (settings)\n");
    } else if (s_baro_ok) {
        printf("BARO  run             %4lu Hz  i2c errors %lu  reinits %lu  %.1f Pa  %.1f C\n",
               (unsigned long)baro_hz, (unsigned long)bs->i2c_errors, (unsigned long)bs->reinits,
               (double)s_last_baro.pressure_pa, (double)s_last_baro.temperature_c);
    } else {
        printf("BARO  not found\n");
    }

    if (settings_rodless(&s_settings, settings_platform(&s_boot_settings))) {
        const tfluna_stats_t *ls = &s_lidar.stats;
        lidar_range_out_t lr;
        bool ok = s_lidar_ok && lidar_range_get(&s_lidar_rng, now, &lr);
        if (!s_lidar_ok) {
            printf("LIDAR not found (TF-Luna on I2C1 at 0x%02x; rodless: no position)\n", TFLUNA_I2C_ADDR);
        } else {
            printf("LIDAR %-15s %4lu Hz  range %.2f m sd %.3f (%d/%d good)  last %s %.2f m amp %u"
                   "  weak %lu  overload %lu  out of range %lu  i2c errors %lu  settings refused %lu  reinits %lu\n",
                   ok ? "run" : "no range", (unsigned long)s_lidar_hz, ok ? (double)lr.range_m : 0.0,
                   ok ? (double)lr.sd_m : 0.0, lr.n_ok, lr.n,
                   s_have_lidar ? tfluna_status_name(s_last_lidar.status) : "-", (double)s_last_lidar.range_m,
                   (unsigned)s_last_lidar.amp, (unsigned long)ls->low_amp, (unsigned long)ls->overload,
                   (unsigned long)ls->out_of_range, (unsigned long)ls->i2c_errors,
                   (unsigned long)ls->config_errors, (unsigned long)ls->reinits);
        }
    }

    field_io_print_status();

    const cpu_load_result_t *c0 = &s_load0_res, *c1 = &o.load;
    for (int k = 0; k < 2; k++) {
        const cpu_load_result_t *c = k ? c1 : c0;
        printf("%s core%d %5.1f %%  loop max %lu us  idle pass %lu ns (min %lu)  passes/s idle %lu work %lu\n",
               k ? "     " : "CPU  ", k, (double)c->load_permille / 10.0, (unsigned long)c->max_pass_us,
               (unsigned long)c->idle_pass_ns, (unsigned long)c->idle_min_ns,
               (unsigned long)c->idle_per_s, (unsigned long)c->work_per_s);
    }
    printf("      die %.1f C (on-chip sensor, uncalibrated)\n", (double)s_die_c);
    {
        mem_stats_t m;
        mem_stats_get(&m);
        printf("MEM   heap %lu B used now, peak %lu of %lu (%lu never taken)  core 0 stack %lu B (reserved %lu, room %lu)\n",
               (unsigned long)m.heap_used, (unsigned long)m.heap_peak, (unsigned long)m.heap_size,
               (unsigned long)m.heap_free, (unsigned long)m.stack0_used,
               (unsigned long)m.stack0_reserved, (unsigned long)m.stack0_size);
    }

    if (o.t_us == 0) {
        printf("NAV   starting\n");
    } else {
        nav_drops_t d;
        nav_queue_drops(&d);
        printf("NAV   %-15s %s  update mean %lu us, max %lu us  stack %lu/%lu B\n",
               nav_mode_name(o.mode), o.dual ? "dual" : "single", (unsigned long)o.update_us_mean,
               (unsigned long)o.update_us_max, (unsigned long)nav_stack_used(),
               (unsigned long)nav_stack_size());
        if (o.imu_age_ms < 0 || o.imu_age_ms >= POS_IMU_FRESH_MS) {
            printf("      IMU: NO DATA %s, filter stopped (IMU losses %lu, epochs without IMU %lu)\n",
                   o.imu_age_ms < 0 ? "yet" : "for a while", (unsigned long)o.n_imu_loss,
                   (unsigned long)o.n_stall_epochs);
            if (o.imu_age_ms >= 0) printf("      last IMU sample %ld ms ago\n", (long)o.imu_age_ms);
        } else if (o.n_imu_loss) {
            printf("      IMU losses so far %lu (filter stopped each time and re-initialised)\n",
                   (unsigned long)o.n_imu_loss);
        }
        printf("      queue drops: imu %lu  gnss %lu  baro %lu  speed %lu\n", (unsigned long)d.imu,
               (unsigned long)d.gnss, (unsigned long)d.baro, (unsigned long)d.speed);
        if (o.rpy_valid) {
            printf("      roll %7.2f  pitch %7.2f  yaw %7.2f deg%s\n", (double)o.rpy_rad[0] * DEG,
                   (double)o.rpy_rad[1] * DEG, (double)o.rpy_rad[2] * DEG,
                   o.zaru_active ? "  (standing still)" : "");
            if (o.rpy_sd_valid) {
                printf("      1-sigma roll %.2f  pitch %.2f  yaw %.2f deg\n", (double)o.rpy_sd_rad[0] * DEG,
                       (double)o.rpy_sd_rad[1] * DEG, (double)o.rpy_sd_rad[2] * DEG);
            }
        }
        printf("      attitude from %s\n", att_source_name(o.att_source));
        printf("MAG   AHRS %-3s  samples %3lu Hz  |B| %.1f uT  ", o.ahrs_valid ? "run" : "off",
               (unsigned long)s_mag_hz, (double)mag_field_ut());
        if (o.mag_fusion_age_ms < 0) {
            printf("no fusion yet");
        } else {
            printf("last fusion %ld ms ago", (long)o.mag_fusion_age_ms);
        }
        printf("  north %s\n", mag_north_name(&o));
        if (imu_calib_mag_withheld()) {
            printf("      withheld: re-learning the magnetometer calibration after a move (calib.html)\n");
        }
        print_pole(&o.pole);
        if (o.pos_valid) {
            printf("      lat %.8f  lon %.8f  h %.3f m\n", o.llh[0] * DEG, o.llh[1] * DEG, o.llh[2]);
        }
        if (o.vel_valid) {
            printf("      vel N %.3f  E %.3f  D %.3f m/s\n", (double)o.vel_ned[0],
                   (double)o.vel_ned[1], (double)o.vel_ned[2]);
        }
        if (o.height_valid) {
            printf("      height above start %.2f m\n", (double)o.height_m);
        }
        if (o.bias_valid) {
            printf("      gyro bias %.5f %.5f %.5f rad/s   acc bias %.4f %.4f %.4f m/s2\n",
                   (double)o.gyr_bias[0], (double)o.gyr_bias[1], (double)o.gyr_bias[2],
                   (double)o.acc_bias[0], (double)o.acc_bias[1], (double)o.acc_bias[2]);
        }
        printf("      epochs: imu %lu  gnss %lu (late %lu)  yaw %lu  baro %lu (late %lu)  speed flow %lu wheel %lu"
               " (late %lu, fused %lu)\n",
               (unsigned long)o.n_updates, (unsigned long)o.n_gnss, (unsigned long)o.n_gnss_late,
               (unsigned long)o.n_yaw, (unsigned long)o.n_baro, (unsigned long)o.n_baro_late,
               (unsigned long)o.n_speed[NAV_SPEED_FLOW], (unsigned long)o.n_speed[NAV_SPEED_WHEEL],
               (unsigned long)o.n_speed_late, (unsigned long)o.n_speed_used);
        printf("      rx ring overflows: imu %lu  gnss %lu\n",
               (unsigned long)s_imu_port.rx_overflows, (unsigned long)s_gnss_port.rx_overflows);
    }

    best_pos_t bp;
    best_position(&o, now, &bp);
    if (bp.source[0] == 'n' && bp.hold) {
        printf("POS   none (rodless: %s; the antenna is at lat %.8f  lon %.8f  h %.3f m)\n", bp.hold,
               bp.ant_lat_deg, bp.ant_lon_deg, bp.ant_h_ell_m);
    } else if (bp.source[0] == 'n') {
        printf("POS   none (no filter solution, no recent receiver fix)\n");
    } else {
        printf("POS   from %s%s%s%s  lat %.8f  lon %.8f  h %.3f m (ellipsoid)\n",
               bp.source[0] == 'i' ? "the filter" : "the receiver", bp.fix ? " (" : "", bp.fix ? bp.fix : "",
               bp.fix ? ", filter down)" : "", bp.lat_deg, bp.lon_deg, bp.h_ell_m);
        float n;
        const char *model;
        if (undulation_at(bp.lat_deg, bp.lon_deg, &n, &model)) {
            printf("      h %.3f m above the geoid (%s)\n", bp.h_ell_m - (double)n, model);
        }
        if (bp.ground) {
            printf("      ground point %.3f m below the antenna%s, %s", (double)bp.ant_height_m,
                   bp.rodless ? " (lidar)" : "", bp.tilted ? "along the body down axis" : "straight down");
            if (bp.axis_sd_deg >= 0.0f) {
                printf(" (tilt %.1f deg, axis sd %.2f deg, gate %.1f)", (double)bp.tilt_deg,
                       (double)bp.axis_sd_deg, (double)APP_GROUND_TILT_MAX_SD_DEG);
            } else {
                printf(" (no INS attitude)");
            }
            if (bp.cab) {
                printf(", cab roll centre %.2f m, chassis roll %+.2f pitch %+.2f deg",
                       (double)s_settings.cab_roll_centre_m, (double)bp.chassis_roll_deg, (double)bp.chassis_pitch_deg);
            }
            printf("\n      antenna lat %.8f  lon %.8f  h %.3f m\n", bp.ant_lat_deg, bp.ant_lon_deg, bp.ant_h_ell_m);
        }
    }
}

#if APP_WEB_BUILT
static void jw_vec3(jw_t *w, const char *key, const float *v, int decimals)
{
    jw_arr(w, key);
    for (int i = 0; i < 3; i++) {
        jw_num(w, NULL, (double)v[i], decimals);
    }
    jw_end(w, ']');
}

/* h_geoid_m and geoid_model beside an ellipsoid height; nothing while no
 * geoid height is known there. */
static void jw_geoid(jw_t *w, double lat_deg, double lon_deg, double h_ell_m)
{
    float n;
    const char *model;
    if (!undulation_at(lat_deg, lon_deg, &n, &model)) return;
    jw_num(w, "h_geoid_m", h_ell_m - (double)n, 3);
    jw_str(w, "geoid_model", model);
}

/* "pole" in /status.json; nothing when the aiding is off. Short keys: the
 * document has to stay under WEB_DOC_MAX. */
static void jw_pole(jw_t *w, const pole_aid_status_t *p)
{
    if (!p->active) return;
    jw_obj(w, "pole");
    jw_str(w, "state", p->planted ? (p->latched ? "held" : "planted") : "moving");
    jw_num(w, "tip_err", (double)p->tip_err_ms2, 3);
    jw_num(w, "tip_speed", (double)p->tip_speed_ms, 2);
    jw_int(w, "plants", p->plants);
    jw_int(w, "tip_fusions", p->tip_fusions);
    jw_int(w, "yaw_fits", p->yaw_fits);
    jw_int(w, "yaw_rejects", p->yaw_rejects);
    if (p->fit_n > 0) {
        jw_obj(w, "fit");
        jw_str(w, "result", p->fit_skipped ? "skipped" : (p->fit_ok ? "used" : "rejected"));
        jw_int(w, "n", p->fit_n);
        jw_num(w, "spread", (double)p->fit_spread_m, 3);
        if (!p->fit_skipped) {
            jw_num(w, "dpsi", (double)p->fit_dpsi_deg, 1);
            jw_num(w, "sd", (double)p->fit_sd_deg, 1);
            jw_num(w, "rms", (double)p->fit_rms_m, 3);
        }
        jw_end(w, '}');
    }
    jw_obj(w, "mag");
    jw_bool(w, "trusted", p->mag_trusted);
    jw_num(w, "norm_err_pct", (double)p->mag_norm_err_pct, 1);
    jw_num(w, "dip_err", (double)p->mag_dip_err_deg, 1);
    jw_num(w, "tilt_range", (double)p->mag_tilt_range_deg, 1);
    if (!isnan(p->mag_res_mean_deg)) {
        jw_num(w, "res", (double)p->mag_res_mean_deg, 1);
        jw_num(w, "res_sd", (double)p->mag_res_sd_deg, 1);
    }
    jw_end(w, '}');
    jw_end(w, '}');
}

static void jw_load(jw_t *w, const char *key, const cpu_load_result_t *r)
{
    jw_obj(w, key);
    jw_num(w, "load_pct", (double)r->load_permille / 10.0, 1);
    jw_int(w, "loop_max_us", r->max_pass_us);
    jw_int(w, "idle_pass_ns", r->idle_pass_ns);
    jw_int(w, "idle_min_ns", r->idle_min_ns);
    jw_int(w, "idle_passes_per_s", r->idle_per_s);
    jw_int(w, "work_passes_per_s", r->work_per_s);
    jw_end(w, '}');
}

/* The same data as print_status(), as JSON for /status.json. */
static uint32_t s_status_baro_hz; /* the last second's, for the status lines and JSON */

static void publish_status_json(uint64_t now, uint32_t baro_hz)
{
    if (!web_doc_begin(WEB_DOC_STATUS)) {
        return; /* not now: built again through status_source() */
    }
    char *const buf = web_json_scratch(); /* shared: web.h */
    gnss_rx_stats_t gs_s;
    gnss_rx_stats(&gs_s);
    const gnss_rx_stats_t *gs = &gs_s;
    const bmp581_stats_t *bs = bmp581_stats(&s_baro);
    nav_output_t o;
    web_info_t wi;
    jw_t w;

    nav_get_output(&o);
    web_get_info(&wi);
    jw_init(&w, buf, WEB_DOC_MAX);
    jw_obj(&w, NULL);
    jw_str(&w, "fw", app_fw_version);
    jw_str(&w, "fw_date", app_fw_date);
    jw_str(&w, "board", APP_BOARD_NAME);
    /* Wi-Fi and Bluetooth on this board or through the coprocessor: the
     * config page shows their settings by this, not by the board name. */
    jw_bool(&w, "unit_wifi", APP_UNIT_HAS_WIFI);
    jw_str(&w, "reset", reset_reason());
#if APP_OTA
    ota_json(&w);
#endif
    jw_int(&w, "uptime_s", (long long)(now / 1000000u));
    /* In effect since boot (the phone view orders its cards by it). */
    jw_str(&w, "platform", settings_platform_name(settings_platform(&s_boot_settings)));

    char ip[16];
    const uint8_t *b = (const uint8_t *)&wi.ip;
    snprintf(ip, sizeof ip, "%u.%u.%u.%u", b[0], b[1], b[2], b[3]);
    jw_obj(&w, "wifi");
    jw_str(&w, "state", web_state_name(wi.state));
    jw_str(&w, "ssid", web_ssid());
    jw_str(&w, "ip", ip);
    if (wi.state == WEB_WIFI_AP) {
        jw_int(&w, "ap_clients", wi.ap_clients);
    } else if (wi.state == WEB_WIFI_UP) {
        jw_int(&w, "rssi_dbm", wi.rssi_dbm);
    } else {
        jw_null(&w, "rssi_dbm");
    }
    jw_int(&w, "joins", wi.joins);
    jw_int(&w, "drops", wi.drops);
    jw_int(&w, "http_busy", wi.http_busy);
#if APP_NET_COPROC
    {
        /* The link to the network coprocessor (plans/coprocessor-split.md). */
        web_link_status_t ls;
        web_link_get_status(&ls, now);
        jw_obj(&w, "link");
        jw_bool(&w, "up", ls.up);
        jw_bool(&w, "proto_match", ls.proto_match);
        jw_str(&w, "co_fw", ls.co_fw);
        jw_int(&w, "sessions", ls.sessions);
        jw_int(&w, "co_resets", ls.co_resets);
        jw_int(&w, "docs_sent", ls.docs_sent);
        jw_int(&w, "posts", ls.posts);
        jw_int(&w, "crc_err", ls.rx_crc_err);
        jw_int(&w, "retx_frames", ls.tx_retx_frames);
        jw_end(&w, '}');
    }
#endif
    jw_end(&w, '}');

    {
        eth_status_t e;
        eth_get_status(&e, now);
        jw_obj(&w, "eth");
        jw_str(&w, "state", eth_state_name(e.state));
        if (e.state != ETH_OFF) {
            snprintf(ip, sizeof ip, "%u.%u.%u.%u", e.ip[0], e.ip[1], e.ip[2], e.ip[3]);
            jw_str(&w, "ip", ip);
            char mac[18];
            snprintf(mac, sizeof mac, "%02x:%02x:%02x:%02x:%02x:%02x", e.mac[0], e.mac[1], e.mac[2],
                     e.mac[3], e.mac[4], e.mac[5]);
            jw_str(&w, "mac", mac);
            if (e.state == ETH_UP) {
                jw_int(&w, "mbps", e.mbps100 ? 100 : 10);
                jw_bool(&w, "full_duplex", e.full_duplex);
            }
            jw_int(&w, "link_ups", e.link_ups);
            jw_int(&w, "paogi_sent", e.paogi_sent);
            jw_int(&w, "paogi_errors", e.paogi_errors);
            jw_int(&w, "nmea_sent", e.nmea_sent);
            jw_int(&w, "nmea_errors", e.nmea_errors);
            jw_int(&w, "rtcm_datagrams", e.rtcm_datagrams);
            jw_int(&w, "rtcm_frames", e.rtcm_frames);
            jw_int(&w, "rtcm_crc_errors", e.rtcm_crc_errors);
            jw_int(&w, "rtcm_forwarded", e.rtcm_forwarded);
            jw_int(&w, "rtcm_dropped", e.rtcm_dropped);
            jw_int(&w, "rtcm_refused", e.rtcm_refused);
            if (e.rtcm_age_ms >= 0) {
                jw_int(&w, "rtcm_age_ms", e.rtcm_age_ms);
                snprintf(ip, sizeof ip, "%u.%u.%u.%u", e.rtcm_src_ip[0], e.rtcm_src_ip[1], e.rtcm_src_ip[2],
                         e.rtcm_src_ip[3]);
                jw_str(&w, "rtcm_from", ip);
                jw_int(&w, "rtcm_last_type", e.rtcm_last_type);
            } else {
                jw_null(&w, "rtcm_age_ms");
            }
            jw_int(&w, "front_datagrams", e.front_datagrams);
            jw_int(&w, "aog_scans", e.aog_scans);
            jw_int(&w, "aog_hellos", e.aog_hellos);
        }
        jw_end(&w, '}');
    }

    {
        usb_log_status_t u;
        usb_log_status(&u, now);
        sd_log_status_t d;
        sd_log_status(&d);
        jw_obj(&w, "sd");
        jw_str(&w, "state", d.state);
        jw_bool(&w, "card", d.card);
        jw_int(&w, "card_mib", d.card_mib);
        jw_str(&w, "fs", d.fs);
        jw_int(&w, "free_mib", d.free_mib);
        jw_int(&w, "file", d.file_num);
        jw_int(&w, "file_mib", d.file_mib);
        jw_int(&w, "file_used_kib", d.file_used_kib);
        jw_int(&w, "files_made", d.files_made);
        jw_int(&w, "files_deleted", d.files_deleted);
        jw_int(&w, "bytes_per_s", d.bytes_per_s);
        jw_int(&w, "ring_used", d.ring_used);
        jw_int(&w, "ring_max", d.ring_max);
        jw_int(&w, "busy_max_us", d.busy_max_us);
        jw_arr(&w, "busy_hist");
        for (int i = 0; i < 6; i++) jw_int(&w, NULL, d.busy_hist[i]);
        jw_end(&w, ']');
        jw_int(&w, "fs_step_max_us", d.fs_step_max_us);
        jw_int(&w, "dropped_bytes", d.dropped_bytes);
        jw_int(&w, "dropped_recs", d.dropped_recs);
        jw_int(&w, "errors", d.errors);
        jw_str(&w, "last_error", d.last_error);
        if (d.minutes_left >= 0) jw_int(&w, "minutes_left", d.minutes_left);
        else jw_null(&w, "minutes_left");
#if APP_UPLOAD
        jw_int(&w, "summary_kib", d.sum_kib);
        jw_int(&w, "summary_dropped", d.sum_dropped);
#endif
        jw_end(&w, '}');
#if APP_UPLOAD
        {
            upload_view_t v;
            upload_view(&v);
            jw_obj(&w, "upload");
            jw_str(&w, "state", v.s.state);
            jw_str(&w, "unit_id", v.unit);
            jw_str(&w, "network", v.net);
            jw_int(&w, "files", v.files);
            jw_int(&w, "files_left", v.s.files_left);
            jw_int(&w, "kib_left", (long long)(v.s.bytes_left / 1024u));
            if (v.s.sending) {
                char f[16];
                snprintf(f, sizeof f, "%s%05lu.BIN", v.s.sum ? "SUM" : "LOG", (unsigned long)v.s.num);
                jw_str(&w, "file", f);
                jw_int(&w, "file_percent", v.s.length ? (long long)(v.s.at * 100u / v.s.length) : 0);
            }
            jw_int(&w, "bytes_per_s", v.s.rate_now);
            jw_int(&w, "kib_sent", (long long)(v.s.bytes_sent / 1024u));
            jw_int(&w, "files_done", v.s.files_done);
            jw_int(&w, "losses", v.s.losses);
            jw_str(&w, "last_error", v.s.error);
            jw_end(&w, '}');
        }
#endif
        {
            net_console_status_t c;
            net_console_status(&c, now);
            usb_log_net_status_t n;
            usb_log_net_status(&n);
            jw_obj(&w, "console");
            jw_bool(&w, "enabled", c.enabled);
            jw_int(&w, "port", c.port);
            jw_bool(&w, "lwip", c.lwip);
            jw_bool(&w, "w5500", c.w5500);
            jw_bool(&w, "connected", c.connected);
            if (c.connected) {
                char ip[16];
                snprintf(ip, sizeof ip, "%u.%u.%u.%u", c.peer[0], c.peer[1], c.peer[2], c.peer[3]);
                jw_str(&w, "peer", ip);
                jw_int(&w, "peer_port", c.peer_port);
                jw_str(&w, "via", c.via);
                jw_int(&w, "connected_s", c.connected_s);
            }
            jw_int(&w, "clients", c.clients);
            jw_int(&w, "replaced", c.replaced);
            jw_int(&w, "bytes_out", c.bytes_out);
            jw_int(&w, "bytes_in", c.bytes_in);
            jw_int(&w, "out_per_s", c.out_per_s);
            jw_int(&w, "skipped_bytes", n.stream_skipped_bytes);
            jw_int(&w, "skipped_units", n.stream_skipped_units);
            jw_int(&w, "text_dropped", n.text_dropped);
            jw_int(&w, "rtcm_frames", n.rtcm_frames);
            jw_int(&w, "rtcm_crc_errors", n.rtcm_crc_errors);
            jw_int(&w, "rtcm_forwarded", n.rtcm_forwarded);
            jw_end(&w, '}');
        }
        jw_obj(&w, "usb");
        jw_bool(&w, "nmea_on", u.nmea_on);
        jw_int(&w, "nmea_sent", u.nmea_lines);
        jw_int(&w, "nmea_dropped", u.nmea_dropped);
        jw_int(&w, "rtcm_frames", u.rtcm_frames);
        jw_int(&w, "rtcm_crc_errors", u.rtcm_crc_errors);
        jw_int(&w, "rtcm_forwarded", u.rtcm_forwarded);
        jw_int(&w, "rtcm_dropped", u.rtcm_dropped);
        jw_int(&w, "rtcm_refused", u.rtcm_refused);
        if (u.rtcm_age_ms >= 0) {
            jw_int(&w, "rtcm_age_ms", u.rtcm_age_ms);
            jw_int(&w, "rtcm_last_type", u.rtcm_last_type);
        } else {
            jw_null(&w, "rtcm_age_ms");
        }
        jw_end(&w, '}');
    }

#if APP_BT_BUILT
    {
        bt_status_t b;
        bt_get_status(&b, now);
        jw_obj(&w, "bt");
        jw_bool(&w, "on", s_bt_on);
        if (s_bt_on) {
            jw_str(&w, "name", b.name);
            jw_bool(&w, "connected", b.connected);
            jw_bool(&w, "subscribed", b.subscribed);
            if (b.connected) jw_int(&w, "mtu", b.mtu);
            jw_int(&w, "connections", b.connections);
            jw_int(&w, "nmea_sent", b.tx_lines);
            jw_int(&w, "nmea_dropped", b.tx_dropped);
            jw_int(&w, "pass_sent", b.tx_low_lines);      /* the receiver's GSA / GSV */
            jw_int(&w, "pass_dropped", b.tx_low_dropped);
            jw_int(&w, "late_dropped", b.tx_trimmed);     /* queued, dropped unsent */
            jw_int(&w, "tx_bytes", b.tx_bytes);
            jw_int(&w, "rx_bytes", b.rx_bytes);
            jw_int(&w, "rx_overflow", b.rx_overflow);
            jw_int(&w, "rx_long_writes", b.rx_long_writes);
            jw_int(&w, "rtcm_frames", b.rtcm_frames);
            jw_int(&w, "rtcm_crc_errors", b.rtcm_crc_errors);
            jw_int(&w, "rtcm_forwarded", b.rtcm_forwarded);
            jw_int(&w, "rtcm_dropped", b.rtcm_dropped);
            jw_int(&w, "rtcm_refused", b.rtcm_refused);
            if (b.rtcm_age_ms >= 0) {
                jw_int(&w, "rtcm_age_ms", b.rtcm_age_ms);
                jw_int(&w, "rtcm_last_type", b.rtcm_last_type);
            } else {
                jw_null(&w, "rtcm_age_ms");
            }
        }
        jw_end(&w, '}');
    }
#endif

    {
        /* The front camera unit on Ethernet or Wi-Fi (front_link.h). */
        front_link_status_t f;
        front_link_get_status(&f, now);
        jw_obj(&w, "front");
        jw_str(&w, "via", front_via_name(f.via));
        jw_int(&w, "beacons", f.beacons);
        jw_int(&w, "datagrams", f.datagrams);
        jw_int(&w, "rejected", f.rejected);
        jw_int(&w, "other", f.other);
        jw_int(&w, "adoptions", f.adoptions);
        jw_int(&w, "unit_cfg_sent", f.unit_cfg_sent);
        if (f.age_ms >= 0) {
            jw_int(&w, "age_ms", f.age_ms);
            snprintf(ip, sizeof ip, "%u.%u.%u.%u", f.ip[0], f.ip[1], f.ip[2], f.ip[3]);
            jw_str(&w, "from", ip);
            jw_bool(&w, "sync_valid", f.sync_valid);
            if (f.sync_used) {
                jw_num(&w, "sync_offset_us", f.sync_offset_us, 0);
                jw_num(&w, "sync_drift_ppm", (double)f.sync_drift_ppm, 2);
                jw_int(&w, "sync_rtt_min_us", f.sync_rtt_min_us);
                jw_num(&w, "sync_rms_us", (double)f.sync_resid_us, 0);
            }
            jw_int(&w, "sync_requests", f.sync_requests);
            jw_int(&w, "sync_replies", f.sync_replies);
            jw_int(&w, "sync_lost", f.sync_timeouts);
            jw_int(&w, "sync_send_errors", f.sync_send_errors);
        } else {
            jw_null(&w, "age_ms");
        }
#if APP_FRONT_WIFI
        front_wifi_stats_t ws;
        front_wifi_get_stats(&ws);
        jw_int(&w, "wifi_datagrams", ws.datagrams);
        jw_int(&w, "wifi_queue_full", ws.queue_full);
        jw_int(&w, "wifi_send_errors", ws.send_errors);
#endif
        jw_end(&w, '}');
    }

    {
        const rtcm_src_t *r = &s_rtcm_src;
        gnss_rx_stats_t gs2_s;
        gnss_rx_stats(&gs2_s);
        const gnss_rx_stats_t *gs2 = &gs2_s;
        int a = rtcm_src_active(r, now);
        jw_obj(&w, "corrections");
        jw_str(&w, "mode", rtcm_src_mode_name(r->mode));
        if (a < 0) jw_null(&w, "active");
        else jw_str(&w, "active", rtcm_src_name(a));
        jw_int(&w, "switches", r->switches);
        for (int k = 0; k < RTCM_SRC_N; k++) {
            jw_obj(&w, rtcm_src_name(k));
            jw_int(&w, "frames", r->s[k].frames);
            jw_int(&w, "dropped", r->s[k].dropped);
            if (r->s[k].t_last) jw_int(&w, "age_ms", (long long)((now - r->s[k].t_last) / 1000u));
            else jw_null(&w, "age_ms");
            jw_end(&w, '}');
        }
        jw_int(&w, "to_com1", gs2->rtcm_frames);
        jw_int(&w, "com1_refused", gs2->rtcm_dropped);
        jw_end(&w, '}');
    }
#if APP_NTRIP_BUILT
    if (s_ntrip_on) ntrip_client_json(&w, now);
#endif

    jw_obj(&w, "imu");
    jw_str(&w, "type", roof_imu_name());
    jw_str(&w, "state", roof_imu_state_name());
    jw_str(&w, "error", roof_imu_error() ? roof_imu_error() : "ok");
    jw_int(&w, "rate_hz", roof_imu_rate_hz());
    jw_int(&w, roof_imu_type() == IMU_TYPE_ISM330 ? "i2c_errors" : "crc_errors", roof_imu_errors());
    jw_int(&w, "gaps", roof_imu_gaps());
    {
        imu_info_t ii;
        roof_imu_info(&ii);
        if (ii.temp_valid) {
            jw_num(&w, "temp_c", (double)ii.temperature_c, 1);
        } else {
            jw_null(&w, "temp_c");
        }
    }
    if (roof_imu_tm210() && tm210_stats(roof_imu_tm210())->status_valid) {
        jw_int(&w, "qos", tm210_stats(roof_imu_tm210())->qos);
    } else {
        jw_null(&w, "qos");
    }
    if (roof_imu_ism330()) {
        const ism330dhcx_t *im = roof_imu_ism330();
        const ism330dhcx_stats_t *st = ism330dhcx_stats(im);
        jw_num(&w, "odr_hz", (double)st->odr_hz, 1);
        jw_int(&w, "overruns", st->overruns);
        jw_int(&w, "read_us_max", st->read_us_max);
        jw_int(&w, "unpaired", im->dec.st.unpaired);
        jw_int(&w, "time_steps", im->dec.st.time_steps);
        jw_int(&w, "reinits", st->reinits);
    }
    jw_str(&w, "source", s_isrc.src == IMU_SRC_FRONT ? "front" : "roof");
    jw_int(&w, "source_switches", s_isrc.switches);
    {
        const front_imu_stats_t *fs = &s_fimu.st;
        float r, p;
        const uint64_t tnow = time_us_64();
        jw_obj(&w, "front");
        jw_int(&w, "batches", fs->batches);
        jw_int(&w, "samples", fs->samples);
        jw_int(&w, "lost", fs->lost);
        jw_int(&w, "unit_gaps", fs->unit_gaps);
        jw_int(&w, "synced", fs->synced);
        jw_bool(&w, "live", front_imu_fresh(&s_fimu, tnow, APP_FRONT_IMU_FRESH_MS * 1000u));
        if (front_imu_tilt(&s_fimu, tnow, 500000u, &r, &p)) {
            jw_num(&w, "chassis_roll_deg", (double)r * DEG, 2);
            jw_num(&w, "chassis_pitch_deg", (double)p * DEG, 2);
        }
        jw_end(&w, '}');
    }
    if (roof_imu_running()) {
        jw_vec3(&w, "acc_mps2", s_last_imu.acc, 3);
        jw_vec3(&w, "gyr_rps", s_last_imu.gyr, 4);
        if (s_noise_rep.windows > 0) {
            jw_vec3(&w, "noise_gyr_dps", s_noise_rep.gyr_dps, 3);
            jw_vec3(&w, "noise_acc_mps2", s_noise_rep.acc, 3);
            jw_int(&w, "noise_still_windows", s_noise_rep.pass);
            jw_int(&w, "noise_windows", s_noise_rep.windows);
        }
    }
    jw_end(&w, '}');

    jw_obj(&w, "gnss");
    jw_str(&w, "state", gnss_rx_state_name());
    jw_str(&w, "error", gnss_rx_error() == NULL ? "ok" : gnss_rx_error());
    jw_int(&w, "rate_hz", gs->nav_rate_hz);
    jw_int(&w, "crc_errors", gs->crc_errors);
    jw_int(&w, "pps_edges", gs->pps_edges);
    jw_int(&w, "nmea_lines", gs->nmea_lines); /* its GSA / GSV for SW Maps */
    jw_int(&w, "nmea_bad", gs->nmea_bad);
    if (model_name() != NULL) {
        jw_str(&w, "model", model_name());
        char fw[32];
        const char *fws = gnss_rx_firmware(fw, sizeof fw);
        if (gnss_rx_kind() == GNSS_RX_UM98X) jw_int(&w, "build", (long long)gnss_rx_um()->build);
        if (fws) jw_str(&w, "firmware", fws);
        else jw_null(&w, "firmware");
        jw_str(&w, "antenna", gnss_rx_dual() ? "dual" : "single");
        if (gnss_rx_port() != 0) jw_int(&w, "com_port", gnss_rx_port()); /* the UM98x's own port */
    } else {
        jw_null(&w, "model");
    }
    jw_bool(&w, "dual_refused", gnss_rx_dual_refused());
    if (gs->temp_valid) {
        jw_num(&w, "temp_c", (double)gs->temp_c, 1);
    } else {
        jw_null(&w, "temp_c");
    }
    if (gs->supply_valid) {
        jw_vec3(&w, "supply_v", gs->supply_v, 3);
    }
    if (gs->cpu_valid) {
        jw_int(&w, "cpu_load_pct", gs->cpu_load_pct);
    }
    if (s_have_nav) {
        jw_str(&w, "fix", glue_fix_name(s_last_nav.pos_type));
        jw_int(&w, "sv_used", s_last_nav.n_used);
        jw_int(&w, "sv_tracked", s_last_nav.n_tracked);
        if (gs->dop_valid) {
            jw_num(&w, "hdop", (double)gs->hdop, 1);
        } else {
            jw_null(&w, "hdop");
        }
        jw_num(&w, "age_s", (double)s_last_nav.diff_age_s, 1);
        jw_str(&w, "time_from", s_last_nav.t_from_pps ? "pps" : "arrival");
        if (s_last_nav.pos_usable) {
            jw_num(&w, "lat_deg", s_last_nav.lat_deg, 8);
            jw_num(&w, "lon_deg", s_last_nav.lon_deg, 8);
            double h_ell = s_last_nav.hgt_msl_m + (double)s_last_nav.undulation_m;
            jw_num(&w, "h_ell_m", h_ell, 3);
            jw_geoid(&w, s_last_nav.lat_deg, s_last_nav.lon_deg, h_ell);
            jw_num(&w, "h_msl_receiver_m", s_last_nav.hgt_msl_m, 3);
            jw_num(&w, "undulation_receiver_m", (double)s_last_nav.undulation_m, 3);
            float sd[3] = { s_last_nav.sd_lat_m, s_last_nav.sd_lon_m, s_last_nav.sd_hgt_m };
            jw_vec3(&w, "sd_m", sd, 3);
        }
    }
    jw_end(&w, '}');

    {
        /* UTC from the PPS for the NTP server (gnss_time.h). */
        gnss_time_status_t t;
        gnss_time_status(&s_gtime, now, &t);
        jw_obj(&w, "ntp");
        jw_str(&w, "state", gnss_time_state_name(t.state));
        jw_int(&w, "pps_edges", t.edges);
        if (t.edge_age_ms >= 0) jw_int(&w, "edge_age_ms", t.edge_age_ms);
        else jw_null(&w, "edge_age_ms");
        jw_int(&w, "run_intervals", t.run_intervals);
        jw_int(&w, "run_breaks", t.run_breaks);
        if (t.have_rate) jw_num(&w, "crystal_ppm", (double)t.rate_ppm, 3);
        else jw_null(&w, "crystal_ppm");
        jw_int(&w, "anchors", t.anchors);
        jw_int(&w, "pps_only_s", t.pps_only_s);
        jw_int(&w, "steps", t.steps);
        jw_int(&w, "leap_s", GNSS_TIME_LEAP_S);
        if (t.leap_rx >= 0) jw_int(&w, "leap_rx", t.leap_rx);
        else jw_null(&w, "leap_rx");
        jw_int(&w, "leap_mismatch", t.leap_mismatch);
        if (t.state != GNSS_TIME_NONE) {
            jw_int(&w, "gps_week", t.gps_week);
            jw_int(&w, "disp_us", t.disp_us);
        }
#if !APP_NET_COPROC
        jw_bool(&w, "server_on", s_ntp.enabled);
        jw_int(&w, "dropped_off", s_ntp.off);
        jw_int(&w, "requests", s_ntp.requests);
        jw_int(&w, "replies", s_ntp.replies);
        jw_int(&w, "unsynced", s_ntp.unsynced);
        jw_int(&w, "bad", s_ntp.bad);
        jw_int(&w, "kisses", s_ntp.kisses);
        jw_int(&w, "capped", s_ntp.capped);
#if APP_FRONT_WIFI
        ntp_wifi_stats_t nws;
        ntp_wifi_get_stats(&nws);
        jw_int(&w, "wifi_datagrams", nws.datagrams);
        jw_int(&w, "wifi_queue_full", nws.queue_full);
        jw_int(&w, "wifi_send_errors", nws.send_errors);
#endif
        eth_status_t ne;
        eth_get_status(&ne, now);
        jw_int(&w, "eth_datagrams", ne.ntp_datagrams);
        jw_int(&w, "eth_int_stamps", ne.ntp_int_stamps);
        jw_int(&w, "eth_send_errors", ne.ntp_send_errors);
#else
        /* The server that answers: the coprocessor's (co_ntp.h). */
        link_ntp_status_t c;
        if (svc_link_ntp_status(&c, now)) {
            jw_obj(&w, "co");
            jw_str(&w, "state", gnss_time_state_name((gnss_time_state_t)c.state));
            jw_int(&w, "pps_edges", c.edges);
            if (c.edge_age_ms >= 0) jw_int(&w, "edge_age_ms", c.edge_age_ms);
            else jw_null(&w, "edge_age_ms");
            jw_int(&w, "run_intervals", c.run_intervals);
            jw_int(&w, "run_breaks", c.run_breaks);
            if (c.have_rate) jw_num(&w, "crystal_ppm", (double)c.rate_ppb / 1000.0, 3);
            else jw_null(&w, "crystal_ppm");
            jw_int(&w, "anchors", c.anchors);
            jw_int(&w, "pps_only_s", c.pps_only_s);
            jw_int(&w, "steps", c.steps);
            jw_int(&w, "epochs", c.epochs);
            jw_int(&w, "epochs_paired", c.matched);
            jw_int(&w, "epochs_unpaired", c.unmatched);
            if (c.state != GNSS_TIME_NONE) {
                jw_int(&w, "gps_week", c.gps_week);
                jw_int(&w, "disp_us", c.disp_us);
            }
            jw_bool(&w, "server_on", c.server_on);
            jw_int(&w, "dropped_off", c.off);
            jw_int(&w, "requests", c.requests);
            jw_int(&w, "replies", c.replies);
            jw_int(&w, "unsynced", c.unsynced);
            jw_int(&w, "bad", c.bad);
            jw_int(&w, "kisses", c.kisses);
            jw_int(&w, "capped", c.capped);
            jw_int(&w, "wifi_datagrams", c.datagrams);
            jw_int(&w, "wifi_queue_full", c.queue_full);
            jw_int(&w, "wifi_send_errors", c.send_errors);
            jw_end(&w, '}');
        } else {
            jw_null(&w, "co");
        }
#endif
        jw_end(&w, '}');
    }

    if (gnss_rx_dual() && s_have_hdg) {
        glue_heading_stats_t hs;
        glue_heading_stats(&hs);
        jw_obj(&w, "heading");
        jw_num(&w, "heading_deg", (double)s_last_hdg.heading_deg, 2);
        jw_num(&w, "sd_deg", (double)s_last_hdg.sd_heading_deg, 2);
        jw_num(&w, "pitch_deg", (double)s_last_hdg.pitch_deg, 2);
        jw_str(&w, "fix", glue_fix_name(s_last_hdg.pos_type));
        jw_num(&w, "baseline_m", (double)s_last_hdg.length_m, 3);
        jw_num(&w, "median_m", (double)hs.median_m, 3);
        jw_int(&w, "used", hs.used);
        jw_int(&w, "gated", hs.gated);
        jw_end(&w, '}');
    }

    jw_obj(&w, "baro");
    jw_bool(&w, "enabled", s_settings.sensor_baro != 0);
    jw_bool(&w, "found", s_baro_ok);
    if (s_baro_ok && s_settings.sensor_baro) {
        jw_int(&w, "rate_hz", baro_hz);
        jw_int(&w, "i2c_errors", bs->i2c_errors);
        jw_int(&w, "reinits", bs->reinits);
        jw_num(&w, "pressure_pa", (double)s_last_baro.pressure_pa, 1);
        jw_num(&w, "temp_c", (double)s_last_baro.temperature_c, 1);
    }
    jw_end(&w, '}');

    /* The rodless pole's TF-Luna (plans/rodless-pole.md). */
    jw_obj(&w, "lidar");
    {
        bool rodless = settings_rodless(&s_settings, settings_platform(&s_boot_settings));
        jw_bool(&w, "rodless", rodless);
        if (rodless) {
            jw_bool(&w, "found", s_lidar_ok);
            lidar_range_out_t lr;
            bool ok = s_lidar_ok && lidar_range_get(&s_lidar_rng, now, &lr);
            jw_bool(&w, "valid", ok);
            if (s_lidar_ok) {
                const tfluna_stats_t *ls = &s_lidar.stats;
                jw_int(&w, "rate_hz", s_lidar_hz);
                if (ok) {
                    jw_num(&w, "range_m", (double)lr.range_m, 3);
                    jw_num(&w, "sd_m", (double)lr.sd_m, 3);
                }
                jw_int(&w, "n_good", lr.n_ok);
                jw_int(&w, "n", lr.n);
                if (lr.n_ok) jw_num(&w, "age_ms", (double)lr.age_us * 1e-3, 0);
                if (s_have_lidar) {
                    jw_str(&w, "last", tfluna_status_name(s_last_lidar.status));
                    jw_int(&w, "amp", s_last_lidar.amp);
                }
                jw_int(&w, "low_amp", ls->low_amp);
                jw_int(&w, "overload", ls->overload);
                jw_int(&w, "out_of_range", ls->out_of_range);
                jw_int(&w, "i2c_errors", ls->i2c_errors);
                jw_int(&w, "config_errors", ls->config_errors);
                jw_int(&w, "reinits", ls->reinits);
            }
        }
    }
    jw_end(&w, '}');

    field_io_json(&w);

    jw_obj(&w, "cpu");
    jw_load(&w, "core0", &s_load0_res);
    jw_load(&w, "core1", &o.load);
    jw_num(&w, "die_temp_c", (double)s_die_c, 1);
    jw_end(&w, '}');

    {
        mem_stats_t m;
        mem_stats_get(&m);
        jw_obj(&w, "mem");
        jw_int(&w, "heap_size_b", m.heap_size);
        jw_int(&w, "heap_peak_b", m.heap_peak);
        jw_int(&w, "heap_used_b", m.heap_used);
        jw_int(&w, "heap_free_b", m.heap_free);
        jw_int(&w, "stack0_size_b", m.stack0_size);
        jw_int(&w, "stack0_reserved_b", m.stack0_reserved);
        jw_int(&w, "stack0_used_b", m.stack0_used);
        jw_end(&w, '}');
    }

    jw_obj(&w, "nav");
    if (o.t_us == 0) {
        jw_str(&w, "mode", "starting");
    } else {
        jw_str(&w, "mode", nav_mode_name(o.mode));
        jw_str(&w, "attitude_from", att_source_name(o.att_source));
        jw_str(&w, "antenna", o.dual ? "dual" : "single");
        jw_int(&w, "update_mean_us", o.update_us_mean);
        jw_int(&w, "update_max_us", o.update_us_max);
        jw_int(&w, "stack_used_b", nav_stack_used());
        jw_int(&w, "stack_size_b", nav_stack_size());
        nav_drops_t d;
        nav_queue_drops(&d);
        jw_obj(&w, "queue_drops");
        jw_int(&w, "imu", d.imu);
        jw_int(&w, "gnss", d.gnss);
        jw_int(&w, "baro", d.baro);
        jw_int(&w, "speed", d.speed);
        jw_end(&w, '}');
        jw_int(&w, "reinits", o.n_reinit);
        /* Since the last restart after the one at boot, so a page opened
         * just after a restart still shows it (index.html). */
        if (o.n_reinit > 1 && o.t_reinit_us != 0) {
            jw_num(&w, "since_reinit_s", (double)(time_us_64() - o.t_reinit_us) * 1e-6, 1);
        }
        jw_int(&w, "imu_age_ms", o.imu_age_ms);
        jw_bool(&w, "imu_lost", o.imu_age_ms < 0 || o.imu_age_ms >= POS_IMU_FRESH_MS);
        jw_int(&w, "imu_losses", o.n_imu_loss);
        jw_int(&w, "epochs_without_imu", o.n_stall_epochs);
        if (o.rpy_valid) {
            float rpy[3] = { (float)(o.rpy_rad[0] * DEG), (float)(o.rpy_rad[1] * DEG),
                             (float)(o.rpy_rad[2] * DEG) };
            jw_vec3(&w, "rpy_deg", rpy, 2);
            if (o.rpy_sd_valid) {
                float sd[3] = { (float)(o.rpy_sd_rad[0] * DEG), (float)(o.rpy_sd_rad[1] * DEG),
                                (float)(o.rpy_sd_rad[2] * DEG) };
                jw_vec3(&w, "rpy_sd_deg", sd, 2);
            }
            jw_bool(&w, "standing_still", o.zaru_active);
        }
        if (o.pos_valid) {
            jw_num(&w, "lat_deg", o.llh[0] * DEG, 8);
            jw_num(&w, "lon_deg", o.llh[1] * DEG, 8);
            jw_num(&w, "h_ell_m", o.llh[2], 3);
            jw_geoid(&w, o.llh[0] * DEG, o.llh[1] * DEG, o.llh[2]);
        }
        if (o.vel_valid) {
            jw_vec3(&w, "vel_ned_mps", o.vel_ned, 3);
        }
        if (o.height_valid) {
            jw_num(&w, "height_above_start_m", (double)o.height_m, 2);
        }
        if (o.bias_valid) {
            jw_vec3(&w, "gyr_bias_rps", o.gyr_bias, 5);
            jw_vec3(&w, "acc_bias_mps2", o.acc_bias, 4);
        }
        jw_obj(&w, "epochs");
        jw_int(&w, "imu", o.n_updates);
        jw_int(&w, "gnss", o.n_gnss);
        jw_int(&w, "gnss_late", o.n_gnss_late);
        jw_int(&w, "yaw", o.n_yaw);
        jw_int(&w, "baro", o.n_baro);
        jw_int(&w, "baro_late", o.n_baro_late);
        jw_int(&w, "speed_flow", o.n_speed[NAV_SPEED_FLOW]);
        jw_int(&w, "speed_wheel", o.n_speed[NAV_SPEED_WHEEL]);
        jw_int(&w, "speed_late", o.n_speed_late);
        jw_int(&w, "speed_used", o.n_speed_used);
        jw_int(&w, "speed_skipped", o.n_speed_skipped);
        jw_end(&w, '}');
    }
    jw_end(&w, '}');

    /* What the outputs use: the filter, else the receiver's own fix. */
    best_pos_t bp;
    best_position(&o, now, &bp);
    jw_obj(&w, "position");
    jw_str(&w, "source", bp.source);
    if (bp.fix) jw_str(&w, "fix", bp.fix);
    if (bp.hold) jw_str(&w, "hold", bp.hold);
    if (bp.source[0] != 'n') {
        jw_num(&w, "lat_deg", bp.lat_deg, 8);
        jw_num(&w, "lon_deg", bp.lon_deg, 8);
        jw_num(&w, "h_ell_m", bp.h_ell_m, 3);
        jw_geoid(&w, bp.lat_deg, bp.lon_deg, bp.h_ell_m);
        jw_str(&w, "point", bp.ground ? "ground" : "antenna");
        if (bp.ground) {
            jw_num(&w, "ant_height_m", (double)bp.ant_height_m, 3);
            if (bp.rodless) jw_num(&w, "range_sd_m", (double)bp.range_sd_m, 3);
            jw_bool(&w, "tilted", bp.tilted);
            jw_bool(&w, "cab_roll", bp.cab);
            if (bp.cab) {
                jw_num(&w, "chassis_roll_deg", (double)bp.chassis_roll_deg, 2);
                jw_num(&w, "chassis_pitch_deg", (double)bp.chassis_pitch_deg, 2);
            }
            if (bp.axis_sd_deg >= 0.0f) {
                jw_num(&w, "tilt_deg", (double)bp.tilt_deg, 1);
                jw_num(&w, "axis_sd_deg", (double)bp.axis_sd_deg, 2);
            } else {
                jw_null(&w, "axis_sd_deg");
            }
            jw_num(&w, "axis_sd_max_deg", (double)APP_GROUND_TILT_MAX_SD_DEG, 1);
            jw_obj(&w, "antenna");
            jw_num(&w, "lat_deg", bp.ant_lat_deg, 8);
            jw_num(&w, "lon_deg", bp.ant_lon_deg, 8);
            jw_num(&w, "h_ell_m", bp.ant_h_ell_m, 3);
            jw_end(&w, '}');
        }
    }
    jw_end(&w, '}');

    if (o.t_us != 0) {
        /* "withheld": the pole's trust gate keeps the magnetometer from the
         * filer, so the AHRS can be off for that reason alone. */
        const bool relearn = imu_calib_mag_withheld();
        const bool gated = relearn || (o.pole.active && !o.pole.mag_trusted);
        char why[160];
        if (relearn) {
            snprintf(why, sizeof why, "re-learning the calibration after a move");
        } else {
            mag_reason(&o.pole, why, sizeof why);
        }
        jw_obj(&w, "mag");
        jw_str(&w, "state", o.ahrs_valid ? "run" : (gated ? "withheld" : "off"));
        jw_int(&w, "samples_hz", s_mag_hz);
        jw_num(&w, "field_ut", (double)mag_field_ut(), 1);
        if (o.mag_fusion_age_ms < 0) {
            jw_null(&w, "last_fusion_ms");
        } else {
            jw_int(&w, "last_fusion_ms", o.mag_fusion_age_ms);
        }
        jw_str(&w, "north", mag_north_name(&o));
        jw_str(&w, "reason", gated ? why : "");
        jw_end(&w, '}');
        jw_pole(&w, &o.pole);
    }

    {
        /* Summary; the details are /calib.json (publish_calib_json()). */
        imu_calib_status_t c;
        imu_calib_status(&c);
        jw_obj(&w, "calib");
        jw_int(&w, "record", c.rec_seq);
        jw_str(&w, "imu_id", calib_id_name(c.id_state));
        jw_bool(&w, "still", c.still);
        const bool ap[IMU_CALIB_GROUPS] = { c.applied, c.acc_applied, c.mag_applied, c.gyr_m_applied };
        static const char *const k_lbl[IMU_CALIB_GROUPS] = { "gyro_bias", "accelerometer", "magnetometer",
                                                             "gyro_matrix" };
        for (int g = 0; g < IMU_CALIB_GROUPS; g++) {
            if (g == IMU_CALIB_MAG && roof_imu_type() == IMU_TYPE_ISM330) {
                continue; /* no magnetometer */
            }
            char t[32];
            snprintf(t, sizeof t, "%s, %s", ap[g] ? "in use" : "none", c.hold[g] ? "hold" : "auto");
            jw_str(&w, k_lbl[g], t);
        }
        jw_str(&w, "details", "/calib.html");
        jw_end(&w, '}');
    }

    jw_obj(&w, "rx_overflows");
    jw_int(&w, "imu", s_imu_port.rx_overflows);
    jw_int(&w, "gnss", s_gnss_port.rx_overflows);
    jw_end(&w, '}');

    jw_end(&w, '}');
    if (!jw_ok(&w)) {
        static const char k_err[] = "{\"error\":\"status JSON too long\"}";
        web_set_status_json(k_err, sizeof k_err - 1);
        return;
    }
    web_set_status_json(buf, w.len);
}

static void jw_floats(jw_t *w, const char *key, const float *v, int n, int dec)
{
    jw_arr(w, key);
    for (int i = 0; i < n; i++) {
        jw_num(w, NULL, (double)v[i], dec);
    }
    jw_end(w, ']');
}

static void jw_scaled3(jw_t *w, const char *key, const float *v, double scale, int dec)
{
    float t[3];
    for (int i = 0; i < 3; i++) {
        t[i] = (float)(v[i] * scale);
    }
    jw_vec3(w, key, t, dec);
}

/* The fields every calibration group has (calib.html). */
static void calib_group_head(jw_t *w, const imu_calib_status_t *c, int g, bool applied, const char *note)
{
    jw_obj(w, imu_calib_group_key(g));
    jw_str(w, "mode", c->hold[g] ? "hold" : "auto");
    jw_bool(w, "applied", applied);
    jw_bool(w, "stored", c->stored[g]);
    jw_str(w, "last", note ? note : "");
    jw_str(w, "next_boot", c->next_boot[g] ? c->next_boot[g] : "");
    if (c->accept_why[g]) {
        jw_str(w, "accept_refused", c->accept_why[g]);
    } else {
        jw_null(w, "accept_refused");
    }
}

/* /calib.json: every calibration group in detail (imu_calib.h). */
static void publish_calib_json(void)
{
    if (!web_doc_begin(WEB_DOC_CALIB)) {
        return; /* not now: this is its own source */
    }
    char *const buf = web_json_scratch(); /* shared: web.h */
    imu_calib_status_t c;
    imu_calib_status(&c);
    jw_t w;
    jw_init(&w, buf, WEB_DOC_MAX);
    jw_obj(&w, NULL);
    jw_int(&w, "record", c.rec_seq);
    jw_str(&w, "imu", roof_imu_name());
    jw_str(&w, "imu_id", calib_id_name(c.id_state));
    jw_bool(&w, "still", c.still);
    jw_int(&w, "unsaved", c.unsaved);

    /* Gyro bias vs temperature. */
    calib_group_head(&w, &c, IMU_CALIB_GYR, c.applied, c.boot_note);
    jw_num(&w, "t_ref_c", (double)APP_CALIB_T_REF_C, 1);
    if (c.applied) {
        jw_obj(&w, "use");
        jw_scaled3(&w, "b0_dps", c.use.b0, DEG, 4);
        jw_scaled3(&w, "k_dps_c", c.use.k, DEG, 5);
        jw_end(&w, '}');
    }
    if (c.stats.n_chunks > 0) {
        jw_obj(&w, "learned");
        jw_scaled3(&w, "b0_dps", c.learned.b0, DEG, 4);
        jw_num(&w, "b0_sd_dps", (double)c.learned.sd_b0 * DEG, 4);
        jw_scaled3(&w, "k_dps_c", c.learned.k, DEG, 5);
        jw_num(&w, "k_sd_dps_c", (double)c.learned.sd_k * DEG, 5);
        jw_bool(&w, "k_fitted", c.learned.k_fitted);
        jw_end(&w, '}');
    }
    jw_obj(&w, "data");
    jw_int(&w, "chunks", c.stats.n_chunks);
    jw_int(&w, "chunks_boot", c.chunks_boot);
    if (c.stats.n_chunks > 0) {
        jw_num(&w, "t_min_c", (double)c.stats.t_min_c, 1);
        jw_num(&w, "t_max_c", (double)c.stats.t_max_c, 1);
    }
    /* The span the slope needs, for calib.html's progress line. */
    jw_num(&w, "k_min_span_c", (double)APP_CALIB_K_MIN_SPAN_C, 1);
    jw_bool(&w, "k_off", c.k_off);
    jw_num(&w, "still_s", (double)c.stats.still_s, 0);
    jw_int(&w, "skip_att", c.skip_att);
    jw_int(&w, "skip_temp", c.skip_temp);
    jw_int(&w, "windows_not_rest", c.windows_not_rest);
    jw_end(&w, '}');
    jw_end(&w, '}');

    /* Accelerometer. */
    calib_group_head(&w, &c, IMU_CALIB_ACC, c.acc_applied, c.acc_boot_note);
    const acal_result_t *ar[2] = { c.acc_applied ? &c.acc_use : NULL, c.acc_poses > 0 ? &c.acc_learned : NULL };
    static const char *const k_key[2] = { "use", "learned" };
    for (int k = 0; k < 2; k++) {
        if (!ar[k]) {
            continue;
        }
        const float *q = ar[k]->p, *e = ar[k]->sd;
        jw_obj(&w, k_key[k]);
        jw_vec3(&w, "scale", &q[ACAL_SX], 4);
        jw_scaled3(&w, "mis_deg", &q[ACAL_MXY], DEG, 3);
        jw_vec3(&w, "bias_mps2", &q[ACAL_BX], 4);
        if (k == 1) {
            jw_vec3(&w, "scale_sd", &e[ACAL_SX], 4);
            jw_scaled3(&w, "mis_sd_deg", &e[ACAL_MXY], DEG, 3);
            jw_vec3(&w, "bias_sd_mps2", &e[ACAL_BX], 4);
        }
        jw_num(&w, "rms_before", (double)ar[k]->rms_before, 4);
        jw_num(&w, "rms_after", (double)ar[k]->rms_after, 4);
        jw_end(&w, '}');
    }
    jw_obj(&w, "data");
    jw_int(&w, "poses", c.acc_poses);
    jw_int(&w, "poses_boot", c.poses_boot);
    jw_int(&w, "kept_old", c.poses_kept_old);
    jw_num(&w, "coverage", (double)c.acc_coverage, 3);
    jw_end(&w, '}');
    jw_end(&w, '}');

    /* Magnetometer: none with the ISM330DHCX (no magnetometer on the roof),
     * so calib.html shows no such group. */
    if (roof_imu_type() != IMU_TYPE_ISM330) {
        calib_group_head(&w, &c, IMU_CALIB_MAG, c.mag_applied, c.mag_boot_note);
        jw_str(&w, "state", c.mag_state ? c.mag_state : "");
        const mcal_cal_t *mc[2] = { c.mag_applied ? &c.mag_use : NULL, c.mag_solved ? &c.mag_learned : NULL };
        for (int k = 0; k < 2; k++) {
            if (!mc[k]) {
                continue;
            }
            jw_obj(&w, k_key[k]);
            jw_floats(&w, "m", mc[k]->m, 9, 4);
            jw_vec3(&w, "hard_iron_ut", mc[k]->b, 2);
            if (k == 1) {
                jw_num(&w, "m_sd", (double)mc[k]->sd_m, 4);
                jw_num(&w, "hard_iron_sd_ut", (double)mc[k]->sd_b_ut, 2);
            }
            jw_end(&w, '}');
        }
        jw_obj(&w, "data");
        jw_int(&w, "samples", c.mag_bins);
        jw_int(&w, "samples_boot", c.mag_groups_boot);
        jw_int(&w, "outliers", c.mag_outliers);
        jw_int(&w, "dropped", c.mag_dropped);
        jw_num(&w, "coverage", (double)c.mag_coverage, 3);
        jw_int(&w, "reference", c.mag_n_ref);
        jw_int(&w, "reference_boot", c.mag_ref_boot);
        jw_str(&w, "yaw_from", c.mag_ref_source ? c.mag_ref_source : "no GNSS heading");
        if (c.mag_solved) {
            jw_num(&w, "field_ut", (double)c.mag_ell.field_ut, 1);
            jw_num(&w, "rms_before_ut", (double)c.mag_ell.rms_before, 2);
            jw_num(&w, "rms_after_ut", (double)c.mag_ell.rms_after, 2);
        }
        jw_end(&w, '}');
        /* Phase 6: does the set in use still fit (the unit moved)? */
        jw_obj(&w, "check");
        jw_str(&w, "says", c.mag_check ? c.mag_check : "");
        jw_bool(&w, "relearn", c.mag_relearn);
        jw_bool(&w, "withheld", c.mag_withheld);
        jw_int(&w, "periods", c.mag_periods);
        jw_int(&w, "bad_dirs", c.mag_chk.bad_dirs);
        jw_num(&w, "bad_s", (double)c.mag_chk.bad_s, 0);
        jw_int(&w, "good_dirs", c.mag_chk.good_dirs);
        jw_num(&w, "good_s", (double)c.mag_chk.good_s, 0);
        jw_num(&w, "heading_bad_s", (double)c.mag_chk.hdg_bad_s, 0);
        jw_num(&w, "heading_good_s", (double)c.mag_chk.hdg_good_s, 0);
        jw_end(&w, '}');
        jw_end(&w, '}');
    }

    /* Gyro scale and misalignment. */
    calib_group_head(&w, &c, IMU_CALIB_GYR_M, c.gyr_m_applied, c.gyr_m_boot_note);
    jw_obj(&w, "use");
    jw_floats(&w, "m", c.gyr_m, 9, 5);
    jw_end(&w, '}');
    if (c.n_rot + c.n_turn > 0) {
        jw_obj(&w, "learned");
        jw_floats(&w, "dm", c.gyr_learned.dm, 9, 5);
        jw_floats(&w, "dm_sd", c.gyr_learned.sd, 9, 5);
        if (c.gyr_taken > 0) {
            jw_floats(&w, "next_m", c.gyr_next, 9, 5);
        }
        jw_int(&w, "elements_taken", c.gyr_taken);
        jw_end(&w, '}');
    }
    jw_obj(&w, "data");
    jw_int(&w, "rotations", c.n_rot);
    jw_int(&w, "rotations_boot", c.rot_boot);
    jw_int(&w, "too_small", c.rot_small);
    jw_int(&w, "turns", c.n_turn);
    jw_int(&w, "turns_boot", c.turn_boot);
    jw_str(&w, "rotation_state", c.rot_state ? c.rot_state : "");
    jw_bool(&w, "in_turn", c.turn_active);
    jw_end(&w, '}');
    jw_end(&w, '}');

    /* Pole axis (pole_mount.h), on the pole only. The same head fields as
     * the IMU groups, so calib.html shows it the same way. */
    pole_mount_status_t pm;
    pole_mount_status(&pm);
    if (pm.active) {
        jw_obj(&w, "pole");
        jw_str(&w, "mode", pm.hold ? "hold" : "auto");
        jw_bool(&w, "applied", pm.applied);
        jw_bool(&w, "stored", pm.stored);
        jw_str(&w, "last", pm.note ? pm.note : "");
        jw_str(&w, "next_boot", pm.next_boot ? pm.next_boot : "");
        if (pm.accept_why) {
            jw_str(&w, "accept_refused", pm.accept_why);
        } else {
            jw_null(&w, "accept_refused");
        }
        jw_obj(&w, "use");
        jw_num(&w, "tilt_deg", (double)pm.use_tilt_deg, 2);
        jw_num(&w, "toward_deg", (double)pm.use_azim_deg, 0);
        jw_end(&w, '}');
        if (pm.stats.n_ep > 0 && pm.learned.ok) {
            jw_obj(&w, "learned");
            jw_num(&w, "tilt_deg", (double)pm.learned.tilt_deg, 2);
            jw_num(&w, "tilt_sd_deg", (double)pm.learned.tilt_sd_deg, 2);
            jw_num(&w, "toward_deg", (double)pm.learned.azim_deg, 0);
            jw_num(&w, "length_m", (double)pm.learned.len_m, 3);
            jw_num(&w, "length_sd_m", (double)pm.learned.len_sd_m, 3);
            jw_num(&w, "ant_height_m", (double)pm.ant_height_m, 3);
            jw_bool(&w, "check_ant_height", pm.len_differs);
            jw_num(&w, "rms_m", (double)pm.learned.rms_m, 3);
            jw_end(&w, '}');
        }
        jw_obj(&w, "data");
        jw_int(&w, "episodes", pm.stats.n_ep);
        jw_int(&w, "episodes_boot", pm.ep_boot);
        jw_int(&w, "dropped", pm.ep_rejected);
        jw_num(&w, "twist_deg", (double)pm.stats.twist_deg, 0);
        if (pm.last_rms_m >= 0.0f) {
            jw_num(&w, "last_rms_m", (double)pm.last_rms_m, 3);
            jw_num(&w, "last_twist_deg", (double)pm.last_twist_deg, 0);
        }
        jw_end(&w, '}');
        jw_end(&w, '}');
    }

    jw_end(&w, '}');
    if (!jw_ok(&w)) {
        static const char k_err[] = "{\"error\":\"calib JSON too long\"}";
        web_set_doc(WEB_DOC_CALIB, k_err, sizeof k_err - 1);
        return;
    }
    web_set_doc(WEB_DOC_CALIB, buf, w.len);
}
#endif

/* One TM171 batch from the front unit: its samples on the Pico clock in body
 * axes; to core 1 while the TM171 is the source. */
static void front_batch(const uint8_t *payload, size_t len, uint64_t t_arrival_us)
{
    flow_msg_imu_batch_t b;
    if (flow_link_decode_imu_batch(payload, len, &b) != 0) {
        s_fimu.st.bad++;
        return;
    }
    front_imu_sample_t smp[FLOW_IMU_BATCH_MAX];
    const unsigned k = front_imu_batch(&s_fimu, &b, t_arrival_us, smp);
    if (s_isrc.src != IMU_SRC_FRONT) return;
    for (unsigned i = 0; i < k; i++) {
        nav_imu_t n;
        memset(&n, 0, sizeof n);
        n.t_us = smp[i].t_us;
        n.dt_s = smp[i].dt_s;
        memcpy(n.acc, smp[i].acc, sizeof n.acc);
        memcpy(n.gyr, smp[i].gyr, sizeof n.gyr);
        nav_push_imu(&n);
        field_io_imu(&n);
        log_rec_imu(&n, false);
        paogi_gyro(n.gyr);
    }
}

/* The roof TM210 lost for APP_FRONT_IMU_BACKUP_AFTER_MS with the TM171 live
 * (and the backup on): core 1 switches to the TM171 and re-initialises with
 * its lever arm. Back to the TM210 once it has run for
 * APP_FRONT_IMU_BACKUP_BACK_MS, or at once if the TM171 is gone too. */
static void imu_source_poll(uint64_t now)
{
    const uint64_t fresh = APP_FRONT_IMU_FRESH_MS * 1000u;
    const bool roof_live = roof_imu_running() && s_last_imu.t_us != 0 &&
                           (now < s_last_imu.t_us || now - s_last_imu.t_us < fresh);
    const bool front_live = front_imu_fresh(&s_fimu, now, fresh);
    if (!imu_source_step(&s_isrc, now, roof_live, front_live, s_settings.front_imu_backup)) return;
    const imu_src_t want = s_isrc.src;
    nav_params_t p;
    nav_params_from_settings(&p, &s_settings);
    nav_set_params(&p);
    printf("[imu] source now the %s; the filter re-initialises\n",
           want == IMU_SRC_FRONT ? "front unit's TM171 (roof IMU lost)" : "roof IMU");
}

#if APP_WEB_BUILT
static uint64_t s_reboot_at;

#if APP_WIFI_STATIC
/* The Wi-Fi station's address, at boot and after every save. */
static void wifi_address_apply(const settings_t *s)
{
    web_addr_t a = { .dhcp = !settings_wifi_static(s) };
    memcpy(a.ip, s->wifi_ip, 4);
    memcpy(a.mask, s->wifi_mask, 4);
    memcpy(a.gw, s->wifi_gw, 4);
    memcpy(a.dns, s->wifi_dns, 4);
    web_set_address(&a);
}
#endif

/* Live fields: the filter settings go to core 1, which re-initialises; the
 * heading gate and baseline direction are read from s_settings on core 0. */
static void apply_live(const settings_t *s)
{
    nav_params_t old_p, new_p;
    nav_params_from_settings(&old_p, &s_settings);
    nav_params_from_settings(&new_p, s);
    if (memcmp(&old_p, &new_p, sizeof old_p) != 0) {
        nav_set_params(&new_p);
    }
    calib_psd(s);
    pole_mount_set_height(s->ant_height_m);
    {
        /* The same condition as at boot (main()): the learned axis also
         * when the antenna height or rodless is switched on live. */
        unsigned plat = settings_platform(&s_boot_settings);
        pole_mount_set_active(plat == APP_PLATFORM_POLE &&
                              (settings_ant_height(s, plat) > 0.0f || settings_rodless(s, plat)));
    }
    field_io_apply_settings(io_settings(s));
    eth_apply_settings(eth_settings(s));
#if APP_WIFI_STATIC
    wifi_address_apply(s);
#endif
    front_cfg_apply(io_settings(s));
    rtcm_src_set_mode(&s_rtcm_src, s->rtcm_src);
#if APP_NTRIP_BUILT
    if (s_ntrip_on) ntrip_client_apply(s, time_us_64());
#endif
#if !APP_NET_COPROC
    ntp_server_enable(&s_ntp, s->ntp_server != 0);
#endif
    sd_apply(s);
#if APP_UPLOAD
    upload_apply(s);
#endif
    if (s->nmea_usb != s_settings.nmea_usb) usb_nmea_apply(s);
    net_console_apply(s);
    {
        const float k = 0.017453293f;
        const float rpy[3] = { s->front_imu_rpy_deg[0] * k, s->front_imu_rpy_deg[1] * k, s->front_imu_rpy_deg[2] * k };
        front_imu_set_mount(&s_fimu, rpy);
    }
    s_settings = *s;
}

/* A command from the web config page (config_web.h). */
static void handle_config_cmd(uint64_t now)
{
    config_cmd_t cmd;
    if (!config_web_take(&cmd)) {
        return;
    }
    char res[160];
    switch (cmd.kind) {
    case CFG_CMD_SAVE: {
        uint64_t t0 = time_us_64();
        int rc = settings_save(&cmd.settings);
        unsigned long ms = (unsigned long)((time_us_64() - t0) / 1000u);
        if (rc != 0) {
            snprintf(res, sizeof res, "save failed: flash error %d; nothing changed", rc);
            break;
        }
        apply_live(&cmd.settings);
        s_settings_from_flash = true;
        snprintf(res, sizeof res, "saved as record %lu in %lu ms%s", (unsigned long)settings_seq(), ms,
                 settings_reboot_fields_differ(&s_settings, &s_boot_settings)
                     ? "; reboot to apply the antenna / platform / Wi-Fi changes" : "");
        break;
    }
    case CFG_CMD_DEFAULTS: {
        int rc = settings_erase();
        if (rc != 0) {
            snprintf(res, sizeof res, "erase failed: flash error %d; nothing changed", rc);
            break;
        }
        settings_t d;
        settings_defaults(&d);
        apply_live(&d);
        s_settings_from_flash = false;
        snprintf(res, sizeof res, "build defaults restored%s",
                 settings_reboot_fields_differ(&s_settings, &s_boot_settings)
                     ? "; reboot to apply the antenna / platform / Wi-Fi changes" : "");
        break;
    }
    case CFG_CMD_REBOOT:
        s_reboot_at = now + 500000u; /* lets the reply and the next poll go out */
        snprintf(res, sizeof res, "rebooting");
        break;
    case CFG_CMD_RECONFIGURE_GNSS:
        gnss_rx_reconfigure();
        snprintf(res, sizeof res, "GNSS receiver: full re-provision started");
        break;
    case CFG_CMD_RECONFIGURE_IMU:
        roof_imu_reconfigure();
        snprintf(res, sizeof res, "IMU: provisioning sequence started");
        break;
    case CFG_CMD_CALIB_RESET:
    case CFG_CMD_CALIB: {
        /* calib_reset is the factory reset of every group. */
        const bool all = cmd.kind == CFG_CMD_CALIB_RESET;
        int rc;
        if (!all && cmd.calib_group == POLE_MOUNT_GROUP) {
            /* The pole axis: its own record (pole_mount.h). */
            rc = pole_mount_action(cmd.calib_op, res, sizeof res);
        } else {
            rc = imu_calib_action(all ? IMU_CALIB_GROUPS : cmd.calib_group,
                                  all ? IMU_CALIB_OP_FACTORY : cmd.calib_op, res, sizeof res);
        }
        if (rc > 0) {
            nav_params_t p;
            nav_params_from_settings(&p, &s_settings);
            nav_set_params(&p);
        }
        publish_calib_json();
        break;
    }
    default:
        return;
    }
    printf("[config] %s\n", res);
    config_web_publish(&s_settings, &s_boot_settings, s_settings_from_flash, res);
}
#endif

/* Boot reports, kept out of main(): their status structs (about 1.3 KB)
 * would otherwise stay in main's frame under every call the loop makes. */
static __noinline void print_boot_calib(void)
{
    imu_calib_status_t cs;
    imu_calib_status(&cs);
    printf("[calib] %s (record %lu)", cs.boot_note, (unsigned long)cs.rec_seq);
    if (cs.applied) {
        printf(": b0 %.4f %.4f %.4f deg/s at %.0f C, k %.5f %.5f %.5f deg/s/C",
               (double)cs.use.b0[0] * DEG, (double)cs.use.b0[1] * DEG,
               (double)cs.use.b0[2] * DEG, (double)APP_CALIB_T_REF_C,
               (double)cs.use.k[0] * DEG, (double)cs.use.k[1] * DEG,
               (double)cs.use.k[2] * DEG);
    }
    printf("\n");
    printf("[calib] accelerometer: %s", cs.acc_boot_note);
    if (cs.acc_applied) {
        const float *q = cs.acc_use.p;
        printf(" (%lu poses): scale %.4f %.4f %.4f  mis %.3f %.3f %.3f deg  bias %.4f %.4f %.4f m/s2",
               (unsigned long)cs.acc_poses, (double)q[ACAL_SX], (double)q[ACAL_SY],
               (double)q[ACAL_SZ], (double)q[ACAL_MXY] * DEG, (double)q[ACAL_MXZ] * DEG,
               (double)q[ACAL_MYZ] * DEG, (double)q[ACAL_BX], (double)q[ACAL_BY],
               (double)q[ACAL_BZ]);
    }
    printf("\n");
    printf("[calib] magnetometer: %s\n", cs.mag_boot_note);
    printf("[calib] gyro matrix: %s", cs.gyr_m_boot_note);
    if (cs.gyr_m_applied) {
        const float *g = cs.gyr_m;
        printf(": %.5f %.5f %.5f / %.5f %.5f %.5f / %.5f %.5f %.5f", (double)g[0], (double)g[1],
               (double)g[2], (double)g[3], (double)g[4], (double)g[5], (double)g[6], (double)g[7],
               (double)g[8]);
    }
    printf("\n");
}

static __noinline void print_boot_pole(void)
{
    pole_mount_status_t ps;
    pole_mount_status(&ps);
    printf("[calib] pole axis: %s (record %lu)", ps.note, (unsigned long)ps.rec_seq);
    if (ps.applied) {
        printf(": tilt %.2f deg toward %.0f deg in the IMU x/y", (double)ps.use_tilt_deg,
               (double)ps.use_azim_deg);
    }
    printf("\n");
}

/* The document builders for a rebuild (web_set_doc_source()). */
static void status_source(void) { publish_status_json(time_us_64(), s_status_baro_hz); }

static void config_source(void)
{
    config_web_publish(&s_settings, &s_boot_settings, s_settings_from_flash, NULL);
}

int main(void)
{
    fault_guard_init_core0(); /* a stack overflow faults and reboots (fault_guard.h) */
    mem_stats_init(); /* paint core 0's stack first, while it is shallow */
    reset_reason_init();
    stdio_init_all();

    /* Give a terminal a moment to attach, so the provisioning log is seen. */
    absolute_time_t usb_until = make_timeout_time_ms(USB_WAIT_MS);
    while (!stdio_usb_connected() && !time_reached(usb_until)) {
        sleep_ms(10);
    }
    printf("\nOpenGINS demo: TM210 + UM98x or ZED-F9P + BMP581 -> INSLIB nav_suite\n");
    printf("firmware %s (%s) for %s, reset: %s (CHIP_RESET 0x%08lx)\n", app_fw_version, app_fw_date,
           APP_BOARD_NAME, reset_reason(), (unsigned long)reset_reason_raw());
#if APP_OTA
    ota_init(); /* the partition, and whether this boot is on trial (ota.h) */
#if APP_NET_COPROC
    ota_link_init(); /* the update comes through the coprocessor */
#endif
#endif

    /* Settings from flash, or the build defaults. A record that fails the
     * range check (e.g. written by an older build) is not used. */
    s_settings_from_flash = settings_load(&s_settings);
    const char *bad = settings_validate(&s_settings);
    if (bad != NULL) {
        printf("[settings] saved record rejected (%s), using defaults\n", bad);
        settings_defaults(&s_settings);
        s_settings_from_flash = false;
    }
    s_boot_settings = s_settings;
    printf("[settings] %s", s_settings_from_flash ? "loaded from flash" : "build defaults");
    if (s_settings_from_flash && settings_loaded_version() != SETTINGS_VERSION) {
        printf(" (version %u record, newer fields at their defaults until the next save)", settings_loaded_version());
    }
    printf("; flow camera %.2f m, image top %.0f deg, lever %.2f %.2f %.2f m\n", (double)s_settings.flow_height_m,
           (double)s_settings.flow_cam_yaw_deg, (double)s_settings.flow_leverarm_m[0],
           (double)s_settings.flow_leverarm_m[1], (double)s_settings.flow_leverarm_m[2]);
    printf("[settings] antenna height over ground %.3f m%s\n", (double)s_settings.ant_height_m,
           settings_ant_height(&s_settings, settings_platform(&s_boot_settings)) > 0.0f ? " (output is the ground point)"
           : (s_settings.ant_height_m > 0.0f ? " (not used on this platform)" : " (output is the antenna)"));
    if (settings_rodless(&s_settings, settings_platform(&s_boot_settings))) {
        printf("[settings] pole length from the lidar (rodless), offset %.3f m below the antenna; "
               "the antenna height is not used\n", (double)s_settings.lidar_offset_m);
    }
    printf("[settings] sensors: baro %s  mag %s  flow %s  wheel %s%s\n", s_settings.sensor_baro ? "on" : "off",
           s_settings.sensor_mag ? "on" : "off", io_settings(&s_settings)->sensor_flow ? "on" : "off",
           io_settings(&s_settings)->sensor_wheel ? "on" : "off",
           settings_platform(&s_boot_settings) == APP_PLATFORM_POLE ? " (flow and wheel always off on the pole)" : "");

    /* Learned gyro calibration: this boot's correction, before nav_start(). */
    imu_calib_init(s_settings.gyr_psd, s_settings.acc_psd, settings_platform(&s_settings));
    print_boot_calib();

    /* Pole axis (pole_mount.h): this boot's axis, before nav_start(). */
    {
        unsigned plat = settings_platform(&s_boot_settings);
        float h = settings_ant_height(&s_settings, plat);
        /* Rodless keeps the learned axis (the lidar looks down it); no
         * planted episodes come then, so nothing new is learned. */
        pole_mount_init(plat == APP_PLATFORM_POLE && (h > 0.0f || settings_rodless(&s_settings, plat)),
                        s_settings.ant_height_m);
        print_boot_pole();
    }

#if APP_WEB_BUILT
#if APP_WEB_MODE == APP_WEB_SWITCH
    /* Production: the web-mode switch is read once, here. Pulled to GND =
     * Wi-Fi on for this boot; open (internal pull-up) = off, so the radio,
     * its current draw and its interrupts stay away from the filter. */
    gpio_init(PIN_WEB_MODE_SWITCH);
    gpio_set_dir(PIN_WEB_MODE_SWITCH, GPIO_IN);
    gpio_pull_up(PIN_WEB_MODE_SWITCH);
    sleep_ms(2); /* let the pull-up charge the switch wiring */
    s_web_on = !gpio_get(PIN_WEB_MODE_SWITCH);
    printf("[web] web-mode switch (GP%d) %s: Wi-Fi %s\n", PIN_WEB_MODE_SWITCH,
           s_web_on ? "to GND" : "open", s_web_on ? "on" : "off");
#else
    s_web_on = true;
#endif
    if (s_web_on) {
        /* Before the sensor UARTs start: loading the CYW43439 firmware blocks for
         * a few hundred ms, longer than the IMU ring holds. The join itself runs
         * in the background from web_poll(). */
        const web_config_t web_cfg = {
            .mode = s_settings.wifi_mode == APP_WIFI_AP  ? WEB_NET_AP :
                    s_settings.wifi_mode == APP_WIFI_STA ? WEB_NET_STA : WEB_NET_AUTO,
            .ssid = s_settings.sta_ssid, .password = s_settings.sta_password,
            .ap_ssid = APP_WIFI_AP_SSID, .ap_fallback_s = APP_WIFI_AP_FALLBACK_S,
            .hostname = APP_WEB_HOSTNAME,
            .console_port = s_settings.net_console ? s_settings.net_console_port : 0,
        };
        uint64_t t_web = time_us_64();
#if APP_WIFI_STATIC
        wifi_address_apply(&s_settings);
#endif
        bool web_ok = web_init(&web_cfg);
#if APP_FRONT_WIFI
        if (web_ok) {
            front_wifi_init();
            ntp_wifi_init(&s_ntp);
        }
#endif
        config_web_init();
        /* Rebuilds once a document can go (web.h; on the main unit of the
         * split none is kept, so each needs its builder). */
        web_set_doc_source(WEB_DOC_STATUS, status_source);
        web_set_doc_source(WEB_DOC_CALIB, publish_calib_json);
        web_set_doc_source(WEB_DOC_CONFIG, config_source);
        config_web_publish(&s_settings, &s_boot_settings, s_settings_from_flash, NULL);
        s_lwip_up = web_ok && !APP_NET_COPROC; /* no lwIP on the main unit */
#if APP_NTRIP_BUILT
        if (web_ok) {
            /* Its session waits for a network; started by the settings. */
            ntrip_client_init(rtcm_from_ntrip);
            s_ntrip_on = true;
            ntrip_client_apply(&s_settings, time_us_64());
        }
#endif
        printf("[web] init %s in %lu ms\n", web_ok ? "done" : "failed",
               (unsigned long)((time_us_64() - t_web) / 1000u));
    }
    net_console_init(s_lwip_up);
#else
    net_console_init(false);
#endif
    /* The USB port's stream on TCP (plans/network-serial-port.md): on lwIP
     * when it runs, on the W5500's own socket when Ethernet is up. */
    net_console_apply(&s_settings);

#if APP_BT_BUILT
    /* Bluetooth to SW Maps on the survey pole, with or without Wi-Fi; also
     * before the sensor UARTs, since starting the radio blocks. */
    if (settings_platform(&s_boot_settings) == APP_PLATFORM_POLE) {
        uint64_t t_bt = time_us_64();
#if APP_NET_COPROC
        s_bt_on = bt_init(rtcm_from_bt); /* on the coprocessor */
#else
        s_bt_on = radio_init() && bt_init(rtcm_from_bt);
#endif
        printf("[bt] Bluetooth LE (NUS) %s in %lu ms\n", s_bt_on ? "started" : "failed",
               (unsigned long)((time_us_64() - t_bt) / 1000u));
    } else {
        printf("[bt] off: Bluetooth runs on the survey pole platform only\n");
    }
#endif

    /* The roof IMU on GP0 / GP1: a TM210 on UART0, or an ISM330DHCX on
     * I2C0 (roof_imu.h); found before UART0 takes the pins. */
    roof_imu_set_raw_fn(raw_ism330);
    const bool imu_uart = roof_imu_detect() == IMU_TYPE_TM210;
    nav_params_set_roof_imu(roof_imu_type());
    calib_psd(&s_settings);
    if ((imu_uart && !uart_dma_init(&s_imu_port, PIN_TM210_UART, PIN_TM210_TX, PIN_TM210_RX, TM210_BAUD,
                                    s_imu_rx, IMU_RX_BITS, s_imu_tx, IMU_TX_BITS)) ||
        !uart_dma_init(&s_gnss_port, PIN_UM980_UART, PIN_UM980_TX, PIN_UM980_RX, UM980_BAUD,
                       s_gnss_rx, GNSS_RX_BITS, s_gnss_tx, GNSS_TX_BITS)) {
        panic("no free DMA channel");
    }

    const tm210_config_t imu_cfg = { .acc_is_gravity = APP_TM210_ACC_IS_GRAVITY, .verbose = true };
    /* The antenna-mode setting: build default, or the web page's saved value. */
    const bool dual_set = s_settings.antenna_dual != 0;
    printf("GNSS antenna mode setting: %s\n", dual_set ? "dual" : "single");
    printf("platform setting: %s (INS course yaw: %s)\n",
           settings_platform_name(settings_platform(&s_settings)),
           settings_platform(&s_settings) == APP_PLATFORM_TRACTOR
               ? (dual_set ? "no, dual-antenna heading" : "yes, single antenna")
               : "no, not on this platform");
    printf("INS height from: %s (setting %s)\n",
           settings_ins_gnss_height(&s_settings, settings_platform(&s_settings)) ? "GNSS" : "barometer",
           settings_height_src_name(s_settings.height_src));
    /* The platform in effect since boot, as for the other platform choices. */
    s_paogi_on = settings_platform(&s_boot_settings) == APP_PLATFORM_TRACTOR;
    if (s_paogi_on) {
        /* Not at the line start: readers take lines starting with $ as NMEA. */
        printf("[paogi] sent on USB at 10 Hz (USB command 'paogi off' stops it)\n");
    }
    printf("[eth] W5500 Ethernet setting: %s\n",
           s_settings.eth_fitted ? "fitted ($PAOGI to the subnet broadcast, RTCM in)" : "not fitted");

    /* The F9P's dynamic model by the platform in effect since boot
     * (plans/gnss-ublox-f9p.md). */
    uint8_t dyn;
    switch (settings_platform(&s_boot_settings)) {
    case APP_PLATFORM_TRACTOR:    dyn = UBX_DYN_AUTOMOTIVE;  break;
    case APP_PLATFORM_MULTIROTOR: dyn = UBX_DYN_AIRBORNE_2G; break;
    case APP_PLATFORM_FIXED_WING: dyn = UBX_DYN_AIRBORNE_4G; break;
    default:                      dyn = UBX_DYN_PEDESTRIAN;  break;
    }
    const gnss_rx_config_t gnss_cfg = {
        .pps_pin = PIN_UM980_PPS, .dual_antenna = dual_set, .f9p_dyn_model = dyn,
        .nmea_line = gnss_nmea_line,
    };
    if (imu_uart) {
        roof_imu_start_tm210(&s_imu_port, &imu_cfg);
    }
    gnss_rx_init(&s_gnss_port, &gnss_cfg);
    gnss_time_init(&s_gtime); /* the SD card's file times; on one board also NTP */
#if !APP_NET_COPROC
    ntp_server_init(&s_ntp, &s_gtime);
    ntp_server_enable(&s_ntp, s_settings.ntp_server != 0);
#endif
    /* Off in the settings: not started; switching it on later starts it
     * through the retry below. */
    s_baro_ok = s_settings.sensor_baro ? baro_start() : false;
    lidar_range_init(&s_lidar_rng, APP_LIDAR_WINDOW_US, APP_LIDAR_MAX_AGE_US);
    field_io_init();
    field_io_apply_settings(io_settings(&s_settings));
    rtcm_src_init(&s_rtcm_src, (uint64_t)APP_RTCM_SRC_HOLD_S * 1000000u);
    rtcm_src_set_mode(&s_rtcm_src, s_settings.rtcm_src);
    front_link_init(field_io_link_frame);
#if APP_NET_COPROC
    svc_link_front_init(); /* the front unit through the coprocessor */
#endif
    eth_init(rtcm_from_eth);
#if !APP_NET_COPROC
    eth_set_ntp(&s_ntp);
#endif
    field_io_set_clock(front_link_clock, NULL);
    {
        const float k = 0.017453293f;
        front_imu_config_t fc = {
            .mount_rpy_rad = { s_settings.front_imu_rpy_deg[0] * k, s_settings.front_imu_rpy_deg[1] * k,
                               s_settings.front_imu_rpy_deg[2] * k },
            .tilt_tau_s = APP_FRONT_TILT_TAU_S, .acc_gate = APP_FRONT_TILT_ACC_GATE,
            .free_latency_us = APP_FRONT_IMU_FREE_LATENCY_US,
        };
        front_imu_init(&s_fimu, &fc);
        front_imu_set_clock(&s_fimu, front_link_clock, NULL);
        field_io_set_imu_batch_fn(front_batch);
    }
    eth_apply_settings(io_settings(&s_settings));
    front_cfg_apply(io_settings(&s_settings));
    log_rec_init();
    usb_log_init();
    usb_log_set_rtcm(rtcm_from_usb);
    if (!sd_log_init(sd_config_records, sd_fattime)) printf("[sd] no free DMA channel: SD log off\n");
    sd_apply(&s_settings);
#if APP_UPLOAD
    upload_init();
    upload_apply(&s_settings);
#endif
    usb_nmea_apply(&s_settings);

    nav_antenna_t ant_sent = dual_set ? NAV_ANT_DUAL : NAV_ANT_SINGLE;
    nav_params_t np;
    nav_params_from_settings(&np, &s_settings);
    nav_start(ant_sent, &np);

    uint64_t next_status = time_us_64() + STATUS_PERIOD_US;
    uint64_t next_baro_try = time_us_64() + BARO_RETRY_US;
    uint64_t next_lidar_try = 0; /* started from the loop, at once when rodless */
    cpu_load_init(&s_load0, clock_get_hz(clk_sys), CPU_LOAD_SHIFT_CORE0);
    die_temp_init();
    s_die_c = die_temp_read();
    bool worked = false; /* this pass did work (cpu_load.h) */

    for (;;) {
        cpu_load_pass(&s_load0, worked);
        worked = false;

        /* IMU: every sample goes to core 1. */
        imu_sample_t is;
        while (roof_imu_poll(&is)) {
            nav_imu_t n;
            imu_info_t ii;
            roof_imu_info(&ii);
            imu_calib_push(&is, &ii); /* raw, before the correction */
            glue_imu_to_nav(&is, &ii, &n);
            if (s_isrc.src == IMU_SRC_ROOF) {
                nav_push_imu(&n);
                field_io_imu(&n);
                log_rec_imu(&n, is.gap);
                paogi_gyro(n.gyr);
            }
            noise_push(&is);
            s_last_imu = is;
            worked = true;
        }
        if (imu_uart) {
            raw_tap(&s_imu_port, &s_tap_imu, LOG_RAW_IMU); /* the ISM330DHCX's: raw_ism330() */
        }
        imu_source_poll(time_us_64());

        /* GNSS: epochs flow once the receiver is configured. */
        um980_nav_t gn;
        um980_heading_t gh;
        gtime_pps();
        for (;;) {
            bool have_nav = gnss_rx_poll(&gn);
            if (gnss_rx_take_heading(&gh)) {
                glue_heading(&gh, &s_settings);
                log_rec_heading(&gh);
                s_last_hdg = gh;
                s_have_hdg = true;
                worked = true;
            }
            if (!have_nav) {
                break;
            }
            gtime_pps();
            gnss_time_epoch(&s_gtime, gn.week, gn.tow_ms, gn.t_valid_us, gn.t_from_pps,
                            gn.sol_status == UM980_SOL_COMPUTED, gn.leap_s);
#if APP_NET_COPROC
            /* The second's label for the coprocessor's NTP server (co_ntp.h). */
            svc_link_gnss_epoch(gn.week, gn.tow_ms, gn.t_valid_us, gn.t_from_pps,
                                gn.sol_status == UM980_SOL_COMPUTED, gn.leap_s);
#endif
            glue_gnss(&gn);
            log_rec_gnss(&gn);
            field_io_gnss(&gn);
            s_last_nav = gn;
            s_have_nav = true;
#if APP_NTRIP_BUILT
            if (s_ntrip_on) {
                gnss_rx_stats_t ns;
                gnss_rx_stats(&ns);
                ntrip_client_note_fix(&gn, gga_quality(gn.pos_type), ns.dop_valid ? ns.hdop : 0.0f);
            }
#endif
            if (gn.pos_usable) {
                s_undulation_m = gn.undulation_m;
                s_have_undulation = true;
            }
            worked = true;
        }
        raw_tap(&s_gnss_port, &s_tap_gnss, LOG_RAW_GNSS);
        /* Once the receiver is identified, the filter follows the effective
         * mode. That differs from the setting only when dual is set and a
         * UM980 is fitted. */
        if (gnss_rx_kind() != GNSS_RX_SEARCH) {
            nav_antenna_t ant = gnss_rx_dual() ? NAV_ANT_DUAL : NAV_ANT_SINGLE;
            if (ant != ant_sent) {
                ant_sent = ant;
                nav_set_antenna_mode(ant);
            }
        }

        /* Barometer. */
        uint64_t now = time_us_64();

        /* Gyro calibration: identity check and saving. Another IMU than
         * the record's: restart the filter without the correction. */
        imu_info_t calib_ii;
        roof_imu_info(&calib_ii);
        if (imu_calib_poll(now, &calib_ii)) {
            nav_params_t p;
            nav_params_from_settings(&p, &s_settings);
            nav_set_params(&p);
        }

        if (!s_settings.sensor_baro) {
            /* Switched off: not polled (a running BMP581 keeps sampling on
             * its own, unread). */
        } else if (s_baro_ok) {
            bmp581_sample_t bs;
            if (bmp581_poll(&s_baro, &bs)) {
                nav_baro_t b = { .t_us = bs.t_us, .pressure_pa = bs.pressure_pa };
                nav_push_baro(&b);
                log_rec_baro(bs.t_us, bs.pressure_pa, bs.temperature_c);
                s_last_baro = bs;
                worked = true;
            } else if (bmp581_stuck(&s_baro, now) && now >= next_baro_try) {
                /* The first attempt right away, then one per BARO_RETRY_US. */
                int rc = bmp581_reinit(&s_baro);
                printf("[bmp581] reads failing or no data: re-init %s\n",
                       rc == BMP581_OK ? "ok" : bmp581_strerror(rc));
                next_baro_try = time_us_64() + BARO_RETRY_US;
            }
        } else if (now >= next_baro_try) {
            s_baro_ok = baro_start();
            next_baro_try = now + BARO_RETRY_US;
        }

        /* The rodless pole's lidar: polled only while rodless (a running
         * TF-Luna keeps ranging on its own, unread). */
        if (!settings_rodless(&s_settings, settings_platform(&s_boot_settings))) {
            /* not used */
        } else if (s_lidar_ok) {
            tfluna_sample_t ls;
            if (tfluna_poll(&s_lidar, now, &ls)) {
                lidar_range_push(&s_lidar_rng, ls.t_us, ls.range_m, ls.status == TFLUNA_OK_RANGE);
                log_rec_lidar(ls.t_us, ls.range_m, ls.amp, (uint8_t)ls.status);
                s_last_lidar = ls;
                s_have_lidar = true;
                worked = true;
            } else if (tfluna_stuck(&s_lidar, now) && now >= next_lidar_try) {
                /* Settings refused (verify()) or reads failing: say which. */
                static uint32_t s_cfg_err_seen;
                bool refused = s_lidar.stats.config_errors != s_cfg_err_seen;
                s_cfg_err_seen = s_lidar.stats.config_errors;
                int rc = tfluna_reinit(&s_lidar);
                printf("[tfluna] %s: re-init %s\n",
                       refused ? "mode / enable / rate not taken (read back wrong)" : "reads failing",
                       rc == TFLUNA_OK ? "written, checked at the next poll" : tfluna_strerror(rc));
                if (rc != TFLUNA_OK) s_lidar_ok = false;
                next_lidar_try = time_us_64() + APP_LIDAR_RETRY_US;
            }
        } else if (now >= next_lidar_try) {
            s_lidar_ok = lidar_start();
            next_lidar_try = time_us_64() + APP_LIDAR_RETRY_US;
        }

        /* Wheel-speed edges and the flow link (field_io.h), then the USB
         * log: the filter output when core 1 published, commands, sending. */
        worked |= field_io_poll(now);
        if (log_rec_wants(LOG_NAV) || log_rec_wants(LOG_NAV_DEBUG)) {
            /* At 10 Hz also while core 1 publishes faster for the NMEA
             * stream, so the log's NAV records keep their rate. */
            static uint32_t s_nav_seq;
            static uint64_t s_nav_last;
            uint32_t seq = nav_output_seq();
            if (seq != s_nav_seq) {
                s_nav_seq = seq;
                nav_output_t o;
                nav_get_output(&o);
                if (out_due(&s_nav_last, o.t_us, OUT_10HZ_US, s_pub_us / 2u)) {
                    log_rec_nav(&o);
                    log_rec_nav_debug(&o);
                }
            }
        }
        log_rec_poll(now);
        worked |= net_console_poll(now);
        worked |= usb_log_poll(now);
        worked |= sd_log_poll(now);
        worked |= eth_poll(now);
#if APP_BT_BUILT
        if (s_bt_on) {
            worked |= bt_poll(now);
        }
#endif
#if APP_FRONT_WIFI
        if (s_web_on) {
            worked |= front_wifi_poll();
            worked |= ntp_wifi_poll();
        }
#endif
        /* The front camera unit on either network (front_link.h): clock
         * sync, its settings, the discovery beacon. */
        worked |= front_link_poll(now);
        /* Always: it also sets core 1's publish period back to 10 Hz once
         * the fast NMEA stream has nowhere to go. */
        worked |= output_poll(now);

        /* Survey pole: episode records for the pole-axis fit. */
        {
            pole_episode_t ep;
            while (nav_pop_pole_episode(&ep)) {
                pole_mount_add(&ep);
                worked = true;
            }
            pole_mount_poll(now);
        }

        /* INSLIB messages from core 1. */
        char msg[200]; /* LOG_MSG_LEN in nav_core1.c */
        while (nav_pop_log(msg, sizeof msg)) {
            printf("[inslib] %s\n", msg);
            worked = true;
        }

#if APP_WEB_BUILT
        if (s_web_on) {
            web_poll(now);
            handle_config_cmd(now);
        }
#if APP_NTRIP_BUILT
        if (s_ntrip_on) {
            worked |= ntrip_client_poll(now);
        }
#endif
#if APP_OTA
        /* Also with the web server off at run time: the buy must happen. */
        worked |= ota_poll(now);
#endif
        if (s_reboot_at != 0 && now >= s_reboot_at) {
            printf("[config] reboot\n");
            watchdog_reboot(0, 0, 0);
            for (;;) {
                tight_loop_contents();
            }
        }
#endif

        /* The 1 Hz status, in three loop passes (the USB text, /status.json,
         * the calibration JSON) so no single pass holds the others up for
         * all of it. The second and third use the figures the first rolled. */
        static uint8_t s_status_stage;
        if (s_status_stage == 0 && now >= next_status) {
            static uint32_t s_baro_prev;
            s_status_baro_hz = bmp581_stats(&s_baro)->samples - s_baro_prev;
            s_baro_prev = bmp581_stats(&s_baro)->samples;
            static uint32_t s_lidar_prev;
            s_lidar_hz = s_lidar.stats.samples - s_lidar_prev;
            s_lidar_prev = s_lidar.stats.samples;

            cpu_load_take(&s_load0, now, &s_load0_res);
            s_die_c = die_temp_read();
            worked = true;
            nav_queue_drops_settle();
            noise_roll();
            mag_roll();
            field_io_roll(now);
            print_status(now, s_status_baro_hz);
            next_status += STATUS_PERIOD_US;
            s_status_stage = 1;
        } else if (s_status_stage == 1) {
#if APP_WEB_BUILT
            if (s_web_on) {
                publish_status_json(now, s_status_baro_hz);
            }
#endif
            worked = true;
            s_status_stage = 2;
        } else if (s_status_stage == 2) {
#if APP_WEB_BUILT
            if (s_web_on) {
                publish_calib_json();
            }
#endif
            worked = true;
            s_status_stage = 0;
        }
    }
}
