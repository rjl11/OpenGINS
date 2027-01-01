/*
 * User settings: defaults from app_config.h / cmake, overridden by the copy
 * saved in flash from the web config page (plans/web-config-server.md,
 * "Configuration page" and "Storing configuration").
 *
 * Flash layout: the last two 4 KB sectors, written alternately. Each holds
 * one record (header with a sequence number and a CRC, then the struct); the
 * valid record with the higher sequence number wins, so a power cut during a
 * save leaves the previous one.
 *
 * Core 0 only.
 */
#ifndef SETTINGS_H
#define SETTINGS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "flow_link.h"

#define SETTINGS_SSID_MAX   32
#define SETTINGS_PW_MAX     63

/* Bump SETTINGS_VERSION whenever this struct changes: a record with another
 * version is ignored and the defaults are used, unless settings_load()
 * migrates it. Add new fields at the end, so an older record is a prefix
 * and can be migrated: version 1 (140 bytes, up to platform_p1), version 2
 * (160 bytes, up to the flow geometry), version 3 (164 bytes, up to the
 * sensors fitted), version 4 (168 bytes, up to the dead-reckoning
 * window), version 5 (172 bytes, up to the antenna height), version 6
 * (176 bytes, up to the height source), version 7 (188 bytes, up to the
 * offset filter), version 8 (192 bytes, up to the GNSS position
 * decimation), version 9 (196 bytes, up to the offset barometer sigma),
 * version 10 (212 bytes, up to the correction source) and version 11 (224
 * bytes, up to the front TM171 mounting) and version 12 (244 bytes, the same
 * size as version 13: nmea_usb took tail padding) and version 13 (244 bytes,
 * up to nmea_usb) and version 14 (248 bytes, up to the lidar offset) and
 * version 15 (252 bytes, up to the NMEA UDP port) and version 16 (256 bytes,
 * up to the NTP server; the SD log fields took its tail padding) and
 * version 17 (260 bytes, up to the SD file size) and version 18 (264 bytes,
 * up to the raw observation rate; the NTRIP switches took its tail padding)
 * and version 19 (480 bytes, up to the NTRIP password) and version 20 (484
 * bytes, up to the network console's port) and version 21 (504 bytes, up to
 * the Wi-Fi addresses; the upload's switches took its tail padding) and
 * version 22 (608 bytes, up to the upload's key) are read with the newer
 * fields at their defaults.
 * (platform_p1 was added without a bump: see there.) */
#define SETTINGS_VERSION    23
#define SETTINGS_V1_SIZE    140u
#define SETTINGS_V2_SIZE    160u
#define SETTINGS_V3_SIZE    164u
#define SETTINGS_V4_SIZE    168u
#define SETTINGS_V5_SIZE    172u
#define SETTINGS_V6_SIZE    176u
#define SETTINGS_V7_SIZE    188u
#define SETTINGS_V8_SIZE    192u
#define SETTINGS_V9_SIZE    196u
#define SETTINGS_V10_SIZE   212u
#define SETTINGS_V11_SIZE   224u
#define SETTINGS_V12_SIZE   244u
#define SETTINGS_V12_FIELDS 241u /* where nmea_usb starts: v12's bytes past it are padding */
#define SETTINGS_V13_SIZE   244u
#define SETTINGS_V13_FIELDS 242u /* where pole_len_src starts: v13's bytes past it are padding */
#define SETTINGS_V14_SIZE   248u
#define SETTINGS_V15_SIZE   252u
#define SETTINGS_V16_SIZE   256u
#define SETTINGS_V16_FIELDS 253u /* where sd_log starts: v16's bytes past it are padding */
#define SETTINGS_V17_SIZE   260u
#define SETTINGS_V18_SIZE   264u
#define SETTINGS_V18_FIELDS 261u /* where ntrip_on starts: v18's bytes past it are padding */
#define SETTINGS_V19_SIZE   480u
#define SETTINGS_V20_SIZE   484u
#define SETTINGS_V21_SIZE   504u
#define SETTINGS_V21_FIELDS 502u /* where upl_on starts: v21's bytes past it are padding */
#define SETTINGS_V22_SIZE   608u

/* settings_t.nmea_rate_hz: the rates allowed, each a divisor of core 1's
 * 10 Hz publish or a multiple of it whose period divides 100 ms
 * (nav_set_publish_period()). */
#define SETTINGS_NMEA_RATES { 1, 2, 5, 10, 20, 50 }

/* settings_t.pole_len_src */
#define SETTINGS_POLE_LEN_FIXED 0 /* the rod: ant_height_m                   */
#define SETTINGS_POLE_LEN_LIDAR 1 /* rodless: the TF-Luna's range, plans/rodless-pole.md */

/* settings_t.ntrip_mode */
#define SETTINGS_NTRIP_MODE_NTRIP 0 /* an NTRIP caster: request, reply, then the stream */
#define SETTINGS_NTRIP_MODE_TCP   1 /* a plain TCP stream of RTCM (RTKBase / str2str TCP server) */
#define SETTINGS_NTRIP_HOST_MAX   63
#define SETTINGS_NTRIP_STR_MAX    47 /* mount point, user, password */

/* settings_t.upl_* */
#define SETTINGS_UPL_HOST_MAX 63
#define SETTINGS_UPL_KEY_LEN  32
#define SETTINGS_UPL_ASKED    0 /* summaries, and the logs the server asks for */
#define SETTINGS_UPL_ALL      1 /* every log */

/* settings_t.eth_addr, wifi_addr: where a network's IPv4 address comes from */
#define SETTINGS_ADDR_STATIC 0
#define SETTINGS_ADDR_DHCP   1

/* settings_t.height_src: where the INS takes its height from. */
#define SETTINGS_HEIGHT_AUTO 0 /* by platform: GNSS on a survey pole, else the barometer */
#define SETTINGS_HEIGHT_BARO 1 /* the barometer (INSLIB's choice when one streams) */
#define SETTINGS_HEIGHT_GNSS 2 /* the GNSS height (INSLIB baro_height_disable) */

typedef struct {
    /* Filter: applied live, the filter re-initialises. */
    float leverarm_m[3];         /* GNSS antenna from the IMU, body FRD */
    float acc_psd;               /* (m/s^2)^2/Hz */
    float gyr_psd;               /* (rad/s)^2/Hz */
    float gyr_bias_rw;           /* rad/s/sqrt(s) */
    float acc_bias_rw;           /* m/s^2/sqrt(s) */
    float automotive_min_speed;  /* m/s, 0 = INSLIB default */

    /* Dual-antenna heading: applied live on core 0. */
    float baseline_yaw_deg;
    float baseline_gate_m;

    /* Applied after a reboot. */
    uint8_t antenna_dual;        /* 0 single, 1 dual */
    uint8_t wifi_mode;           /* APP_WIFI_AUTO / _STA / _AP */
    char sta_ssid[SETTINGS_SSID_MAX + 1];
    char sta_password[SETTINGS_PW_MAX + 1]; /* "" = open network */
    /* APP_PLATFORM_* + 1. It sits in what was padding, so the struct keeps
     * its size and older records read 0 = the build default. Use
     * settings_platform(). */
    uint8_t platform_p1;

    /* Version 2. Optical-flow camera geometry (core/flow_nav.h): applied live
     * on core 0, the filter keeps running. */
    float flow_height_m;         /* lens above level ground */
    float flow_cam_yaw_deg;      /* image top from body forward, clockwise from above */
    float flow_leverarm_m[3];    /* camera from the IMU, body FRD */

    /* Version 3. Sensors fitted, 1 = on: not every vehicle has every sensor.
     * Applied live; the barometer and the magnetometer restart the filter. */
    uint8_t sensor_baro;         /* BMP581: polled and fed to INSLIB */
    uint8_t sensor_mag;          /* TM210 magnetometer fed to INSLIB */
    uint8_t sensor_flow;         /* optical flow into INSLIB */
    uint8_t sensor_wheel;        /* wheel / ground-speed pulse inputs */

    /* Version 4. Longest dead reckoning after the last GNSS position, s,
     * 0 = INSLIB default (10 s). Applied live without a filter restart. */
    float max_deadreckoning_s;

    /* Version 5. Tractor and survey pole only: GNSS antenna above the
     * ground along the body down axis, m, 0 = output the antenna position.
     * Applied live on core 0 (the output position only). */
    float ant_height_m;

    /* Version 6. Height source of the INS, SETTINGS_HEIGHT_*. INSLIB picks
     * it when the INS starts, so a change restarts the filter (live, no
     * reboot). Only matters while the barometer streams: without one the
     * INS uses the GNSS height anyway. Use settings_ins_gnss_height(). */
    uint8_t height_src;

    /* Version 7. INSLIB's offset filter (local_gnss_alt: the barometer's
     * offset to the ellipsoid, the absolute height during an outage, and
     * with the barometric INS height also the drift taken back off the
     * published ellipsoid height), with either height source.
     * 0 = INSLIB's default. Defaults
     * APP_HEIGHT_OFFSET_*. A change restarts the filter. */
    float offset_interval_s;     /* min_update_interval_sec, INSLIB 10 s */
    float offset_inflation;      /* stddev_inflation_factor, INSLIB 3 */
    float offset_rw_mps;         /* rw_stddev_mps [m/sqrt(s)], INSLIB 0.3 */

    /* Version 8. INSLIB gnss_pos_decimation: the GNSS position on 1 of
     * every N fused epochs, the velocity alone on the others. A whole
     * number 0 .. 100 (a float, so it goes through the web form's number
     * fields); 0 = INSLIB's default (1). Default APP_GNSS_POS_DECIMATION.
     * Applied live, no filter restart. */
    float gnss_pos_decim;

    /* Version 9. The offset filter's barometer 1-sigma per pair
     * (local_gnss_cfg.local_stddev_m) [m], used only with the barometric
     * INS height (INSLIB's default with the GNSS height); 0 = INSLIB's default
     * (INS_DEFAULT_BARO_STDDEV_M, 2 m). Default APP_HEIGHT_OFFSET_BARO_SD_M.
     * A change restarts the filter. */
    float offset_baro_sd_m;

    /* Version 10. W5500 Ethernet (app/eth.h, plans/ethernet-w5500-agopenweb.md):
     * fitted or not (1 = on; off leaves its pins alone), and the static IPv4
     * address, subnet mask and gateway. Applied live: the chip is started,
     * held in reset or given the new addresses. Defaults APP_ETH_*. */
    uint8_t eth_fitted;
    uint8_t eth_ip[4];
    uint8_t eth_mask[4];
    uint8_t eth_gw[4];
    /* Which RTCM source feeds the receiver (core/rtcm_src.h,
     * RTCM_SRC_MODE_*): 0 auto (the first to deliver, until it goes
     * silent), 1 Ethernet only, 2 Bluetooth only, 3 USB only, 4 the NTRIP
     * client only (version 19). Applied live. */
    uint8_t rtcm_src;

    /* Version 11. The front camera unit's TM171 against the vehicle body
     * (FRD): roll, pitch, yaw in degrees, TM171 -> body = Rz Ry Rx. Sent
     * to the unit with the camera height and image direction once a second
     * (FLOW_MSG_UNIT_CFG, settings_unit_cfg()). Defaults APP_FRONT_IMU_*. */
    float front_imu_rpy_deg[3];

    /* Version 12. The front unit's TM171 as the backup IMU
     * (plans/front-camera-unit.md, "Backup IMU for the roof TM210"): its
     * position from the roof IMU (body FRD, m), so the antenna lever arm for
     * the filter on the TM171 is leverarm_m minus this; and whether core 0
     * may switch to it when the TM210 is lost (1 = on). Applied live.
     * Defaults APP_FRONT_IMU_LEVER_*, APP_FRONT_IMU_BACKUP. */
    float front_imu_lever_m[3];
    /* Tractor with a front unit: the cab's roll centre above the ground
     * [m]. Above 0 (and below the antenna height), the ground point goes
     * from the antenna to the roll centre along the cab's attitude and on
     * along the chassis attitude from the TM171 (ground_point_cab()); 0 =
     * one roll over the whole antenna height. Applied live. Default
     * APP_CAB_ROLL_CENTRE_M. */
    float cab_roll_centre_m;
    uint8_t front_imu_backup;

    /* Version 13. The USB port carries only NMEA (GGA, RMC, GST at
     * nmea_rate_hz; on the survey pole also the receiver's GSA and GSV at
     * 1 Hz for SW Maps), and no status text or $PAOGI (usb_log.h, NMEA
     * mode); 1 = on. Any platform since version 15 (the survey pole only
     * before). Applied live. Default APP_NMEA_USB. It sits in what was
     * version 12's tail padding, so the record size is unchanged. */
    uint8_t nmea_usb;

    /* Version 14. Survey pole only: where the pole length comes from,
     * SETTINGS_POLE_LEN_*: the fixed rod (ant_height_m), or rodless, the
     * TF-Luna's range plus lidar_offset_m (plans/rodless-pole.md). Use
     * settings_rodless(). Applied live: the lidar is started or left
     * alone, and the pole aiding follows (the filter re-initialises).
     * Defaults APP_POLE_LEN_SRC, APP_LIDAR_OFFSET_M. pole_len_src sits in
     * version 13's tail padding. */
    uint8_t pole_len_src;
    float lidar_offset_m;        /* lidar zero point below the antenna, along the pole axis [m] */

    /* Version 15. The NMEA stream (GGA, RMC, GST from the same fields as
     * $PAOGI) for other software: its rate on USB (nmea_usb) and Ethernet,
     * one of SETTINGS_NMEA_RATES [Hz], up to 50 Hz from the INS between
     * GNSS epochs; and over the W5500 (1 = on) to the subnet broadcast on
     * nmea_eth_port, one datagram per epoch. $PAOGI and Bluetooth keep
     * 10 Hz. Applied live. Defaults APP_NMEA_RATE_HZ, APP_NMEA_ETH,
     * APP_NMEA_ETH_PORT. */
    uint8_t nmea_rate_hz;
    uint8_t nmea_eth;
    uint16_t nmea_eth_port;

    /* Version 16. The NTP server on UDP 123 over Wi-Fi and the W5500
     * (core/ntp_server.h, plans/ntp-server.md), 1 = on; off drops every
     * request. Applied live. Default APP_NTP_SERVER. */
    uint8_t ntp_server;

    /* Version 17. The SD card log (app/sd_log.h, plans/sd-card-logging.md):
     * sd_log 1 = on (from boot, for as long as the unit is powered); what
     * it takes besides the USB log's records, each 1 = on: the TM210's raw
     * bytes, the receiver's raw COM1 bytes, the RTCM forwarded to the
     * receiver; and the size of each LOG file [MiB], 16 .. 4095. Applied
     * live (off closes the file cleanly; the size applies to the next file).
     * Defaults APP_SD_LOG, APP_SD_RAW_IMU, APP_SD_RAW_GNSS, APP_SD_RTCM,
     * APP_SD_FILE_MIB. sd_log .. sd_raw_gnss sit in version 16's tail
     * padding. */
    uint8_t sd_log;
    uint8_t sd_raw_imu;
    uint8_t sd_raw_gnss;
    uint8_t sd_rtcm;
    uint16_t sd_file_mib;

    /* Version 18. The receiver's raw observations on COM1 for post-processing
     * (OBSVMCMPB and ephemerides on a UM98x, RXM-RAWX and RXM-SFRBX on an
     * F9P), set in its RAM only; they reach the SD log with sd_raw_gnss.
     * 0 = off, or 1, 2, 5, 10 Hz. Applied live. Default APP_GNSS_RAW_OBS_HZ. */
    uint8_t gnss_raw_obs_hz;
    /* Version 19. The NTRIP client (app/ntrip.h, plans/ntrip-client.md):
     * on (1) or off; the network (NTRIP_NET_* in app/ntrip_net.h: 0 auto,
     * 1 Wi-Fi station, 2 Ethernet); the mode (SETTINGS_NTRIP_MODE_*); the
     * caster's port and how often it gets the receiver's GGA [s, 0 = never];
     * the W5500's DNS server for a caster given by name (its addresses are
     * static); the caster's name or address, the mount point, the user name
     * and the password (never sent back by /config.json). Applied live (a
     * save restarts the session). Defaults APP_NTRIP_*, eth_dns = eth_gw's
     * default. ntrip_on .. ntrip_mode sit in version 18's tail padding. */
    uint8_t ntrip_on;
    uint8_t ntrip_net;
    uint8_t ntrip_mode;
    uint16_t ntrip_port;
    uint16_t ntrip_gga_s;
    uint8_t eth_dns[4];
    char ntrip_host[SETTINGS_NTRIP_HOST_MAX + 1];
    char ntrip_mount[SETTINGS_NTRIP_STR_MAX + 1];
    char ntrip_user[SETTINGS_NTRIP_STR_MAX + 1];
    char ntrip_pass[SETTINGS_NTRIP_STR_MAX + 1];
    /* Version 20. The network console (app/net_console.h,
     * plans/network-serial-port.md): the USB port's stream on a TCP port,
     * on (1) or off, and the port. Applied live. Defaults APP_NET_CONSOLE,
     * APP_NET_CONSOLE_PORT. */
    uint8_t net_console;
    uint16_t net_console_port;
    /* Version 21. Where Ethernet and the Wi-Fi station get their IPv4
     * address, SETTINGS_ADDR_*: by DHCP, or set here. Ethernet's static ones
     * are eth_ip .. eth_gw (and eth_dns); with DHCP they are used when nobody
     * answers. Wi-Fi's are wifi_ip .. wifi_dns (gateway and DNS server
     * 0.0.0.0 = none). Applied live. Not every unit can do both: use
     * settings_eth_dhcp() and settings_wifi_static(), which follow
     * APP_ETH_DHCP and APP_WIFI_STATIC (app_config.h); the page shows only
     * what the unit can. */
    uint8_t eth_addr;
    uint8_t wifi_addr;
    uint8_t wifi_ip[4];
    uint8_t wifi_mask[4];
    uint8_t wifi_gw[4];
    uint8_t wifi_dns[4];
    /* Version 22. The upload of the SD logs to the log server (core/upl/,
     * plans/remote-log-upload.md; only on units with APP_UPLOAD): on (1) or
     * off; which logs (SETTINGS_UPL_*); the network (as ntrip_net); the
     * server's port; the rate while logging [kB/s, 0 = no limit]; the status
     * every this many seconds, 0 = never; the server's name or address; this
     * unit's key from the server's `admin unit-add`, all zero = none (never
     * sent back by /config.json). Applied live. upl_on and upl_logs sit in
     * version 21's tail padding. */
    uint8_t upl_on;
    uint8_t upl_logs;
    uint8_t upl_net;
    uint16_t upl_port;
    uint16_t upl_rate_kbs;
    uint16_t upl_status_s;
    char upl_host[SETTINGS_UPL_HOST_MAX + 1];
    uint8_t upl_key[SETTINGS_UPL_KEY_LEN];
    /* Version 23. The log server over HTTPS (1) or plain HTTP (0). */
    uint8_t upl_tls;
} settings_t;

/* A copy without the passwords and the upload key: what may leave the unit,
 * as the CONFIG record of a log does. New secrets go here too. */
void settings_public(const settings_t *s, settings_t *out);
bool settings_upl_key_set(const settings_t *s);

/* True when this unit should ask for its Ethernet address by DHCP / use the
 * static Wi-Fi address. */
bool settings_eth_dhcp(const settings_t *s);
bool settings_wifi_static(const settings_t *s);

/* True when rate_hz is one of SETTINGS_NMEA_RATES. */
bool settings_nmea_rate_ok(unsigned rate_hz);

/* The platform (APP_PLATFORM_*) the settings ask for. */
unsigned settings_platform(const settings_t *s);

/* ant_height_m when platform (APP_PLATFORM_*) is a tractor or a survey
 * pole, else 0. The caller passes the platform in effect, which changes
 * only at a reboot. */
float settings_ant_height(const settings_t *s, unsigned platform);
/* True when the pole length comes from the lidar: pole_len_src is lidar
 * and platform (the one in effect) is the survey pole. ant_height_m is
 * then not used for the output or the pole aiding. */
bool settings_rodless(const settings_t *s, unsigned platform);
const char *settings_platform_name(unsigned platform);

/* True when the INS should keep the GNSS height (INSLIB
 * baro_height_disable), from height_src and, for auto, the platform in
 * effect (APP_PLATFORM_*). */
bool settings_ins_gnss_height(const settings_t *s, unsigned platform);
/* "auto", "baro" or "gnss"; NULL for an unknown value. */
const char *settings_height_src_name(unsigned height_src);

void settings_defaults(settings_t *s);

/* Loads the newest valid record, or the defaults if there is none. Returns
 * true if the values came from flash. */
bool settings_load(settings_t *s);

/* Version of the record settings_load() read (older = migrated, the newer
 * fields at their defaults until the next save), 0 = defaults. */
unsigned settings_loaded_version(void);

/* NULL if every field is in range, else a message naming the field. */
const char *settings_validate(const settings_t *s);

/* The float fields' limits, one entry per web form field (the key is its
 * name on config.html), checked by settings_validate() and published in
 * /config.json so the page can mark a bad value before posting. */
typedef struct {
    const char *key;
    uint16_t offset; /* of the float in settings_t */
    float lo, hi;
    const char *msg; /* settings_validate()'s answer when out of range */
} settings_range_t;
extern const settings_range_t settings_ranges[];
extern const unsigned settings_n_ranges;

/* The front camera unit's settings message (common/flow_link.h,
 * FLOW_MSG_UNIT_CFG) from these settings, with this sequence number. */
void settings_unit_cfg(const settings_t *s, uint32_t seq, flow_msg_unit_cfg_t *out);

/* Writes a new record into the older sector. Pauses core 1 (flash lockout)
 * and core 0's interrupts for one sector erase, about 50 ms (estimate, not
 * yet measured). Returns 0 or a negative error. */
int settings_save(const settings_t *s);

/* Erases both sectors: the next boot uses the defaults. */
int settings_erase(void);

/* Sequence number of the record in use, 0 = defaults. */
uint32_t settings_seq(void);

/* True if the fields that only apply at boot differ between a and b. */
bool settings_reboot_fields_differ(const settings_t *a, const settings_t *b);

#endif /* SETTINGS_H */
