/* Host test for the settings record (core/settings.c) on the RAM-backed
 * flash_rec fake (tools/host/flash_rec_host.c). Exits 0 when all checks
 * pass. */
#include <stdio.h>

#include <string.h>

#include "app_config.h"
#include "flash_rec.h"
#include "settings.h"

uint64_t host_time_us;

static int s_fail;

#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

int main(void)
{
    settings_t s;
    settings_load(&s); /* nothing saved: the defaults */
    CHECK(settings_platform(&s) == (unsigned)APP_PLATFORM);
    CHECK(settings_ant_height(&s, settings_platform(&s)) == APP_ANT_HEIGHT_M);
    CHECK(settings_seq() == 0);

    s.ant_height_m = 1.75f;
    CHECK(settings_save(&s) == 0);

    settings_t t;
    CHECK(settings_load(&t));
    CHECK(t.ant_height_m == 1.75f);
    CHECK(settings_seq() != 0);

    /* Version 15: the NMEA stream's rate, Ethernet switch and port. */
    CHECK(s.nmea_rate_hz == APP_NMEA_RATE_HZ && s.nmea_eth == APP_NMEA_ETH &&
          s.nmea_eth_port == APP_NMEA_ETH_PORT);
    CHECK(s.ntp_server == APP_NTP_SERVER);
    /* Version 17: the SD log. */
    CHECK(s.sd_log == APP_SD_LOG && s.sd_raw_imu == APP_SD_RAW_IMU && s.sd_raw_gnss == APP_SD_RAW_GNSS &&
          s.sd_rtcm == APP_SD_RTCM && s.sd_file_mib == APP_SD_FILE_MIB);
    /* Version 18: raw observations. */
    CHECK(s.gnss_raw_obs_hz == APP_GNSS_RAW_OBS_HZ);
    {
        settings_t b = s;
        b.gnss_raw_obs_hz = 3;
        CHECK(settings_validate(&b) != NULL);
        b.gnss_raw_obs_hz = 10;
        CHECK(settings_validate(&b) == NULL);
    }
    {
        settings_t b = s;
        b.sd_file_mib = 8;
        CHECK(settings_validate(&b) != NULL);
        b.sd_file_mib = 256;
        b.sd_log = 2;
        CHECK(settings_validate(&b) != NULL);
    }
    CHECK(settings_validate(&s) == NULL);
    static const unsigned k_ok[] = { 1, 2, 5, 10, 20, 50 }, k_bad[] = { 0, 3, 4, 15, 25, 40, 100 };
    for (unsigned i = 0; i < sizeof k_ok / sizeof k_ok[0]; i++) {
        CHECK(settings_nmea_rate_ok(k_ok[i]));
        /* each period divides 100 ms or is a whole multiple of it */
        unsigned us = 1000000u / k_ok[i];
        CHECK(us % 100000u == 0 || 100000u % us == 0);
    }
    for (unsigned i = 0; i < sizeof k_bad / sizeof k_bad[0]; i++) CHECK(!settings_nmea_rate_ok(k_bad[i]));
    t = s;
    t.nmea_rate_hz = 25;
    CHECK(settings_validate(&t) != NULL);
    t = s;
    t.nmea_eth_port = 0;
    CHECK(settings_validate(&t) != NULL);
    s.nmea_rate_hz = 50;
    s.nmea_eth = 1;
    s.nmea_eth_port = 2947;
    CHECK(settings_save(&s) == 0);
    CHECK(settings_load(&t));
    CHECK(t.nmea_rate_hz == 50 && t.nmea_eth == 1 && t.nmea_eth_port == 2947);

    /* A version 20 record: every field kept, the address choices at
     * their defaults, but an Ethernet address
     * that was set by hand stays in use. */
    for (int custom = 0; custom < 2; custom++) {
        flash_rec_t r;
        settings_defaults(&s);
        s.net_console_port = 1234;
        if (custom) s.eth_ip[2] = s.eth_gw[2] = 77;
        s.eth_addr = s.wifi_addr = 0xEE;
        flash_rec_init(&r, FLASH_REC_SETTINGS, 0x46435347u, 20, SETTINGS_V20_SIZE);
        CHECK(settings_erase() == 0 && flash_rec_save(&r, &s) == 0);
        CHECK(settings_load(&t) && settings_loaded_version() == 20);
        CHECK(t.net_console_port == 1234 && memcmp(t.eth_ip, s.eth_ip, 4) == 0);
        CHECK(settings_validate(&t) == NULL);
        CHECK(settings_eth_dhcp(&t) == (APP_ETH_DHCP && !custom));
        CHECK(!settings_wifi_static(&t) && t.wifi_mask[0] == 255 && t.wifi_ip[0] == 0);
    }

    /* A version 21 record: all of it, also an address choice that differs
     * from the default; the upload off. */
    {
        flash_rec_t r;
        settings_defaults(&s);
        s.eth_ip[2] = s.eth_gw[2] = 77;
        s.eth_addr = SETTINGS_ADDR_DHCP;
        s.wifi_dns[3] = 9;
        s.upl_on = s.upl_logs = 0xEE; /* what was padding */
        flash_rec_init(&r, FLASH_REC_SETTINGS, 0x46435347u, 21, SETTINGS_V21_SIZE);
        CHECK(settings_erase() == 0 && flash_rec_save(&r, &s) == 0);
        CHECK(settings_load(&t) && settings_loaded_version() == 21);
        CHECK(t.eth_addr == SETTINGS_ADDR_DHCP && t.wifi_dns[3] == 9 && t.eth_ip[2] == 77);
        CHECK(t.upl_on == 0 && t.upl_logs == 0 && t.upl_port == APP_UPL_PORT && !settings_upl_key_set(&t));
    }
    /* Version 22: the upload needs a server and a key. */
    {
        settings_defaults(&s);
        CHECK(settings_validate(&s) == NULL);
        s.upl_on = 1;
        CHECK(settings_validate(&s) != NULL);
        snprintf(s.upl_host, sizeof s.upl_host, "logs.lan");
        CHECK(settings_validate(&s) != NULL);
        s.upl_key[31] = 1;
        CHECK(settings_validate(&s) == NULL);
        CHECK(settings_save(&s) == 0 && settings_load(&t) && t.upl_key[31] == 1 && t.upl_on == 1);
    }
    /* A version 22 record: all of it, over plain HTTP. */
    {
        flash_rec_t r;
        settings_defaults(&s);
        s.upl_on = 1;
        s.upl_port = 8081;
        s.upl_key[31] = 7;
        s.upl_tls = 0xEE; /* past its end */
        snprintf(s.upl_host, sizeof s.upl_host, "logs.lan");
        flash_rec_init(&r, FLASH_REC_SETTINGS, 0x46435347u, 22, SETTINGS_V22_SIZE);
        CHECK(settings_erase() == 0 && flash_rec_save(&r, &s) == 0);
        CHECK(settings_load(&t) && settings_loaded_version() == 22);
        CHECK(t.upl_on == 1 && t.upl_port == 8081 && t.upl_key[31] == 7 && strcmp(t.upl_host, "logs.lan") == 0);
        CHECK(t.upl_tls == 0 && settings_validate(&t) == NULL);
        t.upl_tls = 1;
        CHECK(settings_validate(&t) == NULL && settings_save(&t) == 0 && settings_load(&s) && s.upl_tls == 1);
    }
    /* What goes into a log has no secret in it, and all the rest. */
    {
        static const char k_secret[3][9] = { "WIFI-sec", "NTRP-sec", "UPLK-sec" };
        settings_defaults(&s);
        memcpy(s.sta_password, k_secret[0], 8);
        memcpy(s.ntrip_pass, k_secret[1], 8);
        memcpy(s.upl_key, k_secret[2], 8);
        snprintf(s.ntrip_host, sizeof s.ntrip_host, "caster");
        settings_public(&s, &t);
        for (size_t i = 0; i + 8 <= sizeof t; i++) {
            for (int k = 0; k < 3; k++) CHECK(memcmp((const uint8_t *)&t + i, k_secret[k], 8) != 0);
        }
        CHECK(strcmp(t.ntrip_host, "caster") == 0 && t.sd_file_mib == s.sd_file_mib);
        CHECK(settings_upl_key_set(&s) && !settings_upl_key_set(&t));
    }

    if (s_fail == 0) printf("ok: settings\n");
    return s_fail != 0;
}
