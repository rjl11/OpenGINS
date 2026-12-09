/* Host test for the settings record (core/settings.c) on the RAM-backed
 * flash_rec fake (tools/host/flash_rec_host.c). Exits 0 when all checks
 * pass. */
#include <stdio.h>

#include "app_config.h"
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

    if (s_fail == 0) printf("ok: settings\n");
    return s_fail != 0;
}
