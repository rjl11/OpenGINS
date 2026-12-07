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

    if (s_fail == 0) printf("ok: settings\n");
    return s_fail != 0;
}
