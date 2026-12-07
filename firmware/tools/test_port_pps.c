/* Host test for the PPS edge counter shared by every platform
 * (core/port/port_pps_common.c). Exits 0 when all checks pass. */
#include <stdio.h>

#include "port_pps.h"

uint64_t host_time_us;

static int s_fail;

#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

int main(void)
{
    uint64_t t = 12345u;
    CHECK(port_pps_read(&t) == 0);
    CHECK(t == 12345u);          /* no edge yet: t untouched */

    port_pps_edge(1000u);
    port_pps_edge(2001000u);
    CHECK(port_pps_read(&t) == 2);
    CHECK(t == 2001000u);

    if (s_fail == 0) {
        printf("ok: port_pps\n");
    }
    return s_fail != 0;
}
