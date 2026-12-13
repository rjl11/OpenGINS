/* Main-unit time on the coprocessor (plans/coprocessor-split.md, "Time
 * across the link"): a line fit of (main unit's stamp - coprocessor's
 * stamp) against the coprocessor's stamp, over the last LINK_TIME_PAIRS
 * sync edges. Both stamps of an edge are in microseconds; the coprocessor's
 * is taken by its edge interrupt.
 * Platform-free C11, host test in firmware/tools/test_link.c.
 */
#ifndef LINK_TIME_H
#define LINK_TIME_H

#include <stdbool.h>
#include <stdint.h>

#define LINK_TIME_PAIRS 32u          /* 3.2 s of 10 Hz edges            */
#define LINK_TIME_MIN_PAIRS 4u
#define LINK_TIME_JUMP_US 1000.0     /* a pair this far off: start over  */

typedef struct {
    uint64_t co[LINK_TIME_PAIRS];
    uint64_t main[LINK_TIME_PAIRS];
    unsigned n, head;
    uint64_t ref_co;                 /* the fit's origin                 */
    double   c0, c1;                 /* offset (us) and rate at ref_co   */
    bool     valid;
    uint32_t resid_rms_ns, resid_max_ns;
    uint32_t restarts;
} link_time_t;

void link_time_init(link_time_t *t);

/* One edge: the coprocessor's stamp and the main unit's. */
void link_time_add(link_time_t *t, uint64_t co_us, uint64_t main_us);

/* Main-unit time minus coprocessor time at the coprocessor stamp co_us, in
 * microseconds (fractional): main time = co_us + offset. False before
 * LINK_TIME_MIN_PAIRS edges. */
bool link_time_offset(const link_time_t *t, uint64_t co_us, double *offset_us);

#endif
