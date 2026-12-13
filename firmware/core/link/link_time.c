#include "link_time.h"

#include <math.h>
#include <string.h>

void link_time_init(link_time_t *t)
{
    memset(t, 0, sizeof *t);
}

static void refit(link_time_t *t)
{
    unsigned n = t->n;
    unsigned first = (t->head + LINK_TIME_PAIRS - n) % LINK_TIME_PAIRS;
    t->ref_co = t->co[(t->head + LINK_TIME_PAIRS - 1u) % LINK_TIME_PAIRS];
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (unsigned k = 0; k < n; k++) {
        unsigned i = (first + k) % LINK_TIME_PAIRS;
        double x = (double)(int64_t)(t->co[i] - t->ref_co);
        double y = (double)(int64_t)(t->main[i] - t->co[i]);
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
    }
    double den = (double)n * sxx - sx * sx;
    t->c1 = den > 0 ? ((double)n * sxy - sx * sy) / den : 0.0;
    t->c0 = (sy - t->c1 * sx) / (double)n;

    double ss = 0, mx = 0;
    for (unsigned k = 0; k < n; k++) {
        unsigned i = (first + k) % LINK_TIME_PAIRS;
        double x = (double)(int64_t)(t->co[i] - t->ref_co);
        double r = (double)(int64_t)(t->main[i] - t->co[i]) - (t->c0 + t->c1 * x);
        ss += r * r;
        if (fabs(r) > mx) {
            mx = fabs(r);
        }
    }
    t->resid_rms_ns = (uint32_t)(sqrt(ss / (double)n) * 1000.0);
    t->resid_max_ns = (uint32_t)(mx * 1000.0);
    t->valid = n >= LINK_TIME_MIN_PAIRS;
}

void link_time_add(link_time_t *t, uint64_t co_us, uint64_t main_us)
{
    double off;
    if (link_time_offset(t, co_us, &off) &&
        fabs((double)(int64_t)(main_us - co_us) - off) > LINK_TIME_JUMP_US) {
        /* The main unit restarted, or an edge paired with the wrong time. */
        uint32_t r = t->restarts + 1u;
        link_time_init(t);
        t->restarts = r;
    }
    t->co[t->head] = co_us;
    t->main[t->head] = main_us;
    t->head = (t->head + 1u) % LINK_TIME_PAIRS;
    if (t->n < LINK_TIME_PAIRS) {
        t->n++;
    }
    refit(t);
}

bool link_time_offset(const link_time_t *t, uint64_t co_us, double *offset_us)
{
    if (!t->valid) {
        return false;
    }
    *offset_us = t->c0 + t->c1 * (double)(int64_t)(co_us - t->ref_co);
    return true;
}
