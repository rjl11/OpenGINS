/* The TF-Luna's readings to one range. See lidar_range.h. */
#include "lidar_range.h"

#include <math.h>
#include <string.h>

void lidar_range_init(lidar_range_t *r, uint32_t window_us, uint32_t max_age_us)
{
    memset(r, 0, sizeof *r);
    r->window_us = window_us;
    r->max_age_us = max_age_us;
}

void lidar_range_reset(lidar_range_t *r)
{
    r->head = 0;
    r->count = 0;
}

void lidar_range_push(lidar_range_t *r, uint64_t t_us, float range_m, bool ok)
{
    lidar_reading_t *e = &r->ring[r->head];
    e->t_us = t_us;
    e->range_m = range_m;
    e->ok = ok && isfinite(range_m);
    r->head = (r->head + 1u) % LIDAR_RANGE_N;
    if (r->count < LIDAR_RANGE_N) r->count++;
}

float lidar_range_spec_sd(float range_m)
{
    float pct = 0.01f * range_m;
    return pct > 0.06f ? pct : 0.06f;
}

bool lidar_range_get(const lidar_range_t *r, uint64_t now_us, lidar_range_out_t *out)
{
    memset(out, 0, sizeof *out);
    float v[LIDAR_RANGE_N];
    int n = 0, n_ok = 0;
    uint64_t newest_ok = 0;
    bool have_ok = false;
    for (unsigned k = 0; k < r->count; k++) {
        const lidar_reading_t *e = &r->ring[(r->head + LIDAR_RANGE_N - 1u - k) % LIDAR_RANGE_N]; /* newest first */
        /* A reading stamped after now (now taken before the poll) counts as new. */
        if (e->t_us + r->window_us < now_us) break;
        n++;
        if (!e->ok) continue;
        if (!have_ok) {
            newest_ok = e->t_us;
            have_ok = true;
        }
        /* Insertion sort: at most LIDAR_RANGE_N values. */
        int i = n_ok++;
        while (i > 0 && v[i - 1] > e->range_m) {
            v[i] = v[i - 1];
            i--;
        }
        v[i] = e->range_m;
    }
    out->n = n;
    out->n_ok = n_ok;
    if (n_ok == 0) return false;
    out->age_us = newest_ok >= now_us ? 0u : (uint32_t)(now_us - newest_ok);
    out->range_m = (n_ok & 1) ? v[n_ok / 2] : 0.5f * (v[n_ok / 2 - 1] + v[n_ok / 2]);
    float mean = 0.0f;
    for (int i = 0; i < n_ok; i++) mean += v[i];
    mean /= (float)n_ok;
    float ss = 0.0f;
    for (int i = 0; i < n_ok; i++) ss += (v[i] - mean) * (v[i] - mean);
    float spread = n_ok > 1 ? sqrtf(ss / (float)(n_ok - 1)) : 0.0f;
    float spec = lidar_range_spec_sd(out->range_m);
    out->sd_m = spread > spec ? spread : spec;
    out->valid = out->age_us <= r->max_age_us && 2 * n_ok >= n;
    return out->valid;
}
