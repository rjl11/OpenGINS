#include "imu_calib_magchk.h"

#include <math.h>
#include <string.h>

void mchk_reset(mchk_t *c)
{
    memset(c, 0, sizeof *c);
}

static void correct(const float m[9], const float b[3], const float raw[3], float v[3])
{
    const float d[3] = { raw[0] - b[0], raw[1] - b[1], raw[2] - b[2] };
    for (int i = 0; i < 3; i++) {
        v[i] = m[i * 3 + 0] * d[0] + m[i * 3 + 1] * d[1] + m[i * 3 + 2] * d[2];
    }
}

static float dot3(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

bool mchk_judge(const mchk_cfg_t *cfg, const float m[9], const float b[3], const float raw[3],
                const float *down, float field_ut, float incl_rad, float *norm_err, float *dip_err_rad)
{
    float v[3];
    correct(m, b, raw, v);
    const float n = sqrtf(dot3(v, v));
    const float ne = field_ut > 0.0f ? (n - field_ut) / field_ut : NAN;
    float de = NAN;
    if (down && n > 1e-3f) {
        float s = dot3(down, v) / n;
        s = s > 1.0f ? 1.0f : s < -1.0f ? -1.0f : s;
        de = asinf(s) - incl_rad;
    }
    if (norm_err) *norm_err = ne;
    if (dip_err_rad) *dip_err_rad = de;
    if (!isfinite(ne)) {
        return false;
    }
    return fabsf(ne) > cfg->norm_tol || (isfinite(de) && fabsf(de) > cfg->dip_tol_rad);
}

float mchk_heading_err(const float m[9], const float b[3], const float raw[3], const float ref[3],
                       const float down[3])
{
    float v[3], hv[3], hr[3];
    correct(m, b, raw, v);
    const float dv = dot3(v, down), dr = dot3(ref, down);
    for (int i = 0; i < 3; i++) {
        hv[i] = v[i] - dv * down[i];
        hr[i] = ref[i] - dr * down[i];
    }
    const float nv = sqrtf(dot3(hv, hv)), nr = sqrtf(dot3(hr, hr));
    if (nv < 0.1f * sqrtf(dot3(v, v)) || nr < 0.1f * sqrtf(dot3(ref, ref)) || nr <= 0.0f) {
        return NAN;
    }
    float c = dot3(hv, hr) / (nv * nr);
    c = c > 1.0f ? 1.0f : c < -1.0f ? -1.0f : c;
    return acosf(c);
}

void mchk_add(mchk_t *c, int dir, bool bad, float dt_s)
{
    if (dir < 0 || dir >= MCHK_DIRS || !(dt_s > 0.0f)) {
        return;
    }
    if (bad) {
        c->bad_s[dir] += dt_s;
    } else {
        c->good_s[dir] += dt_s;
    }
}

void mchk_add_heading(mchk_t *c, bool bad, float dt_s)
{
    if (!(dt_s > 0.0f)) {
        return;
    }
    if (bad) {
        c->hdg_bad_s += dt_s;
    } else {
        c->hdg_good_s += dt_s;
    }
}

void mchk_decay(mchk_t *c, const mchk_cfg_t *cfg, float dt_s)
{
    if (!(dt_s > 0.0f) || !(cfg->tau_s > 0.0f)) {
        return;
    }
    const float k = expf(-dt_s / cfg->tau_s);
    for (int i = 0; i < MCHK_DIRS; i++) {
        c->bad_s[i] *= k;
        c->good_s[i] *= k;
    }
    c->hdg_bad_s *= k;
    c->hdg_good_s *= k;
}

/* Which rule, if any, says side x (against side y) wins. */
static const char *side_wins(const mchk_cfg_t *cfg, int dirs, float x, float y, float hx, float hy)
{
    if (hx >= cfg->hdg_min_s && hx >= cfg->ratio * hy) {
        return "heading";
    }
    if (x < cfg->ratio * y) {
        return NULL;
    }
    if (dirs >= cfg->min_dirs && x >= cfg->multi_min_s) {
        return "directions";
    }
    if (x >= cfg->single_min_s) {
        return "time";
    }
    return NULL;
}

mchk_verdict_t mchk_verdict(const mchk_t *c, const mchk_cfg_t *cfg, mchk_summary_t *sum)
{
    mchk_summary_t s;
    memset(&s, 0, sizeof s);
    for (int i = 0; i < MCHK_DIRS; i++) {
        const float b = c->bad_s[i], g = c->good_s[i];
        s.bad_s += b;
        s.good_s += g;
        if (b >= cfg->dir_min_s && b >= cfg->ratio * g) {
            s.bad_dirs++;
        }
        if (g >= cfg->dir_min_s && g >= cfg->ratio * b) {
            s.good_dirs++;
        }
    }
    s.hdg_bad_s = c->hdg_bad_s;
    s.hdg_good_s = c->hdg_good_s;
    const char *bad = side_wins(cfg, s.bad_dirs, s.bad_s, s.good_s, s.hdg_bad_s, s.hdg_good_s);
    const char *good = side_wins(cfg, s.good_dirs, s.good_s, s.bad_s, s.hdg_good_s, s.hdg_bad_s);
    mchk_verdict_t v = MCHK_UNDECIDED;
    if (bad && !good) {
        v = MCHK_NO_FIT;
        s.rule = bad;
    } else if (good && !bad) {
        v = MCHK_FITS;
        s.rule = good;
    }
    if (sum) *sum = s;
    return v;
}
