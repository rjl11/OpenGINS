#include "flow_lk.h"

#include <math.h>
#include <string.h>

#include "esp_heap_caps.h"

#define LK_MIN_EIG 0.5f  // smallest eigenvalue of the window's structure tensor per pixel [grey^2/px^2]
#define LK_MAX_GRID 8
// Replicated border on every pyramid level, as OpenCV builds it: a window plus its gradient ring
// plus some motion stays inside, so sampling never has to clamp.
#define LK_BORDER (LK_MAX_WIN / 2 + 2 + 8)
// Row buffers per core for the PIE detection: dx, dy, 3 products, 3 x 3 ring of horizontal sums,
// 3 window sums.
#define DET_ROWS 17
#define DET_PAD 8  // int16 elements before each row, for the in[-1] read of the horizontal sum

bool lk_ws_init(lk_ws_t *ws, int w, int h, int levels, uint32_t caps)
{
    memset(ws, 0, sizeof(*ws));
    if (levels > LK_MAX_LEVELS) return false;
    ws->levels = levels;
    for (int l = 0; l <= levels; l++) {
        if (!img_alloc_border(&ws->prev[l], w, h, LK_BORDER, caps) ||
            !img_alloc_border(&ws->cur[l], w, h, LK_BORDER, caps)) {
            lk_ws_free(ws);
            return false;
        }
        if (l == 0) {
            ws->det_cw = ((w + 15) / 16 + 1) * 16 + 2 * DET_PAD;
            for (int k = 0; k < 2; k++) {
                ws->det_mem[k] = heap_caps_aligned_alloc(16, (size_t)DET_ROWS * ws->det_cw * sizeof(int16_t),
                                                          MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
                if (!ws->det_mem[k]) {
                    lk_ws_free(ws);
                    return false;
                }
            }
        }
        w /= 2;
        h /= 2;
    }
    return true;
}

void lk_ws_free(lk_ws_t *ws)
{
    for (int k = 0; k < 2; k++) {
        heap_caps_free(ws->det_mem[k]);
        ws->det_mem[k] = NULL;
    }
    for (int l = 0; l <= LK_MAX_LEVELS; l++) {
        if (ws->prev[l].px) img_free(&ws->prev[l]);
        if (ws->cur[l].px) img_free(&ws->cur[l]);
    }
}

void lk_ws_flush(const lk_ws_t *ws)
{
    for (int l = 0; l <= ws->levels; l++) {
        img_flush(&ws->prev[l]);
        img_flush(&ws->cur[l]);
    }
}

static void downsample(const img_t *s, img_t *d)
{
    for (int y = 0; y < d->h; y++) {
        const uint8_t *r0 = s->px + 2 * y * s->stride, *r1 = r0 + s->stride;
        uint8_t *o = d->px + y * d->stride;
        for (int x = 0; x < d->w; x++) {
            o[x] = (uint8_t)((r0[2 * x] + r0[2 * x + 1] + r1[2 * x] + r1[2 * x + 1] + 2) >> 2);
        }
    }
}

void lk_build_pyr(lk_ws_t *ws, const img_t *img, bool is_cur)
{
    img_t *pyr = is_cur ? ws->cur : ws->prev;
    for (int y = 0; y < img->h; y++) memcpy(pyr[0].px + y * pyr[0].stride, img->px + y * img->stride, (size_t)img->w);
    img_fill_border(&pyr[0]);
    for (int l = 1; l <= ws->levels; l++) {
        downsample(&pyr[l - 1], &pyr[l]);
        img_fill_border(&pyr[l]);
    }
}

// True if an n x n bilinear patch at integer corner (ix, iy) stays within the image and its border.
static inline bool patch_inside(const img_t *im, int ix, int iy, int n)
{
    const int b = im->border;
    return ix >= -b && iy >= -b && ix + n < im->w + b && iy + n < im->h + b;
}

// out[j*n+i] = I(x0+i, y0+j), bilinear. All samples share one fractional offset.
static void sample_patch(const img_t *im, float x0, float y0, int n, float *out)
{
    int ix = (int)floorf(x0), iy = (int)floorf(y0);
    float ax = x0 - (float)ix, ay = y0 - (float)iy;
    float w00 = (1 - ax) * (1 - ay), w01 = ax * (1 - ay), w10 = (1 - ax) * ay, w11 = ax * ay;

    if (patch_inside(im, ix, iy, n)) {
        for (int j = 0; j < n; j++) {
            const uint8_t *r0 = im->px + (iy + j) * im->stride + ix, *r1 = r0 + im->stride;
            float *o = out + j * n;
            for (int i = 0; i < n; i++) o[i] = w00 * r0[i] + w01 * r0[i + 1] + w10 * r1[i] + w11 * r1[i + 1];
        }
        return;
    }
    // Near the border: clamp each coordinate.
    for (int j = 0; j < n; j++) {
        int y0c = iy + j, y1c = y0c + 1;
        y0c = y0c < 0 ? 0 : (y0c >= im->h ? im->h - 1 : y0c);
        y1c = y1c < 0 ? 0 : (y1c >= im->h ? im->h - 1 : y1c);
        for (int i = 0; i < n; i++) {
            int x0c = ix + i, x1c = x0c + 1;
            x0c = x0c < 0 ? 0 : (x0c >= im->w ? im->w - 1 : x0c);
            x1c = x1c < 0 ? 0 : (x1c >= im->w ? im->w - 1 : x1c);
            const uint8_t *r0 = im->px + y0c * im->stride, *r1 = im->px + y1c * im->stride;
            out[j * n + i] = w00 * r0[x0c] + w01 * r0[x1c] + w10 * r1[x0c] + w11 * r1[x1c];
        }
    }
}

static inline float min_eig(float a, float b, float c)
{
    float t = 0.5f * (a - c);
    return 0.5f * (a + c) - sqrtf(t * t + b * b);
}

typedef struct {
    float best[LK_MAX_GRID * LK_MAX_GRID];
    int bx[LK_MAX_GRID * LK_MAX_GRID], by[LK_MAX_GRID * LK_MAX_GRID];
} det_cells_t;

static int lk_detect_c(lk_ws_t *ws, const lk_params_t *p);

// Keeps cells above 1 % of the strongest (OpenCV's qualityLevel 0.01), strongest first, as features.
static int select_cells(lk_ws_t *ws, const lk_params_t *p, const det_cells_t *c, int g)
{
    float top = 0;
    for (int k = 0; k < g * g; k++)
        if (c->best[k] > top) top = c->best[k];
    ws->n_pts = 0;
    if (top <= 0) return 0;

    int idx[LK_MAX_GRID * LK_MAX_GRID], n = 0;
    for (int k = 0; k < g * g; k++)
        if (c->best[k] > 0.01f * top) idx[n++] = k;
    for (int i = 1; i < n; i++) {
        int t = idx[i], j = i - 1;
        while (j >= 0 && c->best[idx[j]] < c->best[t]) {
            idx[j + 1] = idx[j];
            j--;
        }
        idx[j + 1] = t;
    }
    int lim = p->max_corners < LK_MAX_PTS ? p->max_corners : LK_MAX_PTS;
    if (n > lim) n = lim;
    for (int i = 0; i < n; i++) {
        ws->px[i] = (float)c->bx[idx[i]];
        ws->py[i] = (float)c->by[idx[i]];
    }
    ws->n_pts = n;
    return n;
}

// ---- PIE detection ---------------------------------------------------------------------------------
// Separable: per image row, gradients -> products (>> 5) -> horizontal 3-sums into a ring of 3 rows;
// for each evaluated row the 3 rows are added and the minimum eigenvalue is taken on every second
// pixel. The eigenvalue is skipped where (a + c) / 2, its upper bound, can't beat the cell's best.

void det_pie_grad(const uint8_t *row, int stride, int nchunks, int16_t *dx, int16_t *dy);
void det_pie_prod3(const int16_t *dx, const int16_t *dy, int nchunks, int16_t *xx, int16_t *xy, int16_t *yy);
void det_pie_hsum3(const int16_t *in, int nchunks, int16_t *out);
void det_pie_add3(const int16_t *a, const int16_t *b, const int16_t *c, int nchunks, int16_t *out);

typedef struct {
    int16_t *dx, *dy, *pr[3], *h[3][3], *sum[3];  // h[ring slot][xx, xy, yy]
} det_rows_t;

static void det_rows(const lk_ws_t *ws, int part, det_rows_t *r)
{
    int16_t *m = ws->det_mem[part] + DET_PAD;
    const int cw = ws->det_cw;
    r->dx = m;
    r->dy = m + cw;
    for (int k = 0; k < 3; k++) r->pr[k] = m + (2 + k) * cw;
    for (int s = 0; s < 3; s++)
        for (int k = 0; k < 3; k++) r->h[s][k] = m + (5 + 3 * s + k) * cw;
    for (int k = 0; k < 3; k++) r->sum[k] = m + (14 + k) * cw;
}

// One image row r through gradients, products and horizontal sums into ring slot r % 3.
static void det_row(const img_t *im, int r, int x0, int nch, det_rows_t *b)
{
    det_pie_grad(im->px + r * im->stride + x0, im->stride, nch, b->dx, b->dy);
    det_pie_prod3(b->dx, b->dy, nch, b->pr[0], b->pr[1], b->pr[2]);
    for (int k = 0; k < 3; k++) det_pie_hsum3(b->pr[k], nch, b->h[r % 3][k]);
}

typedef struct {
    lk_ws_t *ws;
    const lk_params_t *p;
    det_cells_t cells[2];
} det_ctx_t;

static void det_part(void *arg, int part, int nparts)
{
    det_ctx_t *ctx = arg;
    const lk_ws_t *ws = ctx->ws;
    const img_t *im = &ws->prev[0];
    const int g = ctx->p->grid > LK_MAX_GRID ? LK_MAX_GRID : ctx->p->grid;
    const int mg = ctx->p->win / 2 + 2;
    const int cw = (im->w - 2 * mg) / g, chh = (im->h - 2 * mg) / g;
    const int x0 = mg - 1, nprod = im->w - 2 * mg + 2, nch = (nprod + 15) / 16;
    det_cells_t *c = &ctx->cells[part];
    det_rows_t b;

    for (int k = 0; k < g * g; k++) c->best[k] = 0;
    if (cw <= 0 || chh <= 0) return;
    det_rows(ws, part, &b);

    // Evaluated rows y = mg + 2i; this part takes a contiguous band of them.
    const int ny = (im->h - 2 * mg + 1) / 2;
    const int i0 = part * ny / nparts, i1 = (part + 1) * ny / nparts;
    if (i1 <= i0) return;
    const int yf = mg + 2 * i0, yl = mg + 2 * (i1 - 1);

    det_row(im, yf - 1, x0, nch, &b);
    det_row(im, yf, x0, nch, &b);
    for (int y = yf; y <= yl; y += 2) {
        det_row(im, y + 1, x0, nch, &b);
        for (int k = 0; k < 3; k++)
            det_pie_add3(b.h[(y - 1) % 3][k], b.h[y % 3][k], b.h[(y + 1) % 3][k], nch, b.sum[k]);
        if (y + 2 <= yl) det_row(im, y + 2, x0, nch, &b);  // the next evaluated row's centre

        int cy = (y - mg) / chh;
        if (cy >= g) cy = g - 1;
        const int16_t *A = b.sum[0], *B = b.sum[1], *C = b.sum[2];
        for (int x = mg; x < im->w - mg; x += 2) {
            const int k = x - x0;
            int cx = (x - mg) / cw;
            if (cx >= g) cx = g - 1;
            const int cell = cy * g + cx;
            const float fa = (float)A[k], fc = (float)C[k];
            if (0.5f * (fa + fc) <= c->best[cell]) continue;
            float e = min_eig(fa, (float)B[k], fc);
            if (e > c->best[cell]) {
                c->best[cell] = e;
                c->bx[cell] = x;
                c->by[cell] = y;
            }
        }
    }
}

int lk_detect(lk_ws_t *ws, const lk_params_t *p, par_t *par)
{
    if (p->mode == LK_PIE) {
        const int g = p->grid > LK_MAX_GRID ? LK_MAX_GRID : p->grid;
        det_ctx_t ctx = {.ws = ws, .p = p};
        par_run(par, det_part, &ctx);
        if (par) {
            for (int k = 0; k < g * g; k++) {
                if (ctx.cells[1].best[k] > ctx.cells[0].best[k]) {
                    ctx.cells[0].best[k] = ctx.cells[1].best[k];
                    ctx.cells[0].bx[k] = ctx.cells[1].bx[k];
                    ctx.cells[0].by[k] = ctx.cells[1].by[k];
                }
            }
        }
        return select_cells(ws, p, &ctx.cells[0], g);
    }
    return lk_detect_c(ws, p);
}

static int lk_detect_c(lk_ws_t *ws, const lk_params_t *p)
{
    const img_t *im = &ws->prev[0];
    const int g = p->grid > LK_MAX_GRID ? LK_MAX_GRID : p->grid;
    const int mg = p->win / 2 + 2;
    const int cw = (im->w - 2 * mg) / g, chh = (im->h - 2 * mg) / g;
    det_cells_t cells;
    const int s = im->stride;

    ws->n_pts = 0;
    if (cw <= 0 || chh <= 0) return 0;
    for (int k = 0; k < g * g; k++) cells.best[k] = 0;

    // Structure tensor over a 3x3 neighbourhood, on every second pixel.
    for (int y = mg; y < im->h - mg; y += 2) {
        int cy = (y - mg) / chh;
        if (cy >= g) cy = g - 1;
        for (int x = mg; x < im->w - mg; x += 2) {
            int a = 0, b = 0, c = 0;
            for (int v = -1; v <= 1; v++) {
                const uint8_t *r = im->px + (y + v) * s + x;
                for (int u = -1; u <= 1; u++) {
                    int dx = r[u + 1] - r[u - 1], dy = r[u + s] - r[u - s];
                    a += dx * dx;
                    b += dx * dy;
                    c += dy * dy;
                }
            }
            float e = min_eig((float)a, (float)b, (float)c);
            int cx = (x - mg) / cw;
            if (cx >= g) cx = g - 1;
            int k = cy * g + cx;
            if (e > cells.best[k]) {
                cells.best[k] = e;
                cells.bx[k] = x;
                cells.by[k] = y;
            }
        }
    }
    return select_cells(ws, p, &cells, g);
}

// Fixed point, as in OpenCV's tracker: bilinear weights with LK_W_BITS fraction bits,
// intensities with LK_I_BITS (so a patch value is 32 x grey, at most 8160 in an int16).
#define LK_W_BITS 14
#define LK_I_BITS 5
#define LK_SHIFT (LK_W_BITS - LK_I_BITS)
#define LK_ROUND (1 << (LK_SHIFT - 1))

static void weights_fix(float x0, float y0, int *ix, int *iy, int w[4])
{
    *ix = (int)floorf(x0);
    *iy = (int)floorf(y0);
    float ax = x0 - (float)*ix, ay = y0 - (float)*iy;
    const float one = (float)(1 << LK_W_BITS);
    w[0] = (int)lrintf((1 - ax) * (1 - ay) * one);
    w[1] = (int)lrintf(ax * (1 - ay) * one);
    w[2] = (int)lrintf((1 - ax) * ay * one);
    w[3] = (1 << LK_W_BITS) - w[0] - w[1] - w[2];
}

// out[j*n+i] = 32 x I(x0+i, y0+j), integer bilinear.
static void sample_patch_fix(const img_t *im, float x0, float y0, int n, int16_t *out)
{
    int ix, iy, w[4];
    weights_fix(x0, y0, &ix, &iy, w);
    if (patch_inside(im, ix, iy, n)) {
        for (int j = 0; j < n; j++) {
            const uint8_t *r0 = im->px + (iy + j) * im->stride + ix, *r1 = r0 + im->stride;
            int16_t *o = out + j * n;
            for (int i = 0; i < n; i++)
                o[i] = (int16_t)((w[0] * r0[i] + w[1] * r0[i + 1] + w[2] * r1[i] + w[3] * r1[i + 1] + LK_ROUND) >>
                                 LK_SHIFT);
        }
        return;
    }
    for (int j = 0; j < n; j++) {
        int y0c = iy + j, y1c = y0c + 1;
        y0c = y0c < 0 ? 0 : (y0c >= im->h ? im->h - 1 : y0c);
        y1c = y1c < 0 ? 0 : (y1c >= im->h ? im->h - 1 : y1c);
        for (int i = 0; i < n; i++) {
            int x0c = ix + i, x1c = x0c + 1;
            x0c = x0c < 0 ? 0 : (x0c >= im->w ? im->w - 1 : x0c);
            x1c = x1c < 0 ? 0 : (x1c >= im->w ? im->w - 1 : x1c);
            const uint8_t *r0 = im->px + y0c * im->stride, *r1 = im->px + y1c * im->stride;
            out[j * n + i] = (int16_t)((w[0] * r0[x0c] + w[1] * r0[x1c] + w[2] * r1[x0c] + w[3] * r1[x1c] +
                                        LK_ROUND) >> LK_SHIFT);
        }
    }
}

// Tracks one feature through the pyramid in fixed point. Returns false if it is lost.
// Gradients are 32 x dI/dx and differences 32 x (cur - prev), so the sums are 1024 x the float
// ones; the update -G^-1 b doesn't depend on that scale.
static bool track_one_fix(const lk_ws_t *ws, const lk_params_t *p, float px, float py, float *ogx, float *ogy,
                          int *niter_out)
{
    int niter = 0;
    const int n = p->win > LK_MAX_WIN ? LK_MAX_WIN : (p->win | 1), half = n / 2, np = n + 2;
    int16_t P[(LK_MAX_WIN + 2) * (LK_MAX_WIN + 2)];
    int16_t Ix[LK_MAX_WIN * LK_MAX_WIN], Iy[LK_MAX_WIN * LK_MAX_WIN], C[LK_MAX_WIN * LK_MAX_WIN];
    const float eps2 = p->eps * p->eps;
    float gx = 0, gy = 0;

    for (int L = ws->levels; L >= 0; L--) {
        const float sc = 1.0f / (float)(1 << L);
        const float x = px * sc, y = py * sc;
        const img_t *cur = &ws->cur[L];

        sample_patch_fix(&ws->prev[L], x - half - 1, y - half - 1, np, P);
        int64_t a = 0, b = 0, c = 0;
        for (int j = 0; j < n; j++) {
            const int16_t *row = P + (j + 1) * np + 1;
            int32_t ra = 0, rb = 0, rc = 0;
            for (int i = 0; i < n; i++) {
                int dx = (row[i + 1] - row[i - 1]) >> 1;
                int dy = (row[i + np] - row[i - np]) >> 1;
                Ix[j * n + i] = (int16_t)dx;
                Iy[j * n + i] = (int16_t)dy;
                ra += dx * dx;
                rb += dx * dy;
                rc += dy * dy;
            }
            a += ra;
            b += rb;
            c += rc;
        }
        const float fa = (float)a, fb = (float)b, fc = (float)c;
        if (min_eig(fa, fb, fc) < LK_MIN_EIG * 1024.0f * (float)(n * n)) {
            *niter_out += niter;
            return false;
        }
        const float inv = 1.0f / (fa * fc - fb * fb);

        float pux = 0, puy = 0;
        for (int it = 0; it < p->iters; it++) {
            int ix, iy, w[4];
            weights_fix(x + gx - half, y + gy - half, &ix, &iy, w);
            int64_t ex = 0, ey = 0;
            if (patch_inside(cur, ix, iy, n)) {
                // Sample and accumulate in one pass; a row sum stays well inside int32.
                for (int j = 0; j < n; j++) {
                    const uint8_t *r0 = cur->px + (iy + j) * cur->stride + ix, *r1 = r0 + cur->stride;
                    const int16_t *pr = P + (j + 1) * np + 1, *gxr = Ix + j * n, *gyr = Iy + j * n;
                    int32_t sx = 0, sy = 0;
                    for (int i = 0; i < n; i++) {
                        int v = (w[0] * r0[i] + w[1] * r0[i + 1] + w[2] * r1[i] + w[3] * r1[i + 1] + LK_ROUND) >>
                                LK_SHIFT;
                        int d = v - pr[i];
                        sx += d * gxr[i];
                        sy += d * gyr[i];
                    }
                    ex += sx;
                    ey += sy;
                }
            } else {
                sample_patch_fix(cur, x + gx - half, y + gy - half, n, C);
                for (int j = 0; j < n; j++) {
                    const int16_t *pr = P + (j + 1) * np + 1, *cr = C + j * n, *gxr = Ix + j * n, *gyr = Iy + j * n;
                    int32_t sx = 0, sy = 0;
                    for (int i = 0; i < n; i++) {
                        int d = cr[i] - pr[i];
                        sx += d * gxr[i];
                        sy += d * gyr[i];
                    }
                    ex += sx;
                    ey += sy;
                }
            }
            const float fex = (float)ex, fey = (float)ey;
            float ux = -(fc * fex - fb * fey) * inv;
            float uy = -(fa * fey - fb * fex) * inv;
            gx += ux;
            gy += uy;
            niter++;
            if (ux * ux + uy * uy < eps2) break;
            // Oscillating around the minimum (OpenCV's test): take the midpoint and stop.
            if (it > 0 && fabsf(ux + pux) < 0.01f && fabsf(uy + puy) < 0.01f) {
                gx -= 0.5f * ux;
                gy -= 0.5f * uy;
                break;
            }
            pux = ux;
            puy = uy;
        }
        if (L > 0) {
            gx *= 2;
            gy *= 2;
        }
    }
    *ogx = gx;
    *ogy = gy;
    *niter_out += niter;
    return true;
}

// ---- PIE version -------------------------------------------------------------------------------
// Patches are 16 int16 lanes per row; the window (at most 15 wide) uses lanes 0..n-1 and the
// gradients are zeroed in the lanes beyond, so those lanes never count. The gradients come from
// patches sampled one pixel left/right and up/down: Ix = R - L = 64 x dI/dx, and the differences
// are 32 x (cur - prev), so the update -G^-1 b has to be doubled.

void lk_pie_sample16(const uint8_t *src, int stride, int rows, const int16_t w[4], int16_t *out);
void lk_pie_sub16(const int16_t *a, const int16_t *b, int rows, int16_t *out);
void lk_pie_dot16(const int16_t *a, const int16_t *b, int rows, int32_t out[2]);

#define LK_PIE_LANES 16

static inline int64_t xacc64(const int32_t o[2])
{
    int64_t v = ((int64_t)(o[1] & 0xff) << 32) | (uint32_t)o[0];
    if (v & ((int64_t)1 << 39)) v -= (int64_t)1 << 40;  // XACC is 40 bits, two's complement
    return v;
}

static inline int64_t dot16(const int16_t *a, const int16_t *b, int rows)
{
    int32_t o[2];
    lk_pie_dot16(a, b, rows, o);
    return xacc64(o);
}

static bool track_one_pie(const lk_ws_t *ws, const lk_params_t *p, float px, float py, float *ogx, float *ogy,
                          int *niter_out)
{
    const int n = p->win | 1, half = n / 2, R = LK_PIE_LANES;
    int16_t Pe[(15 + 2) * LK_PIE_LANES] __attribute__((aligned(16)));  // centre column, rows -1..n
    int16_t Lp[15 * LK_PIE_LANES] __attribute__((aligned(16)));
    int16_t Rp[15 * LK_PIE_LANES] __attribute__((aligned(16)));
    int16_t Ix[15 * LK_PIE_LANES] __attribute__((aligned(16)));
    int16_t Iy[15 * LK_PIE_LANES] __attribute__((aligned(16)));
    int16_t C[15 * LK_PIE_LANES] __attribute__((aligned(16)));
    int16_t D[15 * LK_PIE_LANES] __attribute__((aligned(16)));
    int16_t w[4] __attribute__((aligned(16)));
    const float eps2 = p->eps * p->eps;
    float gx = 0, gy = 0;
    int niter = 0;
    bool ok = true;

    for (int L = ws->levels; L >= 0 && ok; L--) {
        const float sc = 1.0f / (float)(1 << L);
        const float x0 = px * sc - half, y0 = py * sc - half;  // window corner at this level
        const img_t *pi = &ws->prev[L], *ci = &ws->cur[L];
        const int s = pi->stride;
        int ix, iy, wi[4];

        weights_fix(x0, y0, &ix, &iy, wi);
        if (!patch_inside(pi, ix - 1, iy - 1, n + 2)) {
            ok = false;
            break;
        }
        for (int k = 0; k < 4; k++) w[k] = (int16_t)wi[k];
        const uint8_t *base = pi->px + iy * s + ix;
        lk_pie_sample16(base - s, s, n + 2, w, Pe);
        lk_pie_sample16(base - 1, s, n, w, Lp);
        lk_pie_sample16(base + 1, s, n, w, Rp);
        lk_pie_sub16(Rp, Lp, n, Ix);
        lk_pie_sub16(Pe + 2 * R, Pe, n, Iy);
        for (int j = 0; j < n; j++) {
            for (int i = n; i < R; i++) Ix[j * R + i] = Iy[j * R + i] = 0;
        }
        const int16_t *Pc = Pe + R;  // rows 0..n-1

        const float fa = (float)dot16(Ix, Ix, n), fb = (float)dot16(Ix, Iy, n), fc = (float)dot16(Iy, Iy, n);
        if (min_eig(fa, fb, fc) < LK_MIN_EIG * 4096.0f * (float)(n * n)) {
            ok = false;
            break;
        }
        const float inv = 2.0f / (fa * fc - fb * fb);

        float pux = 0, puy = 0;
        for (int it = 0; it < p->iters; it++) {
            weights_fix(x0 + gx, y0 + gy, &ix, &iy, wi);
            if (!patch_inside(ci, ix, iy, n + 1)) {
                ok = false;
                break;
            }
            for (int k = 0; k < 4; k++) w[k] = (int16_t)wi[k];
            lk_pie_sample16(ci->px + iy * ci->stride + ix, ci->stride, n, w, C);
            lk_pie_sub16(C, Pc, n, D);
            const float ex = (float)dot16(D, Ix, n), ey = (float)dot16(D, Iy, n);
            float ux = -(fc * ex - fb * ey) * inv;
            float uy = -(fa * ey - fb * ex) * inv;
            gx += ux;
            gy += uy;
            niter++;
            if (ux * ux + uy * uy < eps2) break;
            if (it > 0 && fabsf(ux + pux) < 0.01f && fabsf(uy + puy) < 0.01f) {
                gx -= 0.5f * ux;
                gy -= 0.5f * uy;
                break;
            }
            pux = ux;
            puy = uy;
        }
        if (L > 0) {
            gx *= 2;
            gy *= 2;
        }
    }
    *ogx = gx;
    *ogy = gy;
    *niter_out += niter;
    return ok;
}

static int det_pie_selftest(void)
{
    enum { W = 80, H = 24, B = 20 };
    static lk_ws_t ws;  // only det_mem / det_cw and prev[0] are used
    static uint8_t mem[(W + 2 * B) * (H + 2 * B) + 64];
    img_t im = {.px = mem + B * (W + 2 * B) + B, .w = W, .h = H, .stride = W + 2 * B, .border = B, .mem = mem};
    uint32_t st = 0xBADF00Du;
    int bad = 0;

    memset(&ws, 0, sizeof ws);
    ws.det_cw = ((W + 15) / 16 + 1) * 16 + 2 * DET_PAD;
    ws.det_mem[0] = heap_caps_aligned_alloc(16, (size_t)DET_ROWS * ws.det_cw * sizeof(int16_t),
                                            MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!ws.det_mem[0]) return 1;
    for (int t = 0; t < 20; t++) {
        for (size_t i = 0; i < sizeof mem; i++) {
            st ^= st << 13;
            st ^= st >> 17;
            st ^= st << 5;
            mem[i] = (t % 4 == 0) ? ((st & 1) ? 255 : 0) : (uint8_t)st;
        }
        const int x0 = 8, nch = 4, y = 10;
        det_rows_t b;
        det_rows(&ws, 0, &b);
        for (int r = y - 1; r <= y + 1; r++) det_row(&im, r, x0, nch, &b);
        for (int k = 0; k < 3; k++)
            det_pie_add3(b.h[(y - 1) % 3][k], b.h[y % 3][k], b.h[(y + 1) % 3][k], nch, b.sum[k]);
        for (int k = 1; k < 16 * nch - 1; k++) {
            int a = 0, bb = 0, c = 0;
            for (int v = -1; v <= 1; v++) {
                for (int u = -1; u <= 1; u++) {
                    const uint8_t *p = im.px + (y + v) * im.stride + x0 + k + u;
                    int dx = p[1] - p[-1], dy = p[im.stride] - p[-im.stride];
                    a += (dx * dx) >> 5;
                    bb += (dx * dy) >> 5;
                    c += (dy * dy) >> 5;
                }
            }
            bad += (b.sum[0][k] != a) + (b.sum[1][k] != bb) + (b.sum[2][k] != c);
        }
    }
    heap_caps_free(ws.det_mem[0]);
    return bad;
}

int lk_pie_selftest(void)
{
    int det_bad = det_pie_selftest();
    enum { W = 64, H = 40 };
    static uint8_t img[W * H + 64];
    int16_t a[15 * 16] __attribute__((aligned(16))), b[15 * 16] __attribute__((aligned(16)));
    int16_t d[15 * 16] __attribute__((aligned(16)));
    int16_t w[4] __attribute__((aligned(16)));
    uint32_t st = 0xC0FFEEu;
    int bad = 0;

    for (int t = 0; t < 100; t++) {
        for (int i = 0; i < W * H; i++) {
            st ^= st << 13;
            st ^= st >> 17;
            st ^= st << 5;
            img[i] = (t % 5 == 0) ? ((st & 1) ? 255 : 0) : (uint8_t)st;
        }
        float fx = (float)(st % 1000) / 1000.0f, fy = (float)((st >> 10) % 1000) / 1000.0f;
        int ix, iy, wi[4];
        weights_fix(3.0f + t % 7 + fx, 2.0f + t % 5 + fy, &ix, &iy, wi);
        for (int k = 0; k < 4; k++) w[k] = (int16_t)wi[k];
        const uint8_t *src = img + iy * W + ix;
        lk_pie_sample16(src, W, 15, w, a);
        for (int j = 0; j < 15; j++) {
            for (int i = 0; i < 16; i++) {
                const uint8_t *r0 = src + j * W + i, *r1 = r0 + W;
                int v = ((wi[0] * r0[0]) >> 9) + ((wi[1] * r0[1]) >> 9) + ((wi[2] * r1[0]) >> 9) + ((wi[3] * r1[1]) >> 9);
                bad += a[j * 16 + i] != v;
            }
        }
        // sub16 and dot16, with values of both signs at full scale
        for (int i = 0; i < 15 * 16; i++) {
            st ^= st << 13;
            st ^= st >> 17;
            st ^= st << 5;
            b[i] = (int16_t)((int)(st % 16321) - 8160);
        }
        lk_pie_sub16(a, b, 15, d);
        int64_t want = 0;
        for (int i = 0; i < 15 * 16; i++) {
            bad += d[i] != (int16_t)(a[i] - b[i]);
            want += (int64_t)d[i] * b[i] * 2;  // same as dot16(d, 2b) below
        }
        for (int i = 0; i < 15 * 16; i++) b[i] = (int16_t)(b[i] * 2);
        bad += dot16(d, b, 15) != want;
    }
    return bad + det_bad;
}

typedef struct {
    const lk_ws_t *ws;
    const lk_params_t *p;
    float fx[2][LK_MAX_PTS], fy[2][LK_MAX_PTS];
    int used[2], iters[2];
} lk_ctx_t;

// Part `part` of `nparts` tracks every nparts-th feature (they are sorted strongest first).
static void track_part(void *arg, int part, int nparts)
{
    lk_ctx_t *ctx = arg;
    const lk_ws_t *ws = ctx->ws;
    const lk_params_t *p = ctx->p;
    const int n = p->win > LK_MAX_WIN ? LK_MAX_WIN : (p->win | 1), half = n / 2, np = n + 2;
    float P[(LK_MAX_WIN + 2) * (LK_MAX_WIN + 2)];
    float Ix[LK_MAX_WIN * LK_MAX_WIN], Iy[LK_MAX_WIN * LK_MAX_WIN], C[LK_MAX_WIN * LK_MAX_WIN];
    float *fx = ctx->fx[part], *fy = ctx->fy[part];
    const float eps2 = p->eps * p->eps;
    int used = 0, niter = 0;

    for (int k = part; k < ws->n_pts; k += nparts) {
        float gx = 0, gy = 0;
        bool ok = true;
        if (p->mode == LK_PIE && p->win <= 15) {
            ok = track_one_pie(ws, p, ws->px[k], ws->py[k], &gx, &gy, &niter);
        } else if (p->mode != LK_FLOAT) {
            ok = track_one_fix(ws, p, ws->px[k], ws->py[k], &gx, &gy, &niter);
        } else for (int L = ws->levels; L >= 0 && ok; L--) {
            const float sc = 1.0f / (float)(1 << L);
            const float x = ws->px[k] * sc, y = ws->py[k] * sc;

            // Previous frame: window plus a one pixel ring for the central differences.
            sample_patch(&ws->prev[L], x - half - 1, y - half - 1, np, P);
            float a = 0, b = 0, c = 0;
            for (int j = 0; j < n; j++) {
                const float *row = P + (j + 1) * np + 1;
                for (int i = 0; i < n; i++) {
                    float dx = 0.5f * (row[i + 1] - row[i - 1]);
                    float dy = 0.5f * (row[i + np] - row[i - np]);
                    Ix[j * n + i] = dx;
                    Iy[j * n + i] = dy;
                    a += dx * dx;
                    b += dx * dy;
                    c += dy * dy;
                }
            }
            if (min_eig(a, b, c) < LK_MIN_EIG * (float)(n * n)) {
                ok = false;
                break;
            }
            const float det = a * c - b * b, inv = 1.0f / det;

            float pux = 0, puy = 0;
            for (int it = 0; it < p->iters; it++) {
                sample_patch(&ws->cur[L], x + gx - half, y + gy - half, n, C);
                float ex = 0, ey = 0;
                for (int j = 0; j < n; j++) {
                    const float *prow = P + (j + 1) * np + 1;
                    for (int i = 0; i < n; i++) {
                        float e = C[j * n + i] - prow[i];
                        ex += Ix[j * n + i] * e;
                        ey += Iy[j * n + i] * e;
                    }
                }
                float ux = -(c * ex - b * ey) * inv;
                float uy = -(a * ey - b * ex) * inv;
                gx += ux;
                gy += uy;
                niter++;
                if (ux * ux + uy * uy < eps2) break;
                // Oscillating around the minimum (OpenCV's test): take the midpoint and stop.
                if (it > 0 && fabsf(ux + pux) < 0.01f && fabsf(uy + puy) < 0.01f) {
                    gx -= 0.5f * ux;
                    gy -= 0.5f * uy;
                    break;
                }
                pux = ux;
                puy = uy;
            }
            if (L > 0) {
                gx *= 2;
                gy *= 2;
            }
        }
        if (!ok) continue;
        float ex = ws->px[k] + gx, ey = ws->py[k] + gy;
        if (ex < 0 || ey < 0 || ex > (float)(ws->prev[0].w - 1) || ey > (float)(ws->prev[0].h - 1)) continue;
        fx[used] = gx;
        fy[used] = gy;
        used++;
    }
    ctx->used[part] = used;
    ctx->iters[part] = niter;
}

void lk_track(const lk_ws_t *ws, const lk_params_t *p, par_t *par, flow_result_t *r)
{
    lk_ctx_t c = {.ws = ws, .p = p};
    par_run(par, track_part, &c);
    int used = c.used[0];
    r->n_iter = c.iters[0] + (par ? c.iters[1] : 0);
    if (par) {
        for (int i = 0; i < c.used[1]; i++, used++) {
            c.fx[0][used] = c.fx[1][i];
            c.fy[0][used] = c.fy[1][i];
        }
    }
    float *fx = c.fx[0], *fy = c.fy[0];

    r->n_used = used;
    r->n_total = ws->n_pts;
    r->valid = used > 0;
    if (used) {
        // median_f reorders, so take the spread from copies.
        float cx[2 * LK_MAX_PTS], cy[LK_MAX_PTS], tmp[2 * LK_MAX_PTS];
        memcpy(cx, fx, sizeof(float) * used);
        memcpy(cy, fy, sizeof(float) * used);
        r->fx = median_f(cx, used);
        r->fy = median_f(cy, used);
        r->sd = median_sd(fx, fy, used, r->fx, r->fy, tmp);
    }
}
