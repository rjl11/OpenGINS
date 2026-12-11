#include "flow_sad.h"

#include <stdlib.h>
#include <string.h>

#define SAD_MAX_SEARCH 8
#define PIE_MAX_SEARCH 4  // the search area of an 8x8 block must fit in 16 bytes
#define PIE_ROWS (8 + 2 * PIE_MAX_SEARCH)
#define PIE_SHIFTS (2 * PIE_MAX_SEARCH + 1)

void sad8x8_pie_col(const uint8_t *a, const uint8_t *b, int n, uint32_t *out, int out_stride);

static inline uint32_t sad_block(const uint8_t *a, const uint8_t *b, int stride, int n)
{
    uint32_t s = 0;
    for (int y = 0; y < n; y++) {
        for (int x = 0; x < n; x++) s += (uint32_t)abs((int)a[x] - (int)b[x]);
        a += stride;
        b += stride;
    }
    return s;
}

static uint32_t texture(const uint8_t *a, int stride, int n)
{
    uint32_t s = 0;
    for (int y = 0; y < n; y++) {
        for (int x = 0; x < n; x++) {
            s += (uint32_t)abs((int)a[x + 1] - (int)a[x]) + (uint32_t)abs((int)a[x + stride] - (int)a[x]);
        }
        a += stride;
    }
    return s;
}

// Sub-pixel position of the minimum of a V-shaped cost from its values at -1, 0, +1.
static inline float equiangular(float sm, float s0, float sp)
{
    float d = (sm > sp ? sm : sp) - s0;
    return d > 0 ? 0.5f * (sm - sp) / d : 0.0f;
}

// SAD table for one block, C: sad[(j + S) * side + (i + S)] for offsets i, j in -S..S.
static void search_c(const uint8_t *a, const img_t *cur, int bx, int by, int n, int S, uint32_t *sad)
{
    const int side = 2 * S + 1, stride = cur->stride;
    for (int j = -S; j <= S; j++) {
        const uint8_t *row = cur->px + (by + j) * stride + bx;
        for (int i = -S; i <= S; i++) sad[(j + S) * side + (i + S)] = sad_block(a, row + i, stride, n);
    }
}

// Same table with the PIE kernel. The search area is copied once into one packed, aligned
// 8-byte-wide strip per horizontal offset, so the kernel only does aligned loads.
static void search_pie(const uint8_t *a, const img_t *cur, int bx, int by, int S, uint32_t *sad)
{
    const int side = 2 * S + 1, rows = 8 + 2 * S, width = 8 + 2 * S, stride = cur->stride;
    uint8_t apack[64] __attribute__((aligned(16)));
    uint32_t strips[PIE_SHIFTS * PIE_ROWS * 2] __attribute__((aligned(16)));

    for (int y = 0; y < 8; y++) memcpy(apack + 8 * y, a + y * stride, 8);

    const uint8_t *src = cur->px + (by - S) * stride + (bx - S);
    for (int r = 0; r < rows; r++, src += stride) {
        uint32_t w[5] = {0};
        memcpy(w, src, (size_t)width);
        for (int i = 0; i < side; i++) {
            const int k = i >> 2, s = 8 * (i & 3);
            uint32_t lo, hi;
            if (s == 0) {
                lo = w[k];
                hi = w[k + 1];
            } else {
                lo = (w[k] >> s) | (w[k + 1] << (32 - s));
                hi = (w[k + 1] >> s) | (w[k + 2] << (32 - s));
            }
            uint32_t *d = strips + 2 * (i * rows + r);
            d[0] = lo;
            d[1] = hi;
        }
    }
    for (int i = 0; i < side; i++) {
        sad8x8_pie_col(apack, (const uint8_t *)(strips + 2 * i * rows), side, sad + i, side * 4);
    }
}

typedef struct {
    const img_t *prev, *cur;
    const sad_params_t *p;
    bool pie;
    float vx[2][SAD_MAX_BLOCKS], vy[2][SAD_MAX_BLOCKS];
    int used[2], total[2];
} sad_ctx_t;

// Part `part` of `nparts` takes every nparts-th row of blocks.
static void sad_part(void *arg, int part, int nparts)
{
    sad_ctx_t *c = arg;
    const img_t *prev = c->prev, *cur = c->cur;
    const int n = c->p->block, S = c->p->search, stride = prev->stride, side = 2 * S + 1;
    const int m = S + 1;  // margin: the sub-pixel fit looks one pixel past the search range
    uint32_t sad[(2 * SAD_MAX_SEARCH + 1) * (2 * SAD_MAX_SEARCH + 1)];
    float *vx = c->vx[part], *vy = c->vy[part];
    int used = 0, total = 0, row = 0;

    for (int by = m; by + n + m <= prev->h; by += c->p->step, row++) {
        if (row % nparts != part) continue;
        for (int bx = m; bx + n + m <= prev->w; bx += c->p->step) {
            if (total >= SAD_MAX_BLOCKS) goto done;
            total++;
            const uint8_t *a = prev->px + by * stride + bx;
            if (texture(a, stride, n) < (uint32_t)(c->p->min_texture * n * n)) continue;

            if (c->pie) search_pie(a, cur, bx, by, S, sad);
            else search_c(a, cur, bx, by, n, S, sad);

            uint32_t best = UINT32_MAX;
            int bi = 0, bj = 0;
            for (int j = 0; j < side; j++) {
                for (int i = 0; i < side; i++) {
                    if (sad[j * side + i] < best) {
                        best = sad[j * side + i];
                        bi = i - S;
                        bj = j - S;
                    }
                }
            }
            // A minimum on the edge of the search window is likely motion beyond it.
            if (bi == -S || bi == S || bj == -S || bj == S) continue;

            const uint32_t *t = &sad[(bj + S) * side + (bi + S)];
            vx[used] = (float)bi + equiangular((float)t[-1], (float)t[0], (float)t[1]);
            vy[used] = (float)bj + equiangular((float)t[-side], (float)t[0], (float)t[side]);
            used++;
        }
    }
done:
    c->used[part] = used;
    c->total[part] = total;
}

void flow_sad(const img_t *prev, const img_t *cur, const sad_params_t *p, sad_kernel_t k, par_t *par,
              flow_result_t *r)
{
    sad_ctx_t c = {.prev = prev, .cur = cur, .p = p};
    c.pie = k == SAD_PIE && p->block == 8 && p->search <= PIE_MAX_SEARCH;
    r->valid = false;
    if (p->search > SAD_MAX_SEARCH) return;

    par_run(par, sad_part, &c);

    // Join the parts (part 1 is empty on one core).
    const int nparts = par ? 2 : 1;
    int used = c.used[0], total = c.total[0];
    for (int q = 1; q < nparts; q++) {
        for (int i = 0; i < c.used[q] && used < SAD_MAX_BLOCKS; i++, used++) {
            c.vx[0][used] = c.vx[q][i];
            c.vy[0][used] = c.vy[q][i];
        }
        total += c.total[q];
    }
    r->n_used = used;
    r->n_total = total;
    if (used == 0) return;
    // median_f reorders c.vx[1] / c.vy[1] copies; the spread uses the originals.
    float *mx = c.vx[1], *my = c.vy[1];
    memcpy(mx, c.vx[0], sizeof(float) * used);
    memcpy(my, c.vy[0], sizeof(float) * used);
    r->fx = median_f(mx, used);
    r->fy = median_f(my, used);
    float tmp[2 * SAD_MAX_BLOCKS];
    r->sd = median_sd(c.vx[0], c.vy[0], used, r->fx, r->fy, tmp);
    r->valid = true;
}

int sad_pie_selftest(void)
{
    // Random 16x16 areas, including the extremes 0 and 255, against the C table.
    enum { W = 32, H = 32, S = 4 };
    static uint8_t buf[W * H];
    img_t im = {.px = buf, .w = W, .h = H, .stride = W};
    uint32_t st = 0x1234567u, a[81], b[81];
    int bad = 0;
    for (int t = 0; t < 200; t++) {
        for (int i = 0; i < W * H; i++) {
            st ^= st << 13;
            st ^= st >> 17;
            st ^= st << 5;
            buf[i] = (t % 4 == 0) ? ((st & 1) ? 255 : 0) : (uint8_t)st;
        }
        int bx = 5 + t % 3, by = 6 + t % 5;  // vary the alignment of the source rows
        const uint8_t *blk = buf + by * W + bx;
        search_c(blk, &im, bx, by, 8, S, a);
        search_pie(blk, &im, bx, by, S, b);
        for (int i = 0; i < 81; i++) bad += a[i] != b[i];
    }
    return bad;
}
