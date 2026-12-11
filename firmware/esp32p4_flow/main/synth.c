#include "synth.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"

static uint32_t xorshift32(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return *s = x;
}

// Box blur of radius r along rows (dx=1) or columns (dx=0), src -> dst, clamped edges.
static void box_blur(const uint16_t *src, uint16_t *dst, int w, int h, int r, int along_rows)
{
    int n = along_rows ? w : h, m = along_rows ? h : w;
    for (int j = 0; j < m; j++) {
        for (int i = 0; i < n; i++) {
            uint32_t sum = 0;
            for (int k = -r; k <= r; k++) {
                int t = i + k;
                t = t < 0 ? 0 : (t >= n ? n - 1 : t);
                sum += along_rows ? src[j * w + t] : src[t * w + j];
            }
            uint16_t v = (uint16_t)(sum / (2 * r + 1));
            if (along_rows) dst[j * w + i] = v;
            else dst[i * w + j] = v;
        }
    }
}

bool synth_init(synth_t *s, uint32_t seed)
{
    const int w = SYNTH_W, h = SYNTH_H, n = w * h;
    if (!img_alloc(&s->base, w, h, MALLOC_CAP_SPIRAM)) return false;
    uint16_t *a = heap_caps_malloc(n * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    uint16_t *b = heap_caps_malloc(n * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    if (!a || !b) {
        heap_caps_free(a);
        heap_caps_free(b);
        img_free(&s->base);
        return false;
    }

    uint32_t st = seed ? seed : 1;
    for (int i = 0; i < n; i++) a[i] = (uint16_t)(xorshift32(&st) >> 20);  // 0..4095

    // Two passes of a 5x5 box: blobs of a few pixels, like ground texture seen from above.
    for (int pass = 0; pass < 2; pass++) {
        box_blur(a, b, w, h, 2, 1);
        box_blur(b, a, w, h, 2, 0);
    }

    uint16_t lo = 0xffff, hi = 0;
    for (int i = 0; i < n; i++) {
        if (a[i] < lo) lo = a[i];
        if (a[i] > hi) hi = a[i];
    }
    float k = hi > lo ? 255.0f / (float)(hi - lo) : 1.0f;
    for (int i = 0; i < n; i++) s->base.px[i] = (uint8_t)lrintf((float)(a[i] - lo) * k);

    heap_caps_free(a);
    heap_caps_free(b);
    return true;
}

void synth_render(const synth_t *s, img_t *dst, float ox, float oy)
{
    const img_t *src = &s->base;
    int ix = (int)floorf(ox), iy = (int)floorf(oy);
    float ax = ox - (float)ix, ay = oy - (float)iy;
    // Same fractional part for every pixel, so the weights are constant.
    float w00 = (1 - ax) * (1 - ay), w01 = ax * (1 - ay), w10 = (1 - ax) * ay, w11 = ax * ay;
    for (int y = 0; y < dst->h; y++) {
        const uint8_t *r0 = src->px + (iy + y) * src->stride + ix;
        const uint8_t *r1 = r0 + src->stride;
        uint8_t *d = dst->px + y * dst->stride;
        for (int x = 0; x < dst->w; x++) {
            float v = w00 * r0[x] + w01 * r0[x + 1] + w10 * r1[x] + w11 * r1[x + 1];
            d[x] = (uint8_t)(v + 0.5f);
        }
    }
}
