#include "img.h"

#include <math.h>
#include <string.h>

#include "esp_cache.h"
#include "esp_heap_caps.h"

bool img_alloc_border(img_t *img, int w, int h, int border, uint32_t caps)
{
    const int stride = w + 2 * border;
    // 64 bytes of slack: the PIE patch sampler reads up to 32 bytes past a row start.
    size_t bytes = ((size_t)stride * (h + 2 * border) + 64 + IMG_ALIGN - 1) / IMG_ALIGN * IMG_ALIGN;
    img->mem = heap_caps_aligned_alloc(IMG_ALIGN, bytes, caps | MALLOC_CAP_8BIT);
    img->px = img->mem ? img->mem + border * stride + border : NULL;
    img->w = w;
    img->h = h;
    img->stride = stride;
    img->border = border;
    img->bytes = bytes;
    return img->mem != NULL;
}

bool img_alloc(img_t *img, int w, int h, uint32_t caps)
{
    return img_alloc_border(img, w, h, 0, caps);
}

void img_fill_border(img_t *img)
{
    const int b = img->border, s = img->stride;
    if (b == 0) return;
    for (int y = 0; y < img->h; y++) {
        uint8_t *r = img->px + y * s;
        memset(r - b, r[0], (size_t)b);
        memset(r + img->w, r[img->w - 1], (size_t)b);
    }
    for (int y = 1; y <= b; y++) {
        memcpy(img->px - y * s - b, img->px - b, (size_t)s);
        memcpy(img->px + (img->h - 1 + y) * s - b, img->px + (img->h - 1) * s - b, (size_t)s);
    }
}

void img_free(img_t *img)
{
    heap_caps_free(img->mem);
    img->mem = img->px = NULL;
}

void img_flush(const img_t *img)
{
    // Fails harmlessly on memory the data cache doesn't cover.
    (void)esp_cache_msync(img->mem, img->bytes,
                          ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_INVALIDATE |
                              ESP_CACHE_MSYNC_FLAG_UNALIGNED);
}

float median_sd(const float *vx, const float *vy, int n, float mx, float my, float *tmp)
{
    if (n <= 0) return 0;
    for (int i = 0; i < n; i++) {
        tmp[2 * i] = vx[i] > mx ? vx[i] - mx : mx - vx[i];
        tmp[2 * i + 1] = vy[i] > my ? vy[i] - my : my - vy[i];
    }
    return 1.2533f * median_f(tmp, 2 * n) / sqrtf((float)n);
}

float median_f(float *v, int n)
{
    // Insertion sort: n is at most a few hundred.
    for (int i = 1; i < n; i++) {
        float x = v[i];
        int j = i - 1;
        while (j >= 0 && v[j] > x) {
            v[j + 1] = v[j];
            j--;
        }
        v[j + 1] = x;
    }
    return (n & 1) ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
}
