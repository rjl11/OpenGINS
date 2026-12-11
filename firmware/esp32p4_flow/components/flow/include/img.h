// 8-bit grey image and the flow result shared by both algorithms.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint8_t *px;    // pixel (0, 0)
    int w, h, stride;
    int border;     // valid pixels around the image (replicated edges), 0 for a plain image
    uint8_t *mem;   // the allocation
    size_t bytes;   // its size, a multiple of IMG_ALIGN
} img_t;

#define IMG_ALIGN 128  // L2 cache line on the P4

// Allocates w*h pixels with the given heap caps (MALLOC_CAP_INTERNAL or MALLOC_CAP_SPIRAM).
bool img_alloc(img_t *img, int w, int h, uint32_t caps);
// Same with `border` extra pixels on every side, to be filled by img_fill_border().
bool img_alloc_border(img_t *img, int w, int h, int border, uint32_t caps);
// Replicates the edge pixels into the border.
void img_fill_border(img_t *img);
void img_free(img_t *img);
// Writes the image back to memory and drops it from the cache, as if a DMA had just filled it.
void img_flush(const img_t *img);

// Flow from the previous to the current frame in pixels: a point at p in prev is at p + f in cur.
typedef struct {
    float fx, fy;
    int n_used;   // blocks or features that went into the median
    int n_total;  // blocks or features tried
    int n_iter;   // LK: iterations summed over features and levels
    float sd;     // 1-sigma of each axis of the median [px]: 1.2533 x MAD / sqrt(n), as pi/flow
    bool valid;
} flow_result_t;

// Median of n floats; reorders v. n must be > 0.
float median_f(float *v, int n);
// 1-sigma of the median of n points (vx, vy) around (mx, my): 1.2533 x MAD / sqrt(n), the MAD over
// both axes' residuals. Uses tmp[2n].
float median_sd(const float *vx, const float *vy, int n, float mx, float my, float *tmp);
