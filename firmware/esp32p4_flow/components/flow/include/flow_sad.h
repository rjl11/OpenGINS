// Block matching flow in the style of PX4FLOW: 8x8 blocks on a grid, full SAD search,
// equiangular sub-pixel fit, median over the blocks.
#pragma once

#include "img.h"
#include "par.h"

typedef struct {
    int block;   // block side [px], 8
    int search;  // search range +-[px]
    int step;    // grid spacing of the blocks [px]
    int min_texture;  // minimum mean |gradient| per block pixel to use the block
} sad_params_t;

typedef enum {
    SAD_C,    // plain C
    SAD_PIE,  // PIE SIMD; needs block 8 and search <= 4, else falls back to C
} sad_kernel_t;

#define SAD_MAX_BLOCKS 256

// par: NULL for one core, else the blocks are split across both cores.
void flow_sad(const img_t *prev, const img_t *cur, const sad_params_t *p, sad_kernel_t k, par_t *par,
              flow_result_t *r);

// Checks the PIE kernel against the C one on random blocks. Returns the number of mismatches.
int sad_pie_selftest(void);
