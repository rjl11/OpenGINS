// Pyramidal Lucas-Kanade flow, cut down from what pi/flow does with OpenCV:
// Shi-Tomasi features picked on a grid, a square window, a few pyramid levels, median of the tracks.
#pragma once

#include "img.h"
#include "par.h"

#define LK_MAX_LEVELS 3
#define LK_MAX_PTS 64
#define LK_MAX_WIN 21

typedef struct {
    int max_corners;  // 60 in pi/flow
    int win;          // window side [px], odd, 15 in pi/flow
    int levels;       // pyramid levels above the base, 2 in pi/flow
    int iters;        // iterations per level at most
    float eps;        // stop when the update is below this [px]
    int grid;         // features are picked best-per-cell on a grid x grid layout
    int mode;         // lk_mode_t
} lk_params_t;

typedef enum {
    LK_FLOAT = 0,  // float bilinear sampling and sums
    LK_FIXED,      // fixed point, integer bilinear weights as in OpenCV's tracker
    LK_PIE,        // fixed point on the PIE SIMD unit; needs win <= 15, else runs LK_FIXED
} lk_mode_t;

typedef struct {
    img_t prev[LK_MAX_LEVELS + 1];  // all levels owned, with borders
    img_t cur[LK_MAX_LEVELS + 1];
    int levels;
    float px[LK_MAX_PTS], py[LK_MAX_PTS];
    int n_pts;
    int16_t *det_mem[2];  // row buffers of the PIE detection, one set per core
    int det_cw;           // int16 elements per row buffer
} lk_ws_t;

// Allocates the pyramid levels above the base for frames of w x h with the given heap caps.
bool lk_ws_init(lk_ws_t *ws, int w, int h, int levels, uint32_t caps);
void lk_ws_free(lk_ws_t *ws);
void lk_ws_flush(const lk_ws_t *ws);

// Copies img into level 0 and builds the levels above it by 2x2 averaging, all with replicated borders.
void lk_build_pyr(lk_ws_t *ws, const img_t *img, bool is_cur);
// Picks features on the previous frame's base level.
// With mode LK_PIE it runs on the PIE unit, split across both cores when par is not NULL.
int lk_detect(lk_ws_t *ws, const lk_params_t *p, par_t *par);
// Tracks the features from prev to cur through the pyramids; par NULL for one core, else the
// features are split across both cores.
void lk_track(const lk_ws_t *ws, const lk_params_t *p, par_t *par, flow_result_t *r);

// Checks the PIE kernels against C on random data. Returns the number of mismatches.
int lk_pie_selftest(void);
