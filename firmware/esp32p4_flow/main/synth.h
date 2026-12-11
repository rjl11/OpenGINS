// Synthetic textured scene: frames are bilinear crops of it at sub-pixel offsets,
// so the true flow between two frames is known exactly.
#pragma once

#include "img.h"

typedef struct {
    img_t base;
} synth_t;

#define SYNTH_W 512
#define SYNTH_H 384

// Builds the scene (smoothed noise, contrast stretched) in PSRAM.
bool synth_init(synth_t *s, uint32_t seed);
// Renders dst from the scene with its top left corner at (ox, oy) scene pixels.
void synth_render(const synth_t *s, img_t *dst, float ox, float oy);
