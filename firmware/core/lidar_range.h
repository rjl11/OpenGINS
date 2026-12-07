/*
 * Rodless survey pole (plans/rodless-pole.md): the TF-Luna's readings
 * (firmware/drivers/tfluna) to one range along the pole axis, and the
 * antenna height over the ground from it.
 *
 * A short window of readings (lidar_range_push(), each with its time and
 * whether the driver rated it ok) gives the median of the good ones. The
 * range is valid only while the newest good reading is recent and at least
 * half the window's readings were good, so a beam that only now and then
 * finds the ground never sets the pole length. No SDK calls: host-tested by
 * firmware/tools/test_lidar_range.c.
 */
#ifndef LIDAR_RANGE_H
#define LIDAR_RANGE_H

#include <stdbool.h>
#include <stdint.h>

#define LIDAR_RANGE_N 32 /* readings kept: 320 ms at 100 Hz */

typedef struct {
    uint64_t t_us;
    float range_m;
    bool ok;
} lidar_reading_t;

typedef struct {
    lidar_reading_t ring[LIDAR_RANGE_N];
    unsigned head, count;
    uint32_t window_us;  /* readings this old or newer form the median */
    uint32_t max_age_us; /* the newest good reading at most this old  */
} lidar_range_t;

typedef struct {
    bool valid;
    float range_m; /* median of the window's good readings          */
    float sd_m;    /* 1-sigma: the larger of their scatter and the datasheet's */
    int n_ok, n;   /* good readings and all readings in the window  */
    uint32_t age_us; /* of the newest good reading, 0 when none       */
} lidar_range_out_t;

void lidar_range_init(lidar_range_t *r, uint32_t window_us, uint32_t max_age_us);
void lidar_range_reset(lidar_range_t *r);
void lidar_range_push(lidar_range_t *r, uint64_t t_us, float range_m, bool ok);

/* The range at now_us (see above). Fills *out either way. */
bool lidar_range_get(const lidar_range_t *r, uint64_t now_us, lidar_range_out_t *out);

/* The TF-Luna's rated accuracy at a range: 6 cm up to 6 m, 1 % beyond. */
float lidar_range_spec_sd(float range_m);

/* The antenna above the ground along the pole axis: the lidar's zero point
 * offset_m below the antenna phase centre, plus the range. */
static inline float lidar_rodless_height(float range_m, float offset_m) { return offset_m + range_m; }

#endif /* LIDAR_RANGE_H */
