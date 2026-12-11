// Optical flow benchmark for the ESP32-P4: how long block matching and Lucas-Kanade take per frame
// at the resolutions a 100 Hz flow sensor would use, and how close they get to the known shift.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_chip_info.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "flow_lk.h"
#include "flow_sad.h"
#include "pie_probe.h"
#include "synth.h"

#define FRAMES 500
#define WARMUP 20
#define TASK_STACK 24576

// LK-FIX: fixed-point tracking with the same settings as LK; LK-PIE: the same on the PIE SIMD unit;
// LK-PIE30: LK-PIE with 30 features.
typedef enum { ALG_SAD_C, ALG_SAD_PIE, ALG_LK, ALG_LK_FIX, ALG_LK_PIE, ALG_LK_PIE30, ALG_N } alg_t;
static const char *const ALG_NAME[ALG_N] = {"SAD-C", "SAD-PIE", "LK", "LK-FIX", "LK-PIE", "LK-PIE30"};
// Which algorithms to run (bit = alg_t); all of them for a full table.
#define ALG_MASK ((1u << ALG_N) - 1)

typedef struct {
    int w, h;
    sad_params_t sad;
    lk_params_t lk;
} res_cfg_t;

static const res_cfg_t RES[] = {
    {64, 64, {8, 4, 8, 4}, {60, 15, 1, 10, 0.03f, 8, LK_FLOAT}},
    {160, 120, {8, 4, 16, 4}, {60, 15, 2, 10, 0.03f, 8, LK_FLOAT}},
    {320, 200, {8, 4, 24, 4}, {60, 15, 2, 10, 0.03f, 8, LK_FLOAT}},
};

static const struct {
    const char *name;
    uint32_t caps;
} MEM[] = {
    {"SRAM", MALLOC_CAP_INTERNAL},
    // PSRAM rows are in results/*_pie_split.txt; this run is SRAM only.
};

typedef struct {
    // in
    alg_t alg;
    const res_cfg_t *res;
    uint32_t caps;
    par_t *par;  // NULL: one core; else split across both
    SemaphoreHandle_t done;
    // out
    bool ok;
    float mean_ms, p99_ms, max_ms, mcyc, detect_ms, rms_px, mean_used, mean_iter;
    int n_valid, n_total;
} job_t;

static synth_t s_scene;

static int cmp_u32(const void *a, const void *b)
{
    uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;
    return x < y ? -1 : (x > y);
}

static void job_run(job_t *j)
{
    const int w = j->res->w, h = j->res->h;
    img_t prev = {0}, cur = {0};
    lk_ws_t ws;
    uint32_t *us = malloc(FRAMES * sizeof(uint32_t));
    bool have_ws = false;

    j->ok = false;
    if (!us || !img_alloc(&prev, w, h, j->caps) || !img_alloc(&cur, w, h, j->caps)) goto out;
    const bool is_lk = j->alg >= ALG_LK;
    lk_params_t lkp = j->res->lk;
    lkp.mode = j->alg == ALG_LK_FIX ? LK_FIXED : (j->alg >= ALG_LK_PIE ? LK_PIE : LK_FLOAT);
    if (j->alg == ALG_LK_PIE30) lkp.max_corners = 30;
    if (is_lk) {
        if (!lk_ws_init(&ws, w, h, lkp.levels, j->caps)) goto out;
        have_ws = true;
    }

    double sum_cyc = 0, sum_det = 0, sum_err2 = 0, sum_used = 0, sum_iter = 0, sum_tracks = 0;
    int n_valid = 0, n_total = 0;
    const float rx = (float)(SYNTH_W - w - 24), ry = (float)(SYNTH_H - h - 24);

    for (int k = 0; k < FRAMES + WARMUP; k++) {
        // Known flow, within the +-4 px search of the block matcher.
        const float tfx = 2.5f * sinf(0.37f * k) + 0.13f, tfy = 1.8f * cosf(0.23f * k) - 0.21f;
        const float ox = 8.0f + fmodf(13.37f * k, rx), oy = 8.0f + fmodf(7.91f * k, ry);
        synth_render(&s_scene, &prev, ox, oy);
        synth_render(&s_scene, &cur, ox - tfx, oy - tfy);
        img_flush(&prev);
        img_flush(&cur);

        flow_result_t r = {0};
        int64_t td0 = 0, td1 = 0;
        if (is_lk) {
            // In a stream the previous pyramid is the last frame's, so it is not timed.
            lk_build_pyr(&ws, &prev, false);
            lk_ws_flush(&ws);
            td0 = esp_timer_get_time();
            lk_detect(&ws, &lkp, j->par);
            td1 = esp_timer_get_time();
        }

        const int64_t t0 = esp_timer_get_time();
        const uint32_t c0 = esp_cpu_get_cycle_count();
        if (is_lk) {
            lk_build_pyr(&ws, &cur, true);
            lk_track(&ws, &lkp, j->par, &r);
        } else {
            flow_sad(&prev, &cur, &j->res->sad, j->alg == ALG_SAD_PIE ? SAD_PIE : SAD_C, j->par, &r);
        }
        const uint32_t c1 = esp_cpu_get_cycle_count();
        const int64_t t1 = esp_timer_get_time();

        if (k >= WARMUP) {
            us[k - WARMUP] = (uint32_t)(t1 - t0);
            sum_cyc += (double)(uint32_t)(c1 - c0);
            sum_det += (double)(td1 - td0);
            if (is_lk) {
                sum_iter += r.n_iter;
                sum_tracks += (double)r.n_total * (lkp.levels + 1);
            }
            n_total++;
            if (r.valid) {
                float ex = r.fx - tfx, ey = r.fy - tfy;
                sum_err2 += ex * ex + ey * ey;
                sum_used += r.n_used;
                n_valid++;
            }
        }
        vTaskDelay(1);  // let the idle task run (task watchdog); outside the timed part
    }

    double sum_us = 0;
    for (int i = 0; i < FRAMES; i++) sum_us += us[i];
    qsort(us, FRAMES, sizeof(uint32_t), cmp_u32);
    j->mean_ms = (float)(sum_us / FRAMES / 1000.0);
    j->p99_ms = us[FRAMES * 99 / 100] / 1000.0f;
    j->max_ms = us[FRAMES - 1] / 1000.0f;
    j->mcyc = (float)(sum_cyc / FRAMES / 1e6);
    j->detect_ms = (float)(sum_det / FRAMES / 1000.0);
    j->rms_px = n_valid ? sqrtf((float)(sum_err2 / n_valid)) : NAN;
    j->mean_used = n_valid ? (float)(sum_used / n_valid) : 0;
    j->mean_iter = sum_tracks > 0 ? (float)(sum_iter / sum_tracks) : 0;
    j->n_valid = n_valid;
    j->n_total = n_total;
    j->ok = true;

out:
    if (have_ws) lk_ws_free(&ws);
    if (prev.px) img_free(&prev);
    if (cur.px) img_free(&cur);
    free(us);
}

static void job_task(void *arg)
{
    job_t *j = arg;
    job_run(j);
    xSemaphoreGive(j->done);
    vTaskDelete(NULL);
}

// Runs the job on core 1; a split job's second half runs on core 0.
static void run_job(job_t *j)
{
    j->done = xSemaphoreCreateBinary();
    xTaskCreatePinnedToCore(job_task, "bench", TASK_STACK, j, 5, NULL, 1);
    xSemaphoreTake(j->done, portMAX_DELAY);
    vSemaphoreDelete(j->done);
}

static void print_header(void)
{
    printf("\n%-8s %-8s %-5s %-5s %8s %8s %8s %7s %9s %7s %8s %6s %6s\n", "alg", "res", "mem", "cores",
           "mean_ms", "p99_ms", "max_ms", "Mcyc", "detect_ms", "rms_px", "valid", "used", "iters");
}

static void print_row(const job_t *j, const char *mem, const char *cores)
{
    char res[16];
    snprintf(res, sizeof res, "%dx%d", j->res->w, j->res->h);
    if (!j->ok) {
        printf("%-8s %-8s %-5s %-5s  out of memory\n", ALG_NAME[j->alg], res, mem, cores);
        return;
    }
    char det[16] = "-";
    char it[16] = "-";
    if (j->alg >= ALG_LK) {
        snprintf(det, sizeof det, "%.3f", j->detect_ms);
        snprintf(it, sizeof it, "%.2f", j->mean_iter);
    }
    printf("%-8s %-8s %-5s %-5s %8.3f %8.3f %8.3f %7.3f %9s %7.3f %4d/%-3d %6.1f %6s\n",
           ALG_NAME[j->alg], res, mem, cores, j->mean_ms, j->p99_ms, j->max_ms, j->mcyc, det,
           j->rms_px, j->n_valid, j->n_total, j->mean_used, it);
}

void app_main(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    printf("\nESP32-P4 flow benchmark: chip rev v%d.%d, %d cores, CPU %d MHz, PSRAM %u KB free, SRAM %u KB free\n",
           chip.revision / 100, chip.revision % 100, chip.cores, CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ,
           (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024),
           (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024));
    printf("%d frames per run after %d warm-up; times are per frame, the 100 Hz budget is 10 ms.\n", FRAMES,
           WARMUP);
    printf("cores 2 = one frame split across both. SAD: 8x8 blocks, +-4 px search. LK: up to 60 features, 15 px window; time = cur pyramid + "
           "tracking, detect_ms separately.\n");

    int bad = sad_pie_selftest();
    printf("PIE SAD self-test: %s (%d mismatches in 200 blocks x 81 offsets)\n", bad ? "FAILED" : "ok", bad);

    pie_probe_print();
    bad = lk_pie_selftest();
    printf("PIE LK kernel self-test: %s (%d mismatches)\n", bad ? "FAILED" : "ok", bad);

    par_t *par = par_create(0);
    if (!par) {
        printf("worker task failed\n");
        return;
    }
    if (!synth_init(&s_scene, 12345)) {
        printf("scene allocation failed\n");
        return;
    }

    print_header();
    for (size_t r = 0; r < sizeof RES / sizeof RES[0]; r++) {
        for (int a = 0; a < ALG_N; a++) {
            if (!(ALG_MASK & (1u << a))) continue;
            for (size_t m = 0; m < sizeof MEM / sizeof MEM[0]; m++) {
                for (int split = 0; split < 2; split++) {
                    job_t j = {.alg = (alg_t)a, .res = &RES[r], .caps = MEM[m].caps, .par = split ? par : NULL};
                    run_job(&j);
                    print_row(&j, MEM[m].name, split ? "2" : "1");
                }
            }
        }
    }
    printf("\ndone\n");
}
