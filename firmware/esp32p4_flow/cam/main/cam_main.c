// OV9281 bring-up on the Waveshare ESP32-P4-ETH: stream 640x400 RAW8 mono over MIPI CSI (ISP
// bypassed), run SAD-PIE and LK-PIE on a 160x120 centre crop of every frame, and print once a
// second the frame rate, dropped frames, brightness, the flow and the time each step takes.
// One 160x100 thumbnail (the whole frame, 4x4 averaged) is printed as hex after 2 s, for
// tools/thumb_from_log.py.
#include <fcntl.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_video_device.h"
#include "esp_video_init.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "linux/videodev2.h"

#include "flow_link.h"
#include "flow_lk.h"
#include "flow_sad.h"
#include "net.h"
#include "par.h"

// Waveshare ESP32-P4-ETH: camera SCCB (I2C) on GPIO 8 (SCL) and 7 (SDA), as in its examples.
#define CAM_SCCB_PORT 0
#define CAM_SCCB_SCL 8
#define CAM_SCCB_SDA 7
#define CAM_SCCB_HZ 100000

#define N_BUFS 4
#define CROP_W 160
#define CROP_H 120
#define THUMB_DIV 4
#define THUMB_AT_US 4000000
#define PATTERN_FRAMES 100  // test pattern for the first second: checks the data path without light
#define AE_TARGET 100       // auto-exposure target for the crop mean
#define AE_EVERY 5          // frames between auto-exposure steps
#define AE_MAX_EXP 220      // exposure cap in lines (9.1 us each): 2 ms, against motion blur; gain does the rest
#define PATH_EVERY 10       // frames between "P" lines (10 Hz)

static const sad_params_t SAD_P = {8, 4, 16, 4};
static const lk_params_t LK_P = {60, 15, 2, 10, 0.03f, 8, LK_PIE};

typedef struct {
    int n;
    double sum;
} avg_t;

static void avg_add(avg_t *a, double v)
{
    a->n++;
    a->sum += v;
}

static double avg_get(avg_t *a)
{
    double v = a->n ? a->sum / a->n : NAN;
    a->n = 0;
    a->sum = 0;
    return v;
}

static const char *fourcc(uint32_t f, char out[5])
{
    for (int i = 0; i < 4; i++) out[i] = (char)((f >> (8 * i)) & 0xff);
    out[4] = 0;
    return out;
}

static void print_thumb(const uint8_t *px, int w, int h)
{
    const int tw = w / THUMB_DIV, th = h / THUMB_DIV;
    printf("THUMB %d %d\n", tw, th);
    for (int ty = 0; ty < th; ty++) {
        printf("T%03d ", ty);
        for (int tx = 0; tx < tw; tx++) {
            unsigned s = 0;
            for (int v = 0; v < THUMB_DIV; v++)
                for (int u = 0; u < THUMB_DIV; u++) s += px[(ty * THUMB_DIV + v) * w + tx * THUMB_DIV + u];
            printf("%02x", s / (THUMB_DIV * THUMB_DIV));
        }
        printf("\n");
    }
    printf("THUMB END\n");
}

// Sensor controls through V4L2 (esp_video maps them to the OV9281 driver).
static bool query_ctrl(int fd, uint32_t id, struct v4l2_query_ext_ctrl *q)
{
    memset(q, 0, sizeof(*q));
    q->id = id;
    return ioctl(fd, VIDIOC_QUERY_EXT_CTRL, q) == 0;
}

static bool set_ctrl(int fd, uint32_t id, int32_t value)
{
    struct v4l2_ext_control c = {.id = id, .value = value};
    struct v4l2_ext_controls cs = {.ctrl_class = V4L2_CTRL_ID2CLASS(id), .count = 1, .controls = &c};
    return ioctl(fd, VIDIOC_S_EXT_CTRLS, &cs) == 0;
}

static void fail(const char *what)
{
    printf("%s\n", what);
    vTaskDelete(NULL);
}

static void cam_task(void *arg)
{
    (void)arg;
    // Ethernet first: it comes up (DHCP) while the camera starts. Without it the camera still runs.
    if (!net_start()) printf("eth: not started, running without the UDP link\n");
    esp_video_init_csi_config_t csi = {
        .sccb_config =
            {
                .init_sccb = true,
                .i2c_config = {.port = CAM_SCCB_PORT, .scl_pin = CAM_SCCB_SCL, .sda_pin = CAM_SCCB_SDA},
                .freq = CAM_SCCB_HZ,
            },
        .reset_pin = -1,
        .pwdn_pin = -1,
    };
    esp_video_init_config_t vcfg = {.csi = &csi};
    esp_err_t err = esp_video_init(&vcfg);
    if (err != ESP_OK) {
        printf("esp_video_init failed: %s. Is the OV9281 connected and powered? (SCCB GPIO%d/%d)\n",
               esp_err_to_name(err), CAM_SCCB_SCL, CAM_SCCB_SDA);
        fail("stopped");
    }

    int fd = open(ESP_VIDEO_MIPI_CSI_DEVICE_NAME, O_RDONLY);
    if (fd < 0) fail("open " ESP_VIDEO_MIPI_CSI_DEVICE_NAME " failed (no sensor detected?)");
    struct v4l2_capability cap = {0};
    ioctl(fd, VIDIOC_QUERYCAP, &cap);
    printf("camera: driver %s, card %s, bus %s\n", cap.driver, cap.card, cap.bus_info);

    struct v4l2_format fmt = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE};
    ioctl(fd, VIDIOC_G_FMT, &fmt);
    char fc[5];
    printf("sensor format: %" PRIu32 "x%" PRIu32 " %s\n", fmt.fmt.pix.width, fmt.fmt.pix.height,
           fourcc(fmt.fmt.pix.pixelformat, fc));
    // RAW8 out: the ISP is bypassed and the mono bytes come through as they are.
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_SBGGR8;
    if (ioctl(fd, VIDIOC_S_FMT, &fmt) != 0) printf("S_FMT RAW8 failed, keeping the default\n");
    ioctl(fd, VIDIOC_G_FMT, &fmt);
    const int W = (int)fmt.fmt.pix.width, H = (int)fmt.fmt.pix.height;
    printf("capture format: %dx%d %s\n", W, H, fourcc(fmt.fmt.pix.pixelformat, fc));
    if (W < CROP_W || H < CROP_H) fail("frame smaller than the crop");

    struct v4l2_requestbuffers req = {.count = N_BUFS, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP};
    if (ioctl(fd, VIDIOC_REQBUFS, &req) != 0) fail("REQBUFS failed");
    uint8_t *bufs[N_BUFS];
    for (int i = 0; i < N_BUFS; i++) {
        struct v4l2_buffer b = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP, .index = i};
        if (ioctl(fd, VIDIOC_QUERYBUF, &b) != 0) fail("QUERYBUF failed");
        bufs[i] = mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
        if (!bufs[i] || ioctl(fd, VIDIOC_QBUF, &b) != 0) fail("buffer setup failed");
    }

    // Flow state: two crops in SRAM and the LK workspace.
    img_t crop[2];
    lk_ws_t ws;
    par_t *par = par_create(0);
    if (!img_alloc(&crop[0], CROP_W, CROP_H, MALLOC_CAP_INTERNAL) ||
        !img_alloc(&crop[1], CROP_W, CROP_H, MALLOC_CAP_INTERNAL) ||
        !lk_ws_init(&ws, CROP_W, CROP_H, LK_P.levels, MALLOC_CAP_INTERNAL) || !par)
        fail("flow allocation failed");
    const int cx0 = (W - CROP_W) / 2, cy0 = (H - CROP_H) / 2;

    struct v4l2_query_ext_ctrl qe, qg;
    const bool have_exp = query_ctrl(fd, V4L2_CID_EXPOSURE, &qe), have_gain = query_ctrl(fd, V4L2_CID_GAIN, &qg);
    if (have_exp) printf("exposure: %ld..%ld lines, default %ld\n", (long)qe.minimum, (long)qe.maximum, (long)qe.default_value);
    if (have_gain) printf("gain: %ld..%ld, default %ld\n", (long)qg.minimum, (long)qg.maximum, (long)qg.default_value);
    int32_t exposure = have_exp ? (int32_t)qe.default_value : 0, gain = have_gain ? (int32_t)qg.default_value : 0;
    const bool pattern = set_ctrl(fd, V4L2_CID_TEST_PATTERN, 1);
    printf("test pattern %s for the first %d frames\n", pattern ? "on" : "not available", PATTERN_FRAMES);

    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(fd, VIDIOC_STREAMON, &type) != 0) fail("STREAMON failed");
    printf("streaming; flow on a %dx%d centre crop, SAD-PIE and LK-PIE split across both cores\n", CROP_W, CROP_H);

    const int64_t t_start = esp_timer_get_time();
    int64_t t_report = t_start, t_prev_frame = 0;
    uint32_t last_seq = 0, frames = 0, dropped = 0, n = 0;
    bool thumb_done = false, have_prev = false;
    int cur = 0;
    // Path: frame-to-frame flow summed since streaming started, per method, and the frames each
    // method had no result for. Printed at 10 Hz as
    // "P <ms> <sad x> <sad y> <lk x> <lk y> <lk features> <sad missing> <lk missing>".
    double path_sx = 0, path_sy = 0, path_lx = 0, path_ly = 0;
    uint32_t miss_sad = 0, miss_lk = 0;
    int lk_n = 0;
    avg_t a_sad_ms = {0}, a_lk_ms = {0}, a_det_ms = {0}, a_sadx = {0}, a_sady = {0}, a_lkx = {0}, a_lky = {0},
          a_lk_used = {0}, a_dt_ms = {0}, a_det_n = {0};

    for (;;) {
        struct v4l2_buffer b = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP};
        if (ioctl(fd, VIDIOC_DQBUF, &b) != 0) {
            printf("DQBUF failed\n");
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        const int64_t t_frame = esp_timer_get_time();
        const uint8_t *px = bufs[b.index];
        const bool gap = n > 0 && b.sequence > last_seq + 1;
        if (gap) dropped += b.sequence - last_seq - 1;
        last_seq = b.sequence;
        n++;
        frames++;
        if (t_prev_frame) avg_add(&a_dt_ms, (t_frame - t_prev_frame) / 1000.0);
        const int64_t t_prev_dq = t_prev_frame ? t_prev_frame : t_frame;
        t_prev_frame = t_frame;

        // Centre crop into SRAM, then give the buffer back at once.
        img_t *c = &crop[cur];
        for (int y = 0; y < CROP_H; y++) memcpy(c->px + y * c->stride, px + (cy0 + y) * W + cx0, CROP_W);
        if (!thumb_done && t_frame - t_start > THUMB_AT_US) {
            print_thumb(px, W, H);
            thumb_done = true;
        }
        ioctl(fd, VIDIOC_QBUF, &b);

        unsigned s = 0, lo = 255, hi = 0, cnt = 0;
        for (int i = 0; i < CROP_W * CROP_H; i += 7, cnt++) {
            unsigned v = c->px[i];
            s += v;
            if (v < lo) lo = v;
            if (v > hi) hi = v;
        }
        const unsigned mean = s / cnt;

        if (pattern && n == PATTERN_FRAMES) {
            printf("test pattern: crop mean %u min %u max %u; pattern off, auto-exposure on\n", mean, lo, hi);
            set_ctrl(fd, V4L2_CID_TEST_PATTERN, 0);
        }
        // Auto-exposure: scale the exposure towards the target, then gain once the exposure is at its limit.
        if (n > PATTERN_FRAMES && n % AE_EVERY == 0 && have_exp) {
            const float k = (float)AE_TARGET / (float)(mean > 17 ? mean - 16 : 1) * 0.85f + 0.15f;  // above black level
            int32_t e = (int32_t)lrintf((float)exposure * (k > 4 ? 4 : (k < 0.25f ? 0.25f : k)));
            const int32_t emax = qe.maximum < AE_MAX_EXP ? (int32_t)qe.maximum : AE_MAX_EXP;
            e = e < qe.minimum ? (int32_t)qe.minimum : (e > emax ? emax : e);
            if (e != exposure && set_ctrl(fd, V4L2_CID_EXPOSURE, e)) exposure = e;
            if (have_gain && mean < AE_TARGET * 7 / 10 && exposure >= (qe.maximum < AE_MAX_EXP ? qe.maximum : AE_MAX_EXP) && gain < qg.maximum &&
                set_ctrl(fd, V4L2_CID_GAIN, gain + 1))
                gain++;
            if (have_gain && mean > AE_TARGET * 13 / 10 && gain > qg.minimum && set_ctrl(fd, V4L2_CID_GAIN, gain - 1)) gain--;
        }

        if (have_prev) {
            const img_t *pv = &crop[cur ^ 1];
            flow_result_t rs = {0}, rl = {0};
            int64_t t0 = esp_timer_get_time();
            flow_sad(pv, c, &SAD_P, SAD_PIE, par, &rs);
            int64_t t1 = esp_timer_get_time();
            lk_build_pyr(&ws, pv, false);
            avg_add(&a_det_n, lk_detect(&ws, &LK_P, par));
            int64_t t2 = esp_timer_get_time();
            lk_build_pyr(&ws, c, true);
            lk_track(&ws, &LK_P, par, &rl);
            int64_t t3 = esp_timer_get_time();
            avg_add(&a_sad_ms, (t1 - t0) / 1000.0);
            avg_add(&a_det_ms, (t2 - t1) / 1000.0);
            avg_add(&a_lk_ms, (t3 - t2) / 1000.0);
            if (rs.valid) {
                path_sx += rs.fx;
                path_sy += rs.fy;
            } else {
                miss_sad++;
            }
            if (rl.valid) {
                path_lx += rl.fx;
                path_ly += rl.fy;
                lk_n = rl.n_used;
            } else {
                miss_lk++;
                lk_n = 0;
            }
            if (n % PATH_EVERY == 0)
                printf("P %lld %.2f %.2f %.2f %.2f %d %" PRIu32 " %" PRIu32 "\n", (long long)((t_frame - t_start) / 1000),
                       path_sx, path_sy, path_lx, path_ly, lk_n, miss_sad, miss_lk);
            if (rs.valid) {
                avg_add(&a_sadx, rs.fx);
                avg_add(&a_sady, rs.fy);
            }
            // One FLOW_MSG_FLOW per frame pair, as the Pi flow program sends it to the Pico: LK's
            // median in normalised image units, timed by this unit's clock (esp_timer, the clock of
            // the TIME_RESP replies) at the newer frame's dequeue.
            {
                const float f = (float)CONFIG_CAM_FOCAL_PX;
                flow_msg_flow_t m = {
                    .frame_seq = n,
                    .pi_time_us = (uint32_t)t_frame,
                    .pi_dt_us = (uint32_t)(t_frame - t_prev_dq),
                    .disp_x_rad = rl.valid ? rl.fx / f : 0.0f,
                    .disp_y_rad = rl.valid ? rl.fy / f : 0.0f,
                    .stddev_rad = rl.valid ? rl.sd / f : 0.0f,
                    .n_tracked = (uint16_t)(rl.valid ? rl.n_used : 0),
                    .exposure_100us = (uint8_t)((exposure * 91 + 500) / 1000 > 255 ? 255 : (exposure * 91 + 500) / 1000),
                    .flags = (uint8_t)((rl.valid ? FLOW_F_VALID : 0) | (gap ? FLOW_F_DROPPED : 0)),
                };
                uint8_t fr[FLOW_LINK_FLOW_FRAME_LEN];
                net_send_flow(fr, flow_link_encode_flow(&m, fr, sizeof fr));
            }
            if (rl.valid) {
                avg_add(&a_lkx, rl.fx);
                avg_add(&a_lky, rl.fy);
                avg_add(&a_lk_used, rl.n_used);
            }
        }
        have_prev = true;
        cur ^= 1;

        if (t_frame - t_report >= 1000000) {
            const double secs = (t_frame - t_report) / 1e6;
            printf("fps %.1f (dt %.2f ms) dropped %" PRIu32 " | exp %ld gain %ld | crop mean %u min %u max %u | "
                   "SAD %+.2f %+.2f px %.2f ms | LK %+.2f %+.2f px detected %.0f used %.0f track %.2f ms detect %.2f ms\n",
                   frames / secs, avg_get(&a_dt_ms), dropped, (long)exposure, (long)gain, mean, lo, hi, avg_get(&a_sadx), avg_get(&a_sady),
                   avg_get(&a_sad_ms), avg_get(&a_lkx), avg_get(&a_lky), avg_get(&a_det_n), avg_get(&a_lk_used), avg_get(&a_lk_ms),
                   avg_get(&a_det_ms));
            net_stats_t ns;
            net_get_stats(&ns);
            printf("eth %s: flow frames sent %" PRIu32 " (errors %" PRIu32 "), time requests %" PRIu32
                   " answered %" PRIu32 "\n",
                   net_up() ? "up" : "down", ns.sent, ns.send_err, ns.time_req, ns.time_resp);
            frames = 0;
            dropped = 0;
            t_report = t_frame;
        }
    }
}

void app_main(void)
{
    // The capture loop and the flow run on core 1; the par worker on core 0 takes half of each step.
    xTaskCreatePinnedToCore(cam_task, "cam", 32768, NULL, 5, NULL, 1);
}
