// OV9281 capture through libcamera (Raspberry Pi OS's own ov9281 driver).
//
// The sensor runs its 640x400 mode (full field of view, up to 309 fps RAW8)
// and the ISP scales it to the processing size; the Y plane of the YUV420
// output is the grey frame. Built only when libcamera is found.
//
// Timing: libcamera turns frame duration and exposure into sensor lines with
// the driver's line time ((width + hblank) / pixel_rate). In the RAW8 mode
// the ov9282 driver reports a pixel rate of 200 MHz, but the sensor runs at
// about 192 MHz (1.2 times its 10-bit rate, not 1.25), so every frame and
// exposure came out 4.2 % long (measured on a Pi 5, 2026-11-27; the same
// error as on the ROCK 4SE, see v4l2_camera.hpp). The frame period is
// measured over the first 100 frames from the sensor timestamps, and if it is
// off by more than 0.2 % the frame duration and exposure are sent once more,
// divided by the ratio, and the reported exposure multiplied by it. Not in
// trigger mode, where the Pico sets the rate. No frame shorter than
// kMinFrameUs is asked for (camera.cpp): below about 30 lines of vertical
// blanking a Pi 5 delivers no frames at all, so the top rate is about 290 fps.
//
// Not yet checked on the camera: trigger mode (frames only arrive when the
// Pico pulses TRIG; libcamera's own timeout must be raised, see README).
#pragma once

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "frame_source.hpp"

namespace libcamera {
class Camera;
class CameraConfiguration;
class CameraManager;
class FrameBuffer;
class FrameBufferAllocator;
class Request;
class Stream;
}  // namespace libcamera

namespace flow {

// sensor_ns is libcamera's SensorTimestamp on the Pi's monotonic clock. Its
// documentation calls it the start of exposure, but on a Raspberry Pi it is
// the time the kernel took in the CSI receiver's frame-start interrupt
// (cfe_sof_isr_handler() in rp1_cfe/cfe.c, passed on unchanged by pisp.cpp):
// the start of the readout, which on a global shutter is the exposure's end.
class Camera : public FrameSource {
public:
    Camera();
    ~Camera() override;
    Camera(const Camera&) = delete;
    Camera& operator=(const Camera&) = delete;

    // Throws std::runtime_error on failure.
    void open(const CameraParams& p);
    void start() override;
    void stop() override;
    bool read(Frame& f, int timeout_ms) override;
    void set_exposure(int exposure_us, float gain) override;
    uint64_t n_dropped() const override { return n_dropped_; }

private:
    void on_complete(libcamera::Request* req);
    void requeue(libcamera::Request* req);
    void check_timing(int64_t sensor_ns);

    CameraParams                                      p_;
    std::unique_ptr<libcamera::CameraManager>         cm_;
    std::shared_ptr<libcamera::Camera>                cam_;
    std::unique_ptr<libcamera::CameraConfiguration>   cfg_;
    std::unique_ptr<libcamera::FrameBufferAllocator>  alloc_;
    libcamera::Stream*                                stream_ = nullptr;
    unsigned                                          stride_ = 0;
    std::vector<std::unique_ptr<libcamera::Request>>  requests_;
    std::map<const libcamera::FrameBuffer*, std::pair<void*, size_t>> maps_;

    std::mutex                       mu_;
    std::condition_variable          cv_;
    std::deque<libcamera::Request*>  done_;
    bool                             running_ = false;
    uint64_t                         n_dropped_ = 0;

    // Timing correction (above), all under mu_.
    bool                             timing_checked_ = false;
    bool                             ctrl_pending_ = false;  // timing or exposure to send with the next request
    double                           timing_scale_ = 1.0;  // real / driver's line time
    int64_t                          t_last_ns_ = 0;
    std::vector<int64_t>             dts_;
};

}  // namespace flow
