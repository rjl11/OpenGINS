// What every camera capture hands the flow: a grey frame with its time.
#pragma once

#include <cstdint>
#include <string>

#include <opencv2/core.hpp>

namespace flow {

struct Frame {
    cv::Mat grey;           // 8-bit, one channel, at the processing size, owned
    int64_t sensor_ns = 0;  // capture time on the Pi's clock (see each source for which instant)
    // The middle of the exposure on the same clock, the same instant whatever
    // the source: what the Pico is told, and what other sensors' samples are
    // matched to. See mid_exposure_ns().
    int64_t mid_ns = 0;
    int     exposure_us = 0;
    float   gain = 0;
    cv::Mat full;           // sensor-size image, only after request_full(); else empty
};

// The OV9281 has a global shutter: every row is exposed at the same time and
// read out afterwards, so the exposure ends where the readout starts (the
// few lines between them are left out).
inline int64_t mid_exposure_ns(int64_t readout_start_ns, double exposure_s)
{
    return readout_start_ns - static_cast<int64_t>(0.5e9 * exposure_s);
}

struct CameraParams {
    int    index = 0;                  // libcamera: camera number
    int    width = 320, height = 200;  // processing size
    double fps = 100.0;                // free-running rate
    int    exposure_us = 1000;
    float  gain = 4.0f;
    bool   triggered = false;          // external trigger: the rate is the Pico's, fps is ignored
    int    max_queued = 4;             // libcamera: frames waiting for the flow; older ones are dropped
    std::string video;                 // V4L2: capture node ("" = find rkisp1_mainpath)
    std::string subdev;                // V4L2: sensor subdevice ("" = find the ov9281)
};

class FrameSource {
public:
    virtual ~FrameSource() = default;
    virtual void start() = 0;
    virtual void stop() = 0;
    // Waits up to timeout_ms for the next frame. False on timeout.
    virtual bool read(Frame& f, int timeout_ms) = 0;
    // New exposure time and gain while running; takes a few frames, and
    // Frame::exposure_us and gain follow.
    virtual void set_exposure(int exposure_us, float gain) = 0;
    // Frames the sensor delivered that never reached read().
    virtual uint64_t n_dropped() const = 0;
    // Asks for the sensor-size image in Frame::full of the next frame read
    // (for the preview page). False if this source has none (the frame is
    // only at the processing size).
    virtual bool request_full() { return false; }
};

}  // namespace flow
