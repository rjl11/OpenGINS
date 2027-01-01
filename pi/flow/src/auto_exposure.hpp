// Exposure control for the flow camera: keeps the mean grey level of the
// frames near a target, from full sun to dusk. libcamera's own (AeEnable)
// stays off: it knows nothing of the motion blur limit, and the V4L2 path has
// none at all.
//
// Exposure time is used first, up to max_us (motion blur: at 3 m/s and 1 m
// height, 2 ms is about 1.4 px at 320x200), then gain, which adds noise. A
// change waits until the one before shows in the frames. Changes are rare
// (a dead band) because each one makes one frame pair with unequal
// brightness, which FlowEstimator scales out. The constants are estimates,
// not yet tuned outdoors. No OpenCV or OS calls.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace flow {

struct AutoExposureParams {
    int     min_us = 30;       // about 4 sensor lines: shorter steps too coarsely
    int     max_us = 2000;
    float   max_gain = 15.9f;  // the OV9281's limit
    double  target = 100;      // mean grey level
    double  dead_band = 1.25;  // no change while within this factor of it
    double  white_max = 5;     // % of pixels at white: above it always darker
    double  white_ok = 2;      // above it never brighter
    int64_t settle_ns = 200'000'000;
    int     settle_frames = 12;  // requests queued in libcamera plus the sensor's delay
};

class AutoExposure {
public:
    // Grey level counted as white: below 255 because the ISP's luma may stop
    // at 235 (limited range).
    static constexpr int kWhite = 230;

    explicit AutoExposure(const AutoExposureParams& p = AutoExposureParams()) : p_(p) {}

    // Call for every frame. True when it is time to measure one and call
    // update(), so the other frames cost nothing.
    bool due(int64_t t_ns)
    {
        frames_++;
        return !have_ || (t_ns - t_last_ns_ >= p_.settle_ns && frames_ >= p_.settle_frames);
    }

    // mean, pct_white: of a frame taken with exposure_us and gain. True when
    // new values are to be set.
    bool update(int64_t t_ns, double mean, double pct_white, int exposure_us, float gain, int* new_us,
                float* new_gain)
    {
        have_ = true;
        t_last_ns_ = t_ns;
        frames_ = 0;
        double k = std::clamp(p_.target / std::max(mean, 1.0), 0.5, 2.0);
        if (pct_white > p_.white_max) k = std::min(k, 0.7);
        else if (pct_white > p_.white_ok) k = std::min(k, 1.0);
        if (k < p_.dead_band && k > 1.0 / p_.dead_band) return false;
        const double now = static_cast<double>(std::max(exposure_us, 1)) * std::max(static_cast<double>(gain), 1.0);
        const double want = std::clamp(now * k, static_cast<double>(p_.min_us),
                                       static_cast<double>(p_.max_us) * static_cast<double>(p_.max_gain));
        if (std::fabs(want / now - 1.0) < 0.02) return false;  // at a limit
        const double e = std::min(want, static_cast<double>(p_.max_us));
        *new_us = static_cast<int>(std::lround(e));
        *new_gain = static_cast<float>(std::clamp(want / e, 1.0, static_cast<double>(p_.max_gain)));
        return true;
    }

private:
    AutoExposureParams p_;
    bool               have_ = false;
    int64_t            t_last_ns_ = 0;
    int                frames_ = 0;
};

}  // namespace flow
