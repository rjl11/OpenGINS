#include "camera.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>

#include <sys/mman.h>

#include <libcamera/libcamera.h>

namespace flow {

using namespace libcamera;

namespace {
constexpr int kTimingFrames = 100;  // frame intervals measured before the one timing correction
// Shortest frame duration asked of libcamera, in the driver's time (its line
// time). On a Pi 5 the 640x400 RAW8 mode delivers no frames at all with less
// than about 30 lines of vertical blanking (3300 us gives 31 and works, 3289
// gives 29 and stalls; measured 2026-11-27), though the driver allows 22. In
// real time that is 3437 us, about 290 fps.
constexpr int64_t kMinFrameUs = 3300;

// The frame duration to ask for: the wanted one less the measured scale,
// kept at or above kMinFrameUs.
int64_t frame_request_us(double fps, double scale)
{
    return std::max<int64_t>(std::lround(1e6 / fps / scale), kMinFrameUs);
}
}

Camera::Camera() = default;

Camera::~Camera()
{
    stop();
    for (auto& m : maps_) munmap(m.second.first, m.second.second);
    requests_.clear();
    alloc_.reset();
    if (cam_) cam_->release();
    cam_.reset();
    if (cm_) cm_->stop();
}

void Camera::open(const CameraParams& p)
{
    p_ = p;
    cm_ = std::make_unique<CameraManager>();
    if (cm_->start() != 0) throw std::runtime_error("libcamera: camera manager didn't start");
    auto cams = cm_->cameras();
    if (p.index < 0 || static_cast<size_t>(p.index) >= cams.size()) {
        throw std::runtime_error("libcamera: camera " + std::to_string(p.index) + " not found (" +
                                 std::to_string(cams.size()) + " present)");
    }
    cam_ = cams[static_cast<size_t>(p.index)];
    if (cam_->acquire() != 0) throw std::runtime_error("libcamera: can't acquire " + cam_->id());

    // Main stream: YUV420 at the processing size. Raw stream sized 640x400 and
    // the sensor configuration 640x400 8-bit, so the pipeline picks the
    // sensor's 640x400 RAW8 mode (full view, 309.79 fps); the raw buffers are
    // never queued. Without the bit depth a Pi 5 picks the 10-bit mode, which
    // stops at 247.83 fps (no frames at all above it); the raw stream's pixel
    // format doesn't choose the mode there (R8 is turned into R16).
    cfg_ = cam_->generateConfiguration({StreamRole::VideoRecording, StreamRole::Raw});
    if (!cfg_ || cfg_->size() < 1) throw std::runtime_error("libcamera: no configuration");
    StreamConfiguration& sc = cfg_->at(0);
    sc.pixelFormat = formats::YUV420;
    sc.size = Size(static_cast<unsigned>(p.width), static_cast<unsigned>(p.height));
    sc.bufferCount = 6;
    if (cfg_->size() > 1) cfg_->at(1).size = Size(640, 400);
    SensorConfiguration sensor;
    sensor.bitDepth = 8;
    sensor.outputSize = Size(640, 400);
    cfg_->sensorConfig = sensor;
    if (cfg_->validate() == CameraConfiguration::Invalid) throw std::runtime_error("libcamera: invalid configuration");
    if (sc.size.width != static_cast<unsigned>(p.width) || sc.size.height != static_cast<unsigned>(p.height) ||
        sc.pixelFormat != formats::YUV420) {
        throw std::runtime_error("libcamera: adjusted the stream to " + sc.toString());
    }
    if (cam_->configure(cfg_.get()) != 0) throw std::runtime_error("libcamera: configure failed");
    stream_ = sc.stream();
    stride_ = sc.stride;

    alloc_ = std::make_unique<FrameBufferAllocator>(cam_);
    if (alloc_->allocate(stream_) < 0) throw std::runtime_error("libcamera: buffer allocation failed");
    for (const std::unique_ptr<FrameBuffer>& buf : alloc_->buffers(stream_)) {
        const FrameBuffer::Plane& y = buf->planes()[0];
        void* mem = mmap(nullptr, y.length, PROT_READ, MAP_SHARED, y.fd.get(), y.offset);
        if (mem == MAP_FAILED) throw std::runtime_error("libcamera: mmap failed");
        maps_[buf.get()] = {mem, y.length};
        std::unique_ptr<Request> req = cam_->createRequest();
        if (!req || req->addBuffer(stream_, buf.get()) != 0) throw std::runtime_error("libcamera: request setup failed");
        requests_.push_back(std::move(req));
    }
    cam_->requestCompleted.connect(this, &Camera::on_complete);
}

void Camera::start()
{
    ControlList ctrls(controls::controls);
    // With the scale of an earlier run, if the camera is started again.
    const int64_t frame_us = frame_request_us(p_.fps, timing_scale_);
    const int64_t limits[2] = {frame_us, frame_us};
    // The control's own value type: libcamera::Span up to 0.4, std::span in
    // Raspberry Pi OS's 0.8.
    using DurationLimits = decltype(controls::FrameDurationLimits)::type;
    ctrls.set(controls::FrameDurationLimits, DurationLimits(limits));
    ctrls.set(controls::AeEnable, false);
    ctrls.set(controls::ExposureTime, static_cast<int32_t>(std::lround(p_.exposure_us / timing_scale_)));
    ctrls.set(controls::AnalogueGain, p_.gain);
    if (cam_->start(&ctrls) != 0) throw std::runtime_error("libcamera: start failed");
    {
        std::lock_guard<std::mutex> lk(mu_);
        running_ = true;
    }
    for (auto& r : requests_) cam_->queueRequest(r.get());
}

void Camera::stop()
{
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!running_) return;
        running_ = false;
        done_.clear();
    }
    cam_->stop();
}

// libcamera's thread. Keeps at most max_queued frames; older ones go back to
// the camera (counted as dropped, and seen by IntervalWatch as a long gap).
void Camera::on_complete(Request* req)
{
    if (req->status() == Request::RequestCancelled) return;
    Request* drop = nullptr;
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!running_) return;
        if (!timing_checked_) check_timing(req->metadata().get(controls::SensorTimestamp).value_or(0));
        done_.push_back(req);
        if (static_cast<int>(done_.size()) > p_.max_queued) {
            drop = done_.front();
            done_.pop_front();
            n_dropped_++;
        }
    }
    cv_.notify_one();
    if (drop) requeue(drop);
}

// One correction of the frame duration and exposure from the measured frame
// period (see the header), called under mu_ for every completed frame until
// done. The median interval ignores frames libcamera itself lost.
void Camera::check_timing(int64_t sensor_ns)
{
    if (p_.triggered || sensor_ns == 0) {
        timing_checked_ = true;  // the Pico sets the rate: nothing to compare with
        return;
    }
    if (t_last_ns_ != 0) dts_.push_back(sensor_ns - t_last_ns_);
    t_last_ns_ = sensor_ns;
    if (static_cast<int>(dts_.size()) < kTimingFrames) return;
    timing_checked_ = true;
    std::nth_element(dts_.begin(), dts_.begin() + kTimingFrames / 2, dts_.end());
    const double period = static_cast<double>(dts_[kTimingFrames / 2]) * 1e-9;
    dts_.clear();
    // Against what start() asked for, which kMinFrameUs may have raised.
    const double asked = static_cast<double>(frame_request_us(p_.fps, 1.0)) * 1e-6;
    if (std::fabs(period / asked - 1.0) > 0.002) {
        timing_scale_ = period / asked;
        ctrl_pending_ = true;
        std::fprintf(stderr, "libcamera: frame period %.3f ms for %.3f ms asked, timing scaled by %.4f\n",
                     period * 1e3, asked * 1e3, timing_scale_);
    }
    const double reached = 1e6 / (static_cast<double>(frame_request_us(p_.fps, timing_scale_)) * timing_scale_);
    if (reached < p_.fps * 0.999)
        std::fprintf(stderr, "libcamera: %.1f fps is above the sensor mode's limit, running at %.1f\n", p_.fps,
                     reached);
}

void Camera::requeue(Request* req)
{
    req->reuse(Request::ReuseBuffers);
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (ctrl_pending_) {
            // Ask for durations shorter by the scale, so the sensor's real
            // ones come out as wanted; libcamera keeps them for later frames.
            ctrl_pending_ = false;
            const int64_t frame_us = frame_request_us(p_.fps, timing_scale_);
            const int64_t limits[2] = {frame_us, frame_us};
            using DurationLimits = decltype(controls::FrameDurationLimits)::type;
            req->controls().set(controls::FrameDurationLimits, DurationLimits(limits));
            req->controls().set(controls::ExposureTime,
                                static_cast<int32_t>(std::lround(p_.exposure_us / timing_scale_)));
            req->controls().set(controls::AnalogueGain, p_.gain);
        }
    }
    cam_->queueRequest(req);
}

void Camera::set_exposure(int exposure_us, float gain)
{
    std::lock_guard<std::mutex> lk(mu_);
    p_.exposure_us = exposure_us;
    p_.gain = gain;
    ctrl_pending_ = true;
}

bool Camera::read(Frame& f, int timeout_ms)
{
    Request* req = nullptr;
    double   scale = 1.0;
    {
        std::unique_lock<std::mutex> lk(mu_);
        if (!cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms), [this] { return !done_.empty(); })) return false;
        req = done_.front();
        done_.pop_front();
        scale = timing_scale_;
    }
    const FrameBuffer* buf = req->buffers().at(stream_);
    const uint8_t*     y = static_cast<const uint8_t*>(maps_.at(buf).first);
    // A new Mat every frame: the flow estimator still holds the previous one.
    f.grey = cv::Mat(p_.height, p_.width, CV_8UC1);
    for (int r = 0; r < p_.height; r++) std::memcpy(f.grey.ptr(r), y + static_cast<size_t>(r) * stride_, static_cast<size_t>(p_.width));
    const ControlList& md = req->metadata();
    f.sensor_ns = md.get(controls::SensorTimestamp).value_or(0);
    // libcamera reports the exposure with the driver's line time; the real
    // one is longer by the measured scale.
    f.exposure_us = static_cast<int>(std::lround(md.get(controls::ExposureTime).value_or(0) * scale));
    f.gain = md.get(controls::AnalogueGain).value_or(0.0f);
    f.mid_ns = mid_exposure_ns(f.sensor_ns, f.exposure_us * 1e-6);
    requeue(req);
    return true;
}

}  // namespace flow
