#include "mscal/sources/live_opencv/opencv_live_camera_source.hpp"

#include <algorithm>
#include <cctype>
#include <condition_variable>
#include <cstdlib>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/videoio.hpp>

namespace mscal::sources::live_opencv {
namespace {

bool parse_device_index(const std::string& device, int* out_index) {
  if (device.empty()) return false;
  if (!std::all_of(device.begin(), device.end(), [](unsigned char c) {
        return std::isdigit(c) != 0;
      })) {
    return false;
  }
  *out_index = std::atoi(device.c_str());
  return true;
}

}  // namespace

struct OpenCvLiveCameraSource::Impl {
  Impl()
      : queue{std::make_unique<lc::BoundedDeliveryQueue<lc::LiveCameraFrame>>(
            lc::LiveCameraSourceConfig{}.recording_queue_capacity)},
        preview{std::make_unique<lc::LatestValueSlot<lc::LiveCameraFrame>>()},
        advisory{
            std::make_unique<lc::LatestValueSlot<lc::LiveCameraFrame>>()} {}

  lc::LiveCameraSourceConfig config{};
  bool                       configured{false};

  mutable std::mutex              mutex;
  mutable std::condition_variable cv;
  lc::LiveSourceState     state{lc::LiveSourceState::Unconfigured};
  std::string             last_error;
  bool                    stop_requested{false};
  bool                    production_done{false};

  std::uint64_t received{0};
  std::uint64_t rejected_invalid{0};

  lc::LiveTimestampSelector selector{};
  std::thread               thread;

  cv::VideoCapture cap;

  std::unique_ptr<lc::BoundedDeliveryQueue<lc::LiveCameraFrame>> queue;
  std::unique_ptr<lc::LatestValueSlot<lc::LiveCameraFrame>>      preview;
  std::unique_ptr<lc::LatestValueSlot<lc::LiveCameraFrame>>      advisory;

  void join_thread() {
    if (thread.joinable()) thread.join();
  }
};

OpenCvLiveCameraSource::OpenCvLiveCameraSource()
    : impl_{std::make_unique<Impl>()} {}

OpenCvLiveCameraSource::~OpenCvLiveCameraSource() {
  // Deterministic cleanup: never leak the acquisition thread or the device
  // handle, regardless of the state the source was in.
  auto& im = *impl_;
  {
    std::lock_guard<std::mutex> lock(im.mutex);
    im.stop_requested = true;
  }
  im.cv.notify_all();
  im.join_thread();
  if (im.cap.isOpened()) im.cap.release();
}

::mscal::Status OpenCvLiveCameraSource::configure(
    const lc::LiveCameraSourceConfig& config) {
  auto& im = *impl_;
  {
    std::lock_guard<std::mutex> lock(im.mutex);
    using S = lc::LiveSourceState;
    if (im.state != S::Unconfigured && im.state != S::Configured &&
        im.state != S::Stopped) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::InvalidArgument,
          std::string{
              "opencv_live_camera: configure() is illegal in state: "} +
              std::string{lc::live_source_state_name(im.state)});
    }
    if (config.sensor_id.empty()) {
      return ::mscal::Status::fail(::mscal::ErrorCode::InvalidArgument,
                                   "opencv_live_camera: sensor_id is required");
    }
    if (config.device.empty()) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::InvalidArgument,
          "opencv_live_camera: device is required (a decimal camera index, "
          "e.g. \"0\", or a video file/image-sequence path)");
    }
  }
  // Legal states never hold a RUNNING thread; join a finished handle only.
  im.join_thread();
  if (im.cap.isOpened()) im.cap.release();

  std::lock_guard<std::mutex> lock(im.mutex);
  im.config     = config;
  im.configured = true;
  im.queue = std::make_unique<lc::BoundedDeliveryQueue<lc::LiveCameraFrame>>(
      config.recording_queue_capacity);
  im.preview  = std::make_unique<lc::LatestValueSlot<lc::LiveCameraFrame>>();
  im.advisory = std::make_unique<lc::LatestValueSlot<lc::LiveCameraFrame>>();
  im.selector = lc::LiveTimestampSelector{lc::LiveTimestampSelectorOptions{
      config.frame_rate_hz > 0.0
          ? static_cast<std::int64_t>(1.0e9 / config.frame_rate_hz)
          : std::int64_t{1}}};
  im.stop_requested  = false;
  im.production_done = false;
  im.received         = 0;
  im.rejected_invalid = 0;
  im.last_error.clear();
  im.state = lc::LiveSourceState::Configured;
  return {};
}

::mscal::Status OpenCvLiveCameraSource::open() {
  auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  using S = lc::LiveSourceState;
  if (im.state != S::Configured) {
    return ::mscal::Status::fail(
        ::mscal::ErrorCode::InvalidArgument,
        std::string{"opencv_live_camera: open() is illegal in state: "} +
            std::string{lc::live_source_state_name(im.state)});
  }
  im.state = S::Opening;

  int        index    = 0;
  const bool is_index = parse_device_index(im.config.device, &index);
  bool       ok        = false;
  try {
    ok = is_index ? im.cap.open(index, cv::CAP_ANY)
                  : im.cap.open(im.config.device, cv::CAP_ANY);
  } catch (const cv::Exception&) {
    ok = false;
  }

  if (!ok || !im.cap.isOpened()) {
    im.state      = S::Error;
    im.last_error = "opencv_live_camera: failed to open source: " +
                    im.config.device;
    return ::mscal::Status::fail(::mscal::ErrorCode::BackendUnavailable,
                                 im.last_error);
  }

  // Best-effort resolution negotiation; not all backends honor these.
  if (im.config.width > 0) {
    im.cap.set(cv::CAP_PROP_FRAME_WIDTH,
               static_cast<double>(im.config.width));
  }
  if (im.config.height > 0) {
    im.cap.set(cv::CAP_PROP_FRAME_HEIGHT,
               static_cast<double>(im.config.height));
  }

  im.state = S::Ready;
  return {};
}

::mscal::Status OpenCvLiveCameraSource::start() {
  auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  using S = lc::LiveSourceState;
  if (im.state != S::Ready) {
    return ::mscal::Status::fail(
        ::mscal::ErrorCode::InvalidArgument,
        std::string{"opencv_live_camera: start() is illegal in state: "} +
            std::string{lc::live_source_state_name(im.state)});
  }
  im.state           = S::Capturing;
  im.stop_requested  = false;
  im.production_done = false;
  im.thread          = std::thread([this] { acquisition_loop(); });
  return {};
}

::mscal::Status OpenCvLiveCameraSource::stop() {
  auto& im = *impl_;
  {
    std::lock_guard<std::mutex> lock(im.mutex);
    using S = lc::LiveSourceState;
    if (im.state == S::Capturing) {
      im.state = S::Stopping;
    }
    if (im.state == S::Stopping || im.state == S::Error ||
        im.thread.joinable()) {
      im.stop_requested = true;
    }
  }
  im.cv.notify_all();
  im.join_thread();
  {
    std::lock_guard<std::mutex> lock(im.mutex);
    if (im.state == lc::LiveSourceState::Stopping) {
      im.state = lc::LiveSourceState::Stopped;
    }
  }
  return {};
}

::mscal::Status OpenCvLiveCameraSource::close() {
  stop();  // idempotent; joins the thread
  auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  using S = lc::LiveSourceState;
  if (im.state == S::Opening || im.state == S::Ready) {
    im.state = S::Stopped;
  }
  if (im.cap.isOpened()) im.cap.release();
  if (im.queue) im.queue->close();
  return {};
}

::mscal::Status OpenCvLiveCameraSource::reset() {
  auto& im = *impl_;
  {
    std::lock_guard<std::mutex> lock(im.mutex);
    using S = lc::LiveSourceState;
    if (im.state != S::Error && im.state != S::Stopped) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::InvalidArgument,
          std::string{"opencv_live_camera: reset() is illegal in state: "} +
              std::string{lc::live_source_state_name(im.state)});
    }
    if (!im.configured) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::InvalidArgument,
          "opencv_live_camera: reset() requires a retained configuration");
    }
  }
  im.join_thread();
  if (im.cap.isOpened()) im.cap.release();

  std::lock_guard<std::mutex> lock(im.mutex);
  im.queue = std::make_unique<lc::BoundedDeliveryQueue<lc::LiveCameraFrame>>(
      im.config.recording_queue_capacity);
  im.preview  = std::make_unique<lc::LatestValueSlot<lc::LiveCameraFrame>>();
  im.advisory = std::make_unique<lc::LatestValueSlot<lc::LiveCameraFrame>>();
  im.selector = lc::LiveTimestampSelector{lc::LiveTimestampSelectorOptions{
      im.config.frame_rate_hz > 0.0
          ? static_cast<std::int64_t>(1.0e9 / im.config.frame_rate_hz)
          : std::int64_t{1}}};
  im.stop_requested   = false;
  im.production_done  = false;
  im.received          = 0;
  im.rejected_invalid  = 0;
  im.last_error.clear();
  im.state = lc::LiveSourceState::Configured;
  return {};
}

lc::LiveSourceState OpenCvLiveCameraSource::state() const {
  const auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  return im.state;
}

lc::LiveCameraCapabilities OpenCvLiveCameraSource::capabilities() const {
  // Honest, static capability report: no device timestamps, no PTP/sync, no
  // discovery, no exposure/gain/rate control, no reconnect, no per-frame
  // metadata -- this is a generic smoke-test backend, not Basler/PTP.
  return lc::LiveCameraCapabilities{};
}

lc::LiveSourceInfo OpenCvLiveCameraSource::info() const {
  const auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  lc::LiveSourceInfo out;
  out.backend_name        = "opencv_live_camera";
  out.source_id            = im.config.sensor_id;
  out.device_description   = im.config.device;
  out.device_clock_domain  = lc::LiveClockDomain::None;
  return out;
}

lc::LiveSourceStats OpenCvLiveCameraSource::stats() const {
  const auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  lc::LiveSourceStats out;
  out.received_from_backend       = im.received;
  out.recording_rejected_invalid  = im.rejected_invalid;
  out.timestamp_repeated          = im.selector.repeated_count();
  out.timestamp_regressed         = im.selector.regressed_count();
  out.timestamp_repaired          = im.selector.repaired_count();
  out.timestamp_overflow          = im.selector.overflow_count();
  out.recording_accepted          = im.queue->pushed_count();
  out.recording_rejected_overflow = im.queue->overflow_rejected_count();
  out.recording_rejected_closed   = im.queue->closed_rejected_count();
  out.preview_published           = im.preview->published_count();
  out.preview_replaced            = im.preview->replaced_count();
  out.advisory_published          = im.advisory->published_count();
  out.advisory_replaced           = im.advisory->replaced_count();
  return out;
}

std::string OpenCvLiveCameraSource::last_error() const {
  const auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  return im.last_error;
}

lc::BoundedDeliveryQueue<lc::LiveCameraFrame>&
OpenCvLiveCameraSource::recording_queue() {
  return *impl_->queue;
}

lc::LatestValueSlot<lc::LiveCameraFrame>&
OpenCvLiveCameraSource::preview_slot() {
  return *impl_->preview;
}

lc::LatestValueSlot<lc::LiveCameraFrame>&
OpenCvLiveCameraSource::advisory_slot() {
  return *impl_->advisory;
}

bool OpenCvLiveCameraSource::wait_for_production_end(
    std::chrono::milliseconds timeout) const {
  const auto& im = *impl_;
  std::unique_lock<std::mutex> lock(im.mutex);
  return im.cv.wait_for(lock, timeout, [&] { return im.production_done; });
}

void OpenCvLiveCameraSource::acquisition_loop() {
  auto&         im  = *impl_;
  std::uint64_t seq = 0;
  for (;;) {
    {
      std::lock_guard<std::mutex> lock(im.mutex);
      if (im.stop_requested) return;
    }

    cv::Mat mat;
    bool    ok = false;
    try {
      ok = im.cap.read(mat);
    } catch (const cv::Exception&) {
      ok = false;
    }

    if (!ok || mat.empty()) {
      // End of stream (video file) or a read failure we cannot honestly
      // distinguish from EOF: end production cleanly, remain in Capturing
      // until the caller calls stop() -- mirrors FakeLiveCameraSource's
      // finite-script completion, never a crash and never a fabricated
      // disconnect.
      std::lock_guard<std::mutex> lock(im.mutex);
      im.production_done = true;
      im.cv.notify_all();
      return;
    }

    lc::LiveCameraFrame frame;
    lc::LivePixelFormat fmt = lc::LivePixelFormat::Unknown;
    if (mat.type() == CV_8UC3) {
      fmt = lc::LivePixelFormat::Bgr8;
    } else if (mat.type() == CV_8UC1) {
      fmt = lc::LivePixelFormat::Gray8;
    }
    const bool payload_ok = fmt != lc::LivePixelFormat::Unknown &&
                            mat.cols > 0 && mat.rows > 0;

    std::shared_ptr<const std::vector<std::uint8_t>> payload;
    if (payload_ok) {
      const cv::Mat contiguous = mat.isContinuous() ? mat : mat.clone();
      const auto*   base = contiguous.ptr<std::uint8_t>(0);
      const std::size_t n =
          contiguous.total() * contiguous.elemSize();
      payload = std::make_shared<const std::vector<std::uint8_t>>(
          base, base + n);
    }

    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                             std::chrono::steady_clock::now()
                                 .time_since_epoch())
                             .count();

    {
      std::lock_guard<std::mutex> lock(im.mutex);
      ++im.received;

      frame.source_id           = im.config.sensor_id;
      frame.seq                 = seq;
      frame.width                = mat.cols;
      frame.height                = mat.rows;
      frame.pixel_format         = fmt;
      frame.payload               = payload;
      frame.t_host_recv_ns        = now_ns;
      frame.device_clock_domain  = lc::LiveClockDomain::None;

      const lc::LiveTimestampSelection sel =
          im.selector.select(std::nullopt, std::nullopt, now_ns);
      frame.selected_ns       = sel.selected_ns;
      frame.selected_source   = sel.source;
      frame.selected_repaired = sel.repaired;
      frame.timestamp_anomaly = sel.anomaly;

      if (!payload_ok) {
        ++im.rejected_invalid;
        im.cv.notify_all();
        ++seq;
        continue;
      }
    }

    im.queue->try_push(frame);
    im.preview->publish(frame);
    im.advisory->publish(std::move(frame));
    im.cv.notify_all();
    ++seq;
  }
}

}  // namespace mscal::sources::live_opencv
