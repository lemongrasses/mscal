#include "mscal/sources/live_basler_pylon/pylon_live_camera_source.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <pylon/PylonIncludes.h>
#include <pylon/ParameterIncludes.h>

#include "mscal/core/error_codes.hpp"

namespace mscal::sources::live_basler_pylon {
namespace {

namespace py = Pylon;

// Grab timeout per RetrieveResult attempt: short enough that stop() is
// prompt (it joins after at most one in-flight wait), long enough not to spin.
constexpr unsigned int kGrabTimeoutMs = 500;

bool is_all_digits(const std::string& s) {
  return !s.empty() && std::all_of(s.begin(), s.end(), [](unsigned char c) {
    return std::isdigit(c) != 0;
  });
}

// Map a pylon pixel type to the LivePixelFormat the CameraRecordingSession
// can store. Direct formats need no conversion; Bayer needs an explicit
// convert-to-BGR8 step (see needs_bayer_conversion). Unknown => Unknown.
lc::LivePixelFormat map_direct_pixel_format(py::EPixelType pt) {
  switch (pt) {
    case py::PixelType_Mono8:      return lc::LivePixelFormat::Gray8;
    case py::PixelType_BGR8packed: return lc::LivePixelFormat::Bgr8;
    case py::PixelType_RGB8packed: return lc::LivePixelFormat::Rgb8;
    default:                       return lc::LivePixelFormat::Unknown;
  }
}

bool is_bayer8(py::EPixelType pt) {
  return pt == py::PixelType_BayerGR8 || pt == py::PixelType_BayerRG8 ||
         pt == py::PixelType_BayerGB8 || pt == py::PixelType_BayerBG8;
}

// Candidate pylon PixelFormat enum symbols to try (best-effort) for a
// requested LivePixelFormat, newest-SFNC spelling first, older "*Packed"
// spelling second. TrySetValue(const char**) picks the first settable one, so
// this works across SFNC versions and the camera emulator (which exposes
// "BGR8Packed"/"RGB8Packed"). nullptr-terminated; nullptr => leave as-is.
const char** live_to_pylon_pixel_symbols(lc::LivePixelFormat f) {
  static const char* kMono8[] = {"Mono8", nullptr};
  static const char* kBgr8[]  = {"BGR8", "BGR8Packed", nullptr};
  static const char* kRgb8[]  = {"RGB8", "RGB8Packed", nullptr};
  switch (f) {
    case lc::LivePixelFormat::Gray8: return kMono8;
    case lc::LivePixelFormat::Bgr8:  return kBgr8;
    case lc::LivePixelFormat::Rgb8:  return kRgb8;
    default:                         return nullptr;
  }
}

}  // namespace

struct PylonLiveCameraSource::Impl {
  Impl()
      : queue{std::make_unique<lc::BoundedDeliveryQueue<lc::LiveCameraFrame>>(
            lc::LiveCameraSourceConfig{}.recording_queue_capacity)},
        preview{std::make_unique<lc::LatestValueSlot<lc::LiveCameraFrame>>()},
        advisory{std::make_unique<lc::LatestValueSlot<lc::LiveCameraFrame>>()} {}

  // Owns pylon init/terminate for this source's lifetime (refcounted; safe
  // with multiple sources).
  py::PylonAutoInitTerm pylon_init;

  lc::LiveCameraSourceConfig config{};
  bool                       configured{false};

  mutable std::mutex              mutex;
  mutable std::condition_variable cv;
  lc::LiveSourceState state{lc::LiveSourceState::Unconfigured};
  std::string         last_error;
  bool                stop_requested{false};

  std::uint64_t received{0};
  std::uint64_t rejected_invalid{0};

  lc::LiveTimestampSelector selector{};
  std::thread                thread;

  py::CInstantCamera        camera;
  py::CImageFormatConverter  converter;  // configured for Bayer -> BGR8

  // Observed/static metadata captured at open(), guarded by mutex.
  lc::LiveCameraCapabilities caps{};
  std::string  model;
  std::string  serial;
  std::optional<double> observed_exposure_s;
  std::optional<double> observed_gain;
  std::optional<double> observed_fps;
  std::string  ptp_status;         // empty when no PTP node
  bool         saw_device_timestamp{false};

  std::unique_ptr<lc::BoundedDeliveryQueue<lc::LiveCameraFrame>> queue;
  std::unique_ptr<lc::LatestValueSlot<lc::LiveCameraFrame>>      preview;
  std::unique_ptr<lc::LatestValueSlot<lc::LiveCameraFrame>>      advisory;

  void join_thread() {
    if (thread.joinable()) thread.join();
  }

  void detach_camera() {
    try {
      if (camera.IsGrabbing()) camera.StopGrabbing();
      if (camera.IsOpen())     camera.Close();
      if (camera.IsPylonDeviceAttached())
        camera.DestroyDevice();
    } catch (const py::GenericException&) {
      // Cleanup must never throw across the boundary.
    }
  }
};

PylonLiveCameraSource::PylonLiveCameraSource()
    : impl_{std::make_unique<Impl>()} {
  impl_->converter.OutputPixelFormat = py::PixelType_BGR8packed;
}

PylonLiveCameraSource::~PylonLiveCameraSource() {
  auto& im = *impl_;
  {
    std::lock_guard<std::mutex> lock(im.mutex);
    im.stop_requested = true;
  }
  im.cv.notify_all();
  im.join_thread();
  im.detach_camera();
}

::mscal::Status PylonLiveCameraSource::configure(
    const lc::LiveCameraSourceConfig& config) {
  auto& im = *impl_;
  {
    std::lock_guard<std::mutex> lock(im.mutex);
    using S = lc::LiveSourceState;
    if (im.state != S::Unconfigured && im.state != S::Configured &&
        im.state != S::Stopped) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::InvalidArgument,
          std::string{"basler_pylon: configure() is illegal in state: "} +
              std::string{lc::live_source_state_name(im.state)});
    }
    if (config.sensor_id.empty()) {
      return ::mscal::Status::fail(::mscal::ErrorCode::InvalidArgument,
                                   "basler_pylon: sensor_id is required");
    }
  }
  im.join_thread();
  im.detach_camera();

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
  im.stop_requested = false;
  im.received          = 0;
  im.rejected_invalid  = 0;
  im.caps = lc::LiveCameraCapabilities{};
  im.model.clear();
  im.serial.clear();
  im.observed_exposure_s.reset();
  im.observed_gain.reset();
  im.observed_fps.reset();
  im.ptp_status.clear();
  im.saw_device_timestamp = false;
  im.last_error.clear();
  im.state = lc::LiveSourceState::Configured;
  return {};
}

::mscal::Status PylonLiveCameraSource::open() {
  auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  using S = lc::LiveSourceState;
  if (im.state != S::Configured) {
    return ::mscal::Status::fail(
        ::mscal::ErrorCode::InvalidArgument,
        std::string{"basler_pylon: open() is illegal in state: "} +
            std::string{lc::live_source_state_name(im.state)});
  }
  im.state = S::Opening;

  try {
    py::CTlFactory& tl = py::CTlFactory::GetInstance();
    py::DeviceInfoList_t devices;
    tl.EnumerateDevices(devices);
    if (devices.empty()) {
      im.state = S::Error;
      im.last_error = "basler_pylon: no Basler devices found (set PYLON_CAMEMU "
                      "for the emulator, or attach a camera)";
      return ::mscal::Status::fail(::mscal::ErrorCode::BackendUnavailable,
                                   im.last_error);
    }

    // Resolve the device selector.
    std::string sel = im.config.device;
    const std::string camemu_prefix = "camemu://";
    if (sel.rfind(camemu_prefix, 0) == 0) sel = sel.substr(camemu_prefix.size());

    py::IPylonDevice* device = nullptr;
    if (sel.empty()) {
      device = tl.CreateDevice(devices[0]);
    } else if (is_all_digits(sel)) {
      const std::size_t idx = static_cast<std::size_t>(std::stoul(sel));
      if (idx >= devices.size()) {
        im.state = S::Error;
        im.last_error = "basler_pylon: device index out of range: " + sel;
        return ::mscal::Status::fail(::mscal::ErrorCode::InvalidArgument,
                                     im.last_error);
      }
      device = tl.CreateDevice(devices[idx]);
    } else {
      bool matched = false;
      for (std::size_t i = 0; i < devices.size(); ++i) {
        if (std::string{devices[i].GetSerialNumber().c_str()} == sel) {
          device = tl.CreateDevice(devices[i]);
          matched = true;
          break;
        }
      }
      if (!matched) {
        im.state = S::Error;
        im.last_error = "basler_pylon: no device with serial: " + sel;
        return ::mscal::Status::fail(::mscal::ErrorCode::BackendUnavailable,
                                     im.last_error);
      }
    }

    im.camera.Attach(device, py::Cleanup_Delete);
    im.camera.Open();

    GenApi::INodeMap& nm = im.camera.GetNodeMap();

    // Best-effort device configuration from the shared config. Missing or
    // read-only nodes are silently skipped (TrySetValue), never fatal.
    if (const char** syms =
            live_to_pylon_pixel_symbols(im.config.pixel_format)) {
      py::CEnumParameter(nm, "PixelFormat").TrySetValue(syms);
    }
    if (im.config.width > 0) {
      py::CIntegerParameter(nm, "Width").TrySetValue(
          im.config.width, py::IntegerValueCorrection_Nearest);
    }
    if (im.config.height > 0) {
      py::CIntegerParameter(nm, "Height").TrySetValue(
          im.config.height, py::IntegerValueCorrection_Nearest);
    }
    if (im.config.frame_rate_hz > 0.0) {
      py::CBooleanParameter(nm, "AcquisitionFrameRateEnable").TrySetValue(true);
      py::CFloatParameter(nm, "AcquisitionFrameRate")
          .TrySetValue(im.config.frame_rate_hz,
                       py::FloatValueCorrection_ClipToRange);
    }

    // Capture static + observed metadata and capability flags.
    im.model  = im.camera.GetDeviceInfo().GetModelName().c_str();
    im.serial = im.camera.GetDeviceInfo().GetSerialNumber().c_str();

    py::CFloatParameter exposure(nm, "ExposureTime");
    if (!exposure.IsValid()) exposure = py::CFloatParameter(nm, "ExposureTimeAbs");
    py::CFloatParameter gain(nm, "Gain");
    py::CFloatParameter fps(nm, "AcquisitionFrameRate");
    py::CEnumParameter  ptp(nm, "PtpStatus");
    if (!ptp.IsValid()) ptp = py::CEnumParameter(nm, "GevIEEE1588Status");

    im.caps.has_exposure_control        = exposure.IsValid();
    im.caps.has_gain_control            = gain.IsValid();
    im.caps.has_frame_rate_configuration = fps.IsValid();
    im.caps.has_device_discovery        = true;
    im.caps.has_device_timestamps       = true;  // SDK exposes GetTimeStamp()
    im.caps.has_synchronized_timestamps = ptp.IsValid();
    im.caps.has_recording_metadata =
        im.caps.has_exposure_control || im.caps.has_gain_control;

    if (exposure.IsValid()) {
      // pylon ExposureTime is microseconds.
      im.observed_exposure_s = exposure.GetValue() * 1.0e-6;
    }
    if (gain.IsValid())     im.observed_gain = gain.GetValue();
    if (fps.IsValid())      im.observed_fps  = fps.GetValue();
    if (ptp.IsValid())      im.ptp_status    = ptp.GetValue().c_str();

    im.state = S::Ready;
    return {};
  } catch (const py::GenericException& e) {
    im.detach_camera();
    im.state = S::Error;
    im.last_error = std::string{"basler_pylon: open failed: "} +
                    e.GetDescription();
    return ::mscal::Status::fail(::mscal::ErrorCode::BackendUnavailable,
                                 im.last_error);
  }
}

::mscal::Status PylonLiveCameraSource::start() {
  auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  using S = lc::LiveSourceState;
  if (im.state != S::Ready) {
    return ::mscal::Status::fail(
        ::mscal::ErrorCode::InvalidArgument,
        std::string{"basler_pylon: start() is illegal in state: "} +
            std::string{lc::live_source_state_name(im.state)});
  }
  try {
    im.camera.StartGrabbing(py::GrabStrategy_OneByOne,
                            py::GrabLoop_ProvidedByUser);
  } catch (const py::GenericException& e) {
    im.state = S::Error;
    im.last_error = std::string{"basler_pylon: StartGrabbing failed: "} +
                    e.GetDescription();
    return ::mscal::Status::fail(::mscal::ErrorCode::BackendUnavailable,
                                 im.last_error);
  }
  im.state          = S::Capturing;
  im.stop_requested = false;
  im.thread         = std::thread([this] { acquisition_loop(); });
  return {};
}

::mscal::Status PylonLiveCameraSource::stop() {
  auto& im = *impl_;
  {
    std::lock_guard<std::mutex> lock(im.mutex);
    using S = lc::LiveSourceState;
    if (im.state == S::Capturing) im.state = S::Stopping;
    if (im.state == S::Stopping || im.state == S::Error || im.thread.joinable()) {
      im.stop_requested = true;
    }
  }
  im.cv.notify_all();
  im.join_thread();
  {
    std::lock_guard<std::mutex> lock(im.mutex);
    try {
      if (im.camera.IsGrabbing()) im.camera.StopGrabbing();
    } catch (const py::GenericException&) {
      // ignore during teardown
    }
    if (im.state == lc::LiveSourceState::Stopping) {
      im.state = lc::LiveSourceState::Stopped;
    }
  }
  return {};
}

::mscal::Status PylonLiveCameraSource::close() {
  stop();  // idempotent; joins the thread
  auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  using S = lc::LiveSourceState;
  if (im.state == S::Opening || im.state == S::Ready) {
    im.state = S::Stopped;
  }
  im.detach_camera();
  if (im.queue) im.queue->close();
  return {};
}

::mscal::Status PylonLiveCameraSource::reset() {
  auto& im = *impl_;
  {
    std::lock_guard<std::mutex> lock(im.mutex);
    using S = lc::LiveSourceState;
    if (im.state != S::Error && im.state != S::Stopped) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::InvalidArgument,
          std::string{"basler_pylon: reset() is illegal in state: "} +
              std::string{lc::live_source_state_name(im.state)});
    }
    if (!im.configured) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::InvalidArgument,
          "basler_pylon: reset() requires a retained configuration");
    }
  }
  im.join_thread();
  im.detach_camera();

  std::lock_guard<std::mutex> lock(im.mutex);
  im.queue = std::make_unique<lc::BoundedDeliveryQueue<lc::LiveCameraFrame>>(
      im.config.recording_queue_capacity);
  im.preview  = std::make_unique<lc::LatestValueSlot<lc::LiveCameraFrame>>();
  im.advisory = std::make_unique<lc::LatestValueSlot<lc::LiveCameraFrame>>();
  im.selector = lc::LiveTimestampSelector{lc::LiveTimestampSelectorOptions{
      im.config.frame_rate_hz > 0.0
          ? static_cast<std::int64_t>(1.0e9 / im.config.frame_rate_hz)
          : std::int64_t{1}}};
  im.stop_requested = false;
  im.received          = 0;
  im.rejected_invalid  = 0;
  im.caps = lc::LiveCameraCapabilities{};
  im.model.clear();
  im.serial.clear();
  im.observed_exposure_s.reset();
  im.observed_gain.reset();
  im.observed_fps.reset();
  im.ptp_status.clear();
  im.saw_device_timestamp = false;
  im.last_error.clear();
  im.state = lc::LiveSourceState::Configured;
  return {};
}

lc::LiveSourceState PylonLiveCameraSource::state() const {
  const auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  return im.state;
}

lc::LiveCameraCapabilities PylonLiveCameraSource::capabilities() const {
  const auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  return im.caps;
}

lc::LiveSourceInfo PylonLiveCameraSource::info() const {
  const auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  lc::LiveSourceInfo out;
  out.backend_name = "basler_pylon";
  out.source_id    = im.config.sensor_id;
  out.device_description =
      im.model.empty()
          ? im.config.device
          : (im.model + " (" + im.serial + ")");
  out.device_clock_domain = im.saw_device_timestamp
                                ? lc::LiveClockDomain::DeviceEpochUnknown
                                : lc::LiveClockDomain::None;
  if (im.observed_fps) out.negotiated_rate_hz = im.observed_fps;
  return out;
}

lc::LiveSourceStats PylonLiveCameraSource::stats() const {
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

std::string PylonLiveCameraSource::last_error() const {
  const auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  return im.last_error;
}

lc::BoundedDeliveryQueue<lc::LiveCameraFrame>&
PylonLiveCameraSource::recording_queue() {
  return *impl_->queue;
}

lc::LatestValueSlot<lc::LiveCameraFrame>&
PylonLiveCameraSource::preview_slot() {
  return *impl_->preview;
}

lc::LatestValueSlot<lc::LiveCameraFrame>&
PylonLiveCameraSource::advisory_slot() {
  return *impl_->advisory;
}

bool PylonLiveCameraSource::wait_for_frames(
    std::uint64_t count, std::chrono::milliseconds timeout) const {
  const auto& im = *impl_;
  std::unique_lock<std::mutex> lock(im.mutex);
  return im.cv.wait_for(lock, timeout, [&] { return im.received >= count; });
}

void PylonLiveCameraSource::acquisition_loop() {
  auto&         im  = *impl_;
  std::uint64_t seq = 0;
  for (;;) {
    {
      std::lock_guard<std::mutex> lock(im.mutex);
      if (im.stop_requested) return;
    }

    py::CGrabResultPtr result;
    bool got = false;
    try {
      got = im.camera.RetrieveResult(kGrabTimeoutMs, result,
                                     py::TimeoutHandling_Return);
    } catch (const py::GenericException& e) {
      // A genuine device error (e.g. disconnect) throws even with
      // TimeoutHandling_Return: transition to Error and end production.
      std::lock_guard<std::mutex> lock(im.mutex);
      im.state = lc::LiveSourceState::Error;
      im.last_error = std::string{"basler_pylon: grab failed: "} +
                      e.GetDescription();
      im.cv.notify_all();
      return;
    }

    if (!got || !result) continue;  // bounded timeout, no frame: re-check stop

    if (!result->GrabSucceeded()) {
      // A single unsuccessful grab is counted, not fatal (transient).
      std::lock_guard<std::mutex> lock(im.mutex);
      ++im.rejected_invalid;
      im.cv.notify_all();
      continue;
    }

    const py::EPixelType pt = result->GetPixelType();
    const int width  = static_cast<int>(result->GetWidth());
    const int height = static_cast<int>(result->GetHeight());

    lc::LivePixelFormat fmt = map_direct_pixel_format(pt);
    std::shared_ptr<const std::vector<std::uint8_t>> payload;

    if (fmt != lc::LivePixelFormat::Unknown) {
      const auto* base = static_cast<const std::uint8_t*>(result->GetBuffer());
      const std::size_t n = result->GetBufferSize();
      payload = std::make_shared<const std::vector<std::uint8_t>>(base, base + n);
    } else if (is_bayer8(pt)) {
      // Explicit, documented conversion Bayer8 -> BGR8packed -> Bgr8.
      try {
        py::CPylonImage converted;
        im.converter.Convert(converted, result);
        const auto* base =
            static_cast<const std::uint8_t*>(converted.GetBuffer());
        const std::size_t n = converted.GetImageSize();
        payload = std::make_shared<const std::vector<std::uint8_t>>(base,
                                                                    base + n);
        fmt = lc::LivePixelFormat::Bgr8;
      } catch (const py::GenericException&) {
        payload.reset();
        fmt = lc::LivePixelFormat::Unknown;
      }
    }

    const bool payload_ok = fmt != lc::LivePixelFormat::Unknown && payload &&
                            width > 0 && height > 0;

    const std::uint64_t device_ts = result->GetTimeStamp();
    const std::int64_t skipped =
        static_cast<std::int64_t>(result->GetNumberOfSkippedImages());

    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::steady_clock::now().time_since_epoch())
                            .count();

    lc::LiveCameraFrame frame;
    {
      std::lock_guard<std::mutex> lock(im.mutex);
      ++im.received;

      frame.source_id    = im.config.sensor_id;
      frame.seq          = seq;
      frame.width        = width;
      frame.height       = height;
      frame.pixel_format = fmt;
      frame.payload      = payload;
      frame.t_host_recv_ns = now_ns;
      frame.backend_dropped_before =
          skipped > 0 ? static_cast<std::uint64_t>(skipped) : 0;

      // Preserve a genuine device timestamp only when nonzero; the emulator
      // and non-timestamping devices report 0. No tick-frequency
      // normalization or PTP-domain claim in this wave.
      std::optional<std::int64_t> t_device;
      if (device_ts != 0) {
        t_device = static_cast<std::int64_t>(device_ts);
        frame.t_device_ns = t_device;
        frame.device_clock_domain = lc::LiveClockDomain::DeviceEpochUnknown;
        im.saw_device_timestamp = true;
      } else {
        frame.device_clock_domain = lc::LiveClockDomain::None;
      }

      frame.exposure_s = im.observed_exposure_s;
      frame.gain       = im.observed_gain;

      const lc::LiveTimestampSelection sel =
          im.selector.select(std::nullopt, t_device, now_ns);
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

}  // namespace mscal::sources::live_basler_pylon
