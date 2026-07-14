#include "mscal/sources/live_fakes/fake_live_camera_source.hpp"

#include <algorithm>
#include <chrono>

namespace mscal::sources::live_fakes {
namespace {

// Failsafe only: waits are woken by explicit events; this bound turns a
// deadlocked regression into a test failure instead of a CI hang.
constexpr std::chrono::seconds kFailsafeWait{30};

bool contains(const std::vector<std::uint64_t>& values, std::uint64_t v) {
  return std::find(values.begin(), values.end(), v) != values.end();
}

std::uint64_t count_of(const std::vector<std::uint64_t>& values,
                       std::uint64_t v) {
  return static_cast<std::uint64_t>(
      std::count(values.begin(), values.end(), v));
}

}  // namespace

FakeLiveCameraSource::FakeLiveCameraSource(FakeLiveCameraScript script)
    : script_{std::move(script)},
      queue_{std::make_unique<lc::BoundedDeliveryQueue<lc::LiveCameraFrame>>(
          lc::LiveCameraSourceConfig{}.recording_queue_capacity)},
      preview_{std::make_unique<lc::LatestValueSlot<lc::LiveCameraFrame>>()},
      advisory_{std::make_unique<lc::LatestValueSlot<lc::LiveCameraFrame>>()} {
}

FakeLiveCameraSource::~FakeLiveCameraSource() {
  // Deterministic cleanup: never leak the acquisition thread.
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_requested_ = true;
  }
  cv_.notify_all();
  join_thread();
}

::mscal::Status FakeLiveCameraSource::configure(
    const lc::LiveCameraSourceConfig& config) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    using S = lc::LiveSourceState;
    if (state_ != S::Unconfigured && state_ != S::Configured &&
        state_ != S::Stopped) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::InvalidArgument,
          std::string{"fake_live_camera: configure() is illegal in state: "} +
              std::string{lc::live_source_state_name(state_)});
    }
    if (config.sensor_id.empty()) {
      return ::mscal::Status::fail(::mscal::ErrorCode::InvalidArgument,
                                   "fake_live_camera: sensor_id is required");
    }
  }
  // Legal states never hold a RUNNING thread; join a finished handle only.
  join_thread();

  std::lock_guard<std::mutex> lock(mutex_);
  config_     = config;
  configured_ = true;
  queue_ = std::make_unique<lc::BoundedDeliveryQueue<lc::LiveCameraFrame>>(
      config.recording_queue_capacity);
  preview_  = std::make_unique<lc::LatestValueSlot<lc::LiveCameraFrame>>();
  advisory_ = std::make_unique<lc::LatestValueSlot<lc::LiveCameraFrame>>();
  selector_ = lc::LiveTimestampSelector{lc::LiveTimestampSelectorOptions{
      script_.frame_interval_ns}};
  stop_requested_         = false;
  free_running_           = script_.free_running;
  production_done_        = false;
  permits_                = 0;
  received_               = 0;
  expected_next_seq_      = 0;
  rejected_invalid_       = 0;
  sequence_gaps_          = 0;
  backend_reported_drops_ = 0;
  last_error_.clear();
  state_ = lc::LiveSourceState::Configured;
  return {};
}

::mscal::Status FakeLiveCameraSource::open() {
  std::lock_guard<std::mutex> lock(mutex_);
  using S = lc::LiveSourceState;
  if (state_ != S::Configured) {
    return ::mscal::Status::fail(
        ::mscal::ErrorCode::InvalidArgument,
        std::string{"fake_live_camera: open() is illegal in state: "} +
            std::string{lc::live_source_state_name(state_)});
  }
  state_ = S::Opening;
  if (script_.fail_open) {
    state_      = S::Error;
    last_error_ = "fake_live_camera: injected open failure";
    return ::mscal::Status::fail(::mscal::ErrorCode::BackendUnavailable,
                                 last_error_);
  }
  state_ = S::Ready;
  return {};
}

::mscal::Status FakeLiveCameraSource::start() {
  std::lock_guard<std::mutex> lock(mutex_);
  using S = lc::LiveSourceState;
  if (state_ != S::Ready) {
    return ::mscal::Status::fail(
        ::mscal::ErrorCode::InvalidArgument,
        std::string{"fake_live_camera: start() is illegal in state: "} +
            std::string{lc::live_source_state_name(state_)});
  }
  if (script_.fail_start) {
    state_      = S::Error;
    last_error_ = "fake_live_camera: injected start failure";
    return ::mscal::Status::fail(::mscal::ErrorCode::BackendUnavailable,
                                 last_error_);
  }
  state_  = S::Capturing;
  thread_ = std::thread([this] { acquisition_loop(); });
  return {};
}

::mscal::Status FakeLiveCameraSource::stop() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    using S = lc::LiveSourceState;
    if (state_ == S::Capturing) {
      state_ = S::Stopping;
    }
    // Only request thread shutdown when a capture run exists; a stray
    // stop() in Ready/Configured must not poison a later start().
    if (state_ == S::Stopping || state_ == S::Error ||
        thread_.joinable()) {
      stop_requested_ = true;
    }
  }
  cv_.notify_all();
  join_thread();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (state_ == lc::LiveSourceState::Stopping) {
      state_ = lc::LiveSourceState::Stopped;
    }
    // Ready / Configured / Stopped / Error: idempotent no-op; a source
    // that failed stays in Error until an explicit reset().
  }
  return {};
}

::mscal::Status FakeLiveCameraSource::close() {
  stop();  // idempotent; joins the thread
  std::lock_guard<std::mutex> lock(mutex_);
  using S = lc::LiveSourceState;
  if (state_ == S::Opening || state_ == S::Ready) {
    state_ = S::Stopped;
  }
  // Stopped stays Stopped; Error stays Error (reset() is the recovery
  // path); Unconfigured/Configured never opened a device — no-op.
  if (queue_) queue_->close();
  return {};
}

::mscal::Status FakeLiveCameraSource::reset() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    using S = lc::LiveSourceState;
    if (state_ != S::Error && state_ != S::Stopped) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::InvalidArgument,
          std::string{"fake_live_camera: reset() is illegal in state: "} +
              std::string{lc::live_source_state_name(state_)});
    }
    if (!configured_) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::InvalidArgument,
          "fake_live_camera: reset() requires a retained configuration");
    }
  }
  // Error/Stopped never hold a RUNNING thread; join a finished handle only.
  join_thread();
  std::lock_guard<std::mutex> lock(mutex_);
  // Fresh capture run with the retained configuration: new queue, slots,
  // selector, and counters; Error/Stopped → Configured.
  queue_ = std::make_unique<lc::BoundedDeliveryQueue<lc::LiveCameraFrame>>(
      config_.recording_queue_capacity);
  preview_  = std::make_unique<lc::LatestValueSlot<lc::LiveCameraFrame>>();
  advisory_ = std::make_unique<lc::LatestValueSlot<lc::LiveCameraFrame>>();
  selector_ = lc::LiveTimestampSelector{lc::LiveTimestampSelectorOptions{
      script_.frame_interval_ns}};
  stop_requested_         = false;
  free_running_           = script_.free_running;
  production_done_        = false;
  permits_                = 0;
  received_               = 0;
  expected_next_seq_      = 0;
  rejected_invalid_       = 0;
  sequence_gaps_          = 0;
  backend_reported_drops_ = 0;
  last_error_.clear();
  state_ = lc::LiveSourceState::Configured;
  return {};
}

lc::LiveSourceState FakeLiveCameraSource::state() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

lc::LiveCameraCapabilities FakeLiveCameraSource::capabilities() const {
  return script_.capabilities;
}

lc::LiveSourceInfo FakeLiveCameraSource::info() const {
  std::lock_guard<std::mutex> lock(mutex_);
  lc::LiveSourceInfo out;
  out.backend_name       = "fake_live_camera";
  out.source_id          = config_.sensor_id;
  out.device_description = config_.device;
  if (script_.clock_domain_override.has_value()) {
    out.device_clock_domain = *script_.clock_domain_override;
  } else {
    out.device_clock_domain = script_.provide_device_timestamps
                                  ? lc::LiveClockDomain::DeviceMonotonic
                                  : lc::LiveClockDomain::None;
  }
  if (script_.frame_interval_ns > 0) {
    out.negotiated_rate_hz =
        1.0e9 / static_cast<double>(script_.frame_interval_ns);
  }
  return out;
}

lc::LiveSourceStats FakeLiveCameraSource::stats() const {
  std::lock_guard<std::mutex> lock(mutex_);
  lc::LiveSourceStats out;
  out.received_from_backend       = received_;
  out.recording_rejected_invalid  = rejected_invalid_;
  out.sequence_gaps               = sequence_gaps_;
  out.backend_reported_drops      = backend_reported_drops_;
  out.timestamp_repeated          = selector_.repeated_count();
  out.timestamp_regressed         = selector_.regressed_count();
  out.timestamp_repaired          = selector_.repaired_count();
  out.timestamp_overflow          = selector_.overflow_count();
  out.recording_accepted          = queue_->pushed_count();
  out.recording_rejected_overflow = queue_->overflow_rejected_count();
  out.recording_rejected_closed   = queue_->closed_rejected_count();
  out.preview_published           = preview_->published_count();
  out.preview_replaced            = preview_->replaced_count();
  out.advisory_published          = advisory_->published_count();
  out.advisory_replaced           = advisory_->replaced_count();
  return out;
}

std::string FakeLiveCameraSource::last_error() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return last_error_;
}

lc::BoundedDeliveryQueue<lc::LiveCameraFrame>&
FakeLiveCameraSource::recording_queue() {
  return *queue_;
}

lc::LatestValueSlot<lc::LiveCameraFrame>&
FakeLiveCameraSource::preview_slot() {
  return *preview_;
}

lc::LatestValueSlot<lc::LiveCameraFrame>&
FakeLiveCameraSource::advisory_slot() {
  return *advisory_;
}

void FakeLiveCameraSource::allow(std::uint64_t permits) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    permits_ += permits;
  }
  cv_.notify_all();
}

void FakeLiveCameraSource::allow_all() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    free_running_ = true;
  }
  cv_.notify_all();
}

bool FakeLiveCameraSource::wait_for_received(std::uint64_t count) {
  std::unique_lock<std::mutex> lock(mutex_);
  cv_.wait_for(lock, kFailsafeWait, [this, count] {
    return received_ >= count || production_done_;
  });
  return received_ >= count;
}

bool FakeLiveCameraSource::wait_for_production_end() {
  std::unique_lock<std::mutex> lock(mutex_);
  cv_.wait_for(lock, kFailsafeWait, [this] { return production_done_; });
  return production_done_;
}

std::uint64_t FakeLiveCameraSource::received_count() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return received_;
}

void FakeLiveCameraSource::join_thread() {
  if (thread_.joinable()) thread_.join();
}

void FakeLiveCameraSource::acquisition_loop() {
  for (std::uint64_t seq = 0; seq < script_.frame_count; ++seq) {
    if (contains(script_.skip_sequence, seq)) continue;  // backend gap

    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait(lock, [this] {
        return stop_requested_ || free_running_ || permits_ > 0;
      });
      if (stop_requested_) break;
      if (!free_running_) --permits_;
    }

    if (script_.disconnect_at_seq.has_value() &&
        *script_.disconnect_at_seq == seq) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        state_      = lc::LiveSourceState::Error;
        last_error_ = "fake_live_camera: injected disconnect at seq " +
                      std::to_string(seq);
        production_done_ = true;
      }
      cv_.notify_all();
      return;
    }

    deliver_frame(seq);
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    production_done_ = true;
  }
  cv_.notify_all();
}

void FakeLiveCameraSource::deliver_frame(std::uint64_t seq) {
  lc::LiveCameraFrame frame;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++received_;
    sequence_gaps_ += seq - expected_next_seq_;
    expected_next_seq_ = seq + 1;

    const std::uint64_t reported =
        count_of(script_.backend_drops_before, seq);
    backend_reported_drops_ += reported;
    frame.backend_dropped_before = reported;

    frame.source_id    = config_.sensor_id;
    frame.seq          = seq;
    frame.width        = script_.width;
    frame.height       = script_.height;
    frame.pixel_format = script_.pixel_format;

    if (script_.provide_device_timestamps) {
      std::int64_t t = script_.first_device_timestamp_ns +
                       static_cast<std::int64_t>(seq) *
                           script_.frame_interval_ns;
      for (const auto& [at, value] : script_.device_timestamp_overrides) {
        if (at == seq) t = value;
      }
      frame.t_device_ns = t;
    }
    frame.t_host_recv_ns =
        script_.first_host_receive_ns +
        static_cast<std::int64_t>(seq) * script_.host_receive_interval_ns;
    if (script_.provide_synchronized_timestamps) {
      const std::int64_t base = frame.t_device_ns.value_or(
          script_.first_device_timestamp_ns +
          static_cast<std::int64_t>(seq) * script_.frame_interval_ns);
      frame.t_sync_ns = base + script_.sync_offset_ns;
    }

    const lc::LiveTimestampSelection sel = selector_.select(
        frame.t_sync_ns, frame.t_device_ns, frame.t_host_recv_ns);
    frame.selected_ns       = sel.selected_ns;
    frame.selected_source   = sel.source;
    frame.selected_repaired = sel.repaired;
    frame.timestamp_anomaly = sel.anomaly;
    frame.device_clock_domain = script_.provide_device_timestamps
                                    ? lc::LiveClockDomain::DeviceMonotonic
                                    : lc::LiveClockDomain::None;
    if (script_.clock_domain_override.has_value()) {
      frame.device_clock_domain = *script_.clock_domain_override;
    }

    if (script_.capabilities.has_recording_metadata) {
      frame.exposure_s = 0.005;
      frame.gain       = 1.0;
    }

    if (!contains(script_.invalid_payload_at, seq)) {
      auto bytes = std::make_shared<std::vector<std::uint8_t>>();
      const auto bpp =
          lc::live_pixel_format_bytes_per_pixel(script_.pixel_format);
      const std::size_t n = static_cast<std::size_t>(script_.width) *
                            static_cast<std::size_t>(script_.height) *
                            bpp.value_or(1);
      bytes->resize(n);
      for (std::size_t k = 0; k < n; ++k) {
        (*bytes)[k] =
            static_cast<std::uint8_t>((seq + k) & std::uint64_t{0xFF});
      }
      frame.payload = std::move(bytes);
    }

    // Envelope validation before any delivery: an invalid payload is a
    // counted rejection, never a silent drop and never a preview frame.
    const auto bpp =
        lc::live_pixel_format_bytes_per_pixel(script_.pixel_format);
    const bool payload_ok =
        frame.payload != nullptr &&
        (bpp.has_value()
             ? frame.payload->size() ==
                   static_cast<std::size_t>(script_.width) *
                       static_cast<std::size_t>(script_.height) * *bpp
             : !frame.payload->empty());
    if (!payload_ok) {
      ++rejected_invalid_;
      cv_.notify_all();
      return;
    }
  }

  // Delivery outside the state lock: queue and slots have their own locks;
  // rejections are counted inside the queue.
  queue_->try_push(frame);
  preview_->publish(frame);
  advisory_->publish(std::move(frame));
  cv_.notify_all();
}

}  // namespace mscal::sources::live_fakes
