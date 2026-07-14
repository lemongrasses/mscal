#include "mscal/sources/live_recording/camera_recording_session.hpp"

#include <cstdio>
#include <cstring>
#include <fstream>
#include <utility>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace mscal::sources::live_recording {
namespace fs = std::filesystem;

namespace {

// Atomic-replace text write: tmp file in the same directory, then rename
// (atomic on POSIX). A crash mid-write leaves the previous file intact, so
// a manifest can never claim finalization it did not reach.
::mscal::Status write_text_file_atomic(const fs::path& path,
                                       const std::string& text) {
  const fs::path tmp = path.string() + ".tmp";
  {
    std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
    if (!out) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::IoError,
          "camera_recording: cannot open for write: " + tmp.string());
    }
    out << text;
    out.flush();
    if (!out.good()) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::IoError,
          "camera_recording: write failed: " + tmp.string());
    }
  }
  std::error_code ec;
  fs::rename(tmp, path, ec);
  if (ec) {
    return ::mscal::Status::fail(
        ::mscal::ErrorCode::IoError,
        "camera_recording: atomic rename failed: " + path.string() + ": " +
            ec.message());
  }
  return {};
}

std::string frame_filename(std::uint64_t seq, std::int64_t selected_ns) {
  char buf[64];
  std::snprintf(buf, sizeof(buf), "frame_%010llu_%lld.png",
                static_cast<unsigned long long>(seq),
                static_cast<long long>(selected_ns));
  return std::string{buf};
}

bool dir_has_entries(const fs::path& dir) {
  std::error_code ec;
  if (!fs::exists(dir, ec) || ec) return false;
  const fs::directory_iterator it{dir, ec};
  if (ec) return false;
  return it != fs::directory_iterator{};
}

std::size_t count_regular_files(const fs::path& dir) {
  std::size_t n = 0;
  std::error_code ec;
  for (const auto& entry : fs::directory_iterator(dir, ec)) {
    if (ec) break;
    if (entry.is_regular_file(ec) && !ec) ++n;
  }
  return n;
}

std::size_t count_sidecar_data_rows(const fs::path& sidecar) {
  std::ifstream in(sidecar);
  if (!in) return 0;
  std::string line;
  std::size_t rows = 0;
  bool header_seen = false;
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    if (!header_seen) {  // first non-empty line is the header
      header_seen = true;
      continue;
    }
    ++rows;
  }
  return rows;
}

}  // namespace

CameraRecordingSession::CameraRecordingSession(CameraRecordingConfig config)
    : recording_dir_{config.recording_dir.lexically_normal()} {}

CameraRecordingSession::~CameraRecordingSession() {
  // Deterministic cleanup: a session destroyed while recording finalizes
  // (as partial/complete depending on source state) and joins the writer.
  // Contract: the source outlives the session or was finalized earlier.
  bool recording = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    recording = state_ == CameraRecordingState::Recording;
  }
  if (recording) {
    (void)stop_and_finalize();
  }
  if (writer_.joinable()) writer_.join();
}

::mscal::Status CameraRecordingSession::start(lc::ILiveCameraSource& source) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (state_ != CameraRecordingState::Idle) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::InvalidArgument,
          std::string{"camera_recording: start() is illegal in state: "} +
              std::string{camera_recording_state_name(state_)});
    }
  }
  if (recording_dir_.empty()) {
    return ::mscal::Status::fail(::mscal::ErrorCode::InvalidArgument,
                                 "camera_recording: recording_dir is empty");
  }

  // Never overwrite an existing (possibly partial) recording: the operator
  // decides what to do with old data, not the writer.
  std::error_code ec;
  if (fs::exists(manifest_path(), ec) || fs::exists(sidecar_path(), ec) ||
      dir_has_entries(images_dir())) {
    return ::mscal::Status::fail(
        ::mscal::ErrorCode::InvalidArgument,
        "camera_recording: recording directory already contains recording "
        "data; refusing to overwrite: " +
            recording_dir_.string());
  }

  fs::create_directories(images_dir(), ec);
  if (ec) {
    return ::mscal::Status::fail(
        ::mscal::ErrorCode::IoError,
        "camera_recording: cannot create workspace: " +
            images_dir().string() + ": " + ec.message());
  }

  // Sidecar header first, so even a zero-frame recording is well-formed.
  {
    std::ofstream sidecar(sidecar_path(), std::ios::trunc);
    if (!sidecar) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::IoError,
          "camera_recording: cannot create sidecar: " +
              sidecar_path().string());
    }
    sidecar << "filename,timestamp_ns\n";
    if (!sidecar.good()) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::IoError,
          "camera_recording: cannot write sidecar header: " +
              sidecar_path().string());
    }
  }

  source_ = &source;

  // Recoverable partial marker: a crash before finalization leaves
  // status "recording" on disk, never a false "complete".
  const lc::LiveSourceManifest initial =
      build_manifest(std::string{lc::kManifestStatusRecording});
  if (auto st = write_text_file_atomic(
          manifest_path(), lc::serialize_live_source_manifest(initial));
      !st.ok()) {
    source_ = nullptr;
    return st;
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    state_ = CameraRecordingState::Recording;
  }
  writer_ = std::thread([this] { writer_loop(); });
  return {};
}

void CameraRecordingSession::writer_loop() {
  lc::LiveCameraFrame frame;
  while (source_->recording_queue().wait_and_pop(frame)) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++counters_.writer_consumed;
    }
    if (!write_frame(frame)) return;  // writer failure: abort, keep error
  }
}

bool CameraRecordingSession::write_frame(const lc::LiveCameraFrame& frame) {
  // Writer-side payload validation (defense in depth over the source-side
  // checks): a rejected frame is counted and skipped, never half-written.
  const auto bpp = lc::live_pixel_format_bytes_per_pixel(frame.pixel_format);
  const bool fixed_size_ok =
      bpp.has_value() && frame.width > 0 && frame.height > 0 &&
      frame.payload != nullptr &&
      frame.payload->size() == static_cast<std::size_t>(frame.width) *
                                   static_cast<std::size_t>(frame.height) *
                                   *bpp;
  if (!fixed_size_ok) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (frame.pixel_format == lc::LivePixelFormat::Gray8 ||
        frame.pixel_format == lc::LivePixelFormat::Rgb8 ||
        frame.pixel_format == lc::LivePixelFormat::Bgr8) {
      ++counters_.invalid_payloads;  // encodable format, bad payload: skip
      return true;
    }
    // Format we cannot safely encode: structured writer failure.
    ++counters_.encode_failures;
    writer_failed_ = true;
    last_error_ =
        std::string{"camera_recording: pixel format cannot be safely "
                    "encoded: "} +
        std::string{lc::live_pixel_format_name(frame.pixel_format)};
    return false;
  }

  cv::Mat image;
  if (frame.pixel_format == lc::LivePixelFormat::Gray8) {
    image = cv::Mat(frame.height, frame.width, CV_8UC1);
    std::memcpy(image.data, frame.payload->data(), frame.payload->size());
  } else {
    cv::Mat packed(frame.height, frame.width, CV_8UC3);
    std::memcpy(packed.data, frame.payload->data(), frame.payload->size());
    if (frame.pixel_format == lc::LivePixelFormat::Rgb8) {
      cv::cvtColor(packed, image, cv::COLOR_RGB2BGR);  // imwrite expects BGR
    } else {
      image = packed;
    }
  }

  const std::string name = frame_filename(frame.seq, frame.selected_ns);
  const fs::path image_path = images_dir() / name;
  bool encoded = false;
  try {
    encoded = cv::imwrite(image_path.string(), image);
  } catch (const cv::Exception&) {
    encoded = false;
  }
  if (!encoded) {
    std::lock_guard<std::mutex> lock(mutex_);
    ++counters_.encode_failures;
    writer_failed_ = true;
    last_error_ =
        "camera_recording: image encode failed: " + image_path.string();
    return false;
  }

  // Sidecar row only AFTER the image exists; append-per-row so a crash
  // loses at most the in-flight row, never produces a row without a file.
  {
    std::ofstream sidecar(sidecar_path(), std::ios::app);
    bool row_ok = static_cast<bool>(sidecar);
    if (row_ok) {
      sidecar << name << "," << frame.selected_ns << "\n";
      sidecar.flush();
      row_ok = sidecar.good();
    }
    if (!row_ok) {
      // Remove the orphan image so images and sidecar rows stay in
      // agreement even on the failure path.
      std::error_code ec;
      fs::remove(image_path, ec);
      std::lock_guard<std::mutex> lock(mutex_);
      ++counters_.sidecar_failures;
      writer_failed_ = true;
      last_error_ =
          "camera_recording: sidecar write failed: " +
          sidecar_path().string();
      return false;
    }
  }

  std::lock_guard<std::mutex> lock(mutex_);
  ++counters_.items_written;
  if (!any_written_) {
    first_written_selected_ns_ = frame.selected_ns;
    any_written_               = true;
  }
  last_written_selected_ns_ = frame.selected_ns;
  return true;
}

::mscal::Status CameraRecordingSession::stop_and_finalize() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (state_ == CameraRecordingState::Idle) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::InvalidArgument,
          "camera_recording: stop_and_finalize() before start()");
    }
    if (finalized_once_) {
      // Idempotent: report the already-reached outcome.
      if (state_ == CameraRecordingState::Failed) {
        return ::mscal::Status::fail(::mscal::ErrorCode::IoError,
                                     last_error_);
      }
      return {};
    }
    finalized_once_ = true;
  }

  // Stop acquisition (idempotent), then close the queue so the writer
  // drains the remaining accepted items (bounded by queue capacity) and
  // exits its loop.
  (void)source_->stop();
  source_->recording_queue().close();
  if (writer_.joinable()) writer_.join();

  // Decide the outcome and validate the dataset.
  bool          writer_failed = false;
  std::uint64_t written       = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    writer_failed = writer_failed_;
    written       = counters_.items_written;
  }

  std::string status{lc::kManifestStatusComplete};
  std::string error;
  if (writer_failed) {
    status = std::string{lc::kManifestStatusFailed};
    std::lock_guard<std::mutex> lock(mutex_);
    error = last_error_;
  } else {
    // Dataset validation: image files and sidecar rows must both agree
    // with the writer's accepted count.
    const std::size_t files = count_regular_files(images_dir());
    const std::size_t rows  = count_sidecar_data_rows(sidecar_path());
    if (files != written || rows != written) {
      status = std::string{lc::kManifestStatusPartial};
      error  = "camera_recording: dataset validation failed: " +
              std::to_string(files) + " image(s), " + std::to_string(rows) +
              " sidecar row(s), " + std::to_string(written) + " written";
    } else if (source_->state() == lc::LiveSourceState::Error) {
      // Disconnect/backend failure: data on disk is sound but the capture
      // did not end by operator intent.
      status = std::string{lc::kManifestStatusPartial};
    }
  }

  const lc::LiveSourceManifest final_manifest = build_manifest(status);
  const auto write_status = write_text_file_atomic(
      manifest_path(), lc::serialize_live_source_manifest(final_manifest));

  std::lock_guard<std::mutex> lock(mutex_);
  if (!write_status.ok()) {
    // Interrupted finalization: on-disk manifest still says "recording";
    // it never claims success.
    state_      = CameraRecordingState::Failed;
    last_error_ = write_status.message();
    return write_status;
  }
  if (status == lc::kManifestStatusComplete) {
    state_ = CameraRecordingState::Finalized;
    return {};
  }
  if (status == lc::kManifestStatusPartial) {
    state_ = CameraRecordingState::Partial;
    if (!error.empty() && last_error_.empty()) last_error_ = error;
    return {};  // partial is a valid, inspectable outcome
  }
  state_ = CameraRecordingState::Failed;
  if (last_error_.empty()) last_error_ = error;
  return ::mscal::Status::fail(::mscal::ErrorCode::IoError, last_error_);
}

CameraRecordingState CameraRecordingSession::state() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

CameraRecordingStats CameraRecordingSession::stats() const {
  std::lock_guard<std::mutex> lock(mutex_);
  CameraRecordingStats out;
  out.writer            = counters_;
  out.final_image_count = counters_.items_written;
  return out;
}

std::string CameraRecordingSession::last_error() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return last_error_;
}

lc::LiveSourceManifest CameraRecordingSession::build_manifest(
    std::string status) const {
  lc::LiveSourceManifest m;
  const lc::LiveSourceInfo         info = source_->info();
  const lc::LiveCameraCapabilities caps = source_->capabilities();
  m.source_type  = "camera";
  m.source_id    = info.source_id;
  m.backend_name = info.backend_name;
  m.status       = std::move(status);
  if (caps.has_synchronized_timestamps) {
    m.timestamp_policy = "sync";
  } else if (caps.has_device_timestamps) {
    m.timestamp_policy = "device";
  } else {
    m.timestamp_policy = "host";
  }
  m.device_clock_domain =
      std::string{lc::live_clock_domain_name(info.device_clock_domain)};
  m.capabilities = {
      {"device_timestamps", caps.has_device_timestamps},
      {"synchronized_timestamps", caps.has_synchronized_timestamps},
      {"device_discovery", caps.has_device_discovery},
      {"exposure_control", caps.has_exposure_control},
      {"gain_control", caps.has_gain_control},
      {"frame_rate_configuration", caps.has_frame_rate_configuration},
      {"reconnect", caps.has_reconnect},
      {"recording_metadata", caps.has_recording_metadata},
  };
  m.counters = source_->stats();

  std::lock_guard<std::mutex> lock(mutex_);
  m.writer_counters = counters_;
  if (any_written_) {
    m.recording_started_ns        = first_written_selected_ns_;
    m.recording_ended_ns          = last_written_selected_ns_;
    m.first_selected_timestamp_ns = first_written_selected_ns_;
    m.last_selected_timestamp_ns  = last_written_selected_ns_;
  }
  m.config_summary = {
      {"sensor_id", info.source_id},
      {"device", info.device_description},
      {"images_directory", "images"},
      {"sidecar", "timestamps.csv"},
      {"sidecar_columns", "filename,timestamp_ns"},
      {"image_format", "png"},
  };
  return m;
}

}  // namespace mscal::sources::live_recording
