#include "mscal/sources/live_recording/imu_recording_session.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <utility>

namespace mscal::sources::live_recording {
namespace fs = std::filesystem;

namespace {

constexpr std::string_view kCsvHeader =
    "timestamp_ns,wx,wy,wz,ax,ay,az,device_timestamp_ns\n";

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
          "imu_recording: cannot open for write: " + tmp.string());
    }
    out << text;
    out.flush();
    if (!out.good()) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::IoError,
          "imu_recording: write failed: " + tmp.string());
    }
  }
  std::error_code ec;
  fs::rename(tmp, path, ec);
  if (ec) {
    return ::mscal::Status::fail(
        ::mscal::ErrorCode::IoError,
        "imu_recording: atomic rename failed: " + path.string() + ": " +
            ec.message());
  }
  return {};
}

// %.17g round-trips an IEEE-754 double exactly, so a replayed sample is
// bit-identical to the recorded one — no silent unit/precision loss.
std::string csv_row(const lc::LiveImuSample& sample) {
  char buf[256];
  std::snprintf(buf, sizeof(buf), "%lld,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,",
                static_cast<long long>(sample.selected_ns),
                sample.gyro_x_rad_s, sample.gyro_y_rad_s, sample.gyro_z_rad_s,
                sample.accel_x_m_s2, sample.accel_y_m_s2,
                sample.accel_z_m_s2);
  std::string row{buf};
  if (sample.t_device_ns.has_value()) {
    row += std::to_string(*sample.t_device_ns);
  }
  row += "\n";
  return row;
}

std::size_t count_csv_data_rows(const fs::path& csv) {
  std::ifstream in(csv);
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

ImuRecordingSession::ImuRecordingSession(ImuRecordingConfig config)
    : recording_dir_{config.recording_dir.lexically_normal()} {}

ImuRecordingSession::~ImuRecordingSession() {
  // Deterministic cleanup: a session destroyed while recording finalizes
  // (as partial/complete depending on source state) and joins the writer.
  // Contract: the source outlives the session or was finalized earlier.
  bool recording = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    recording = state_ == ImuRecordingState::Recording;
  }
  if (recording) {
    (void)stop_and_finalize();
  }
  if (writer_.joinable()) writer_.join();
}

::mscal::Status ImuRecordingSession::start(lc::ILiveImuSource& source) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (state_ != ImuRecordingState::Idle) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::InvalidArgument,
          std::string{"imu_recording: start() is illegal in state: "} +
              std::string{imu_recording_state_name(state_)});
    }
  }
  if (recording_dir_.empty()) {
    return ::mscal::Status::fail(::mscal::ErrorCode::InvalidArgument,
                                 "imu_recording: recording_dir is empty");
  }

  // Never overwrite an existing (possibly partial) recording: the operator
  // decides what to do with old data, not the writer.
  std::error_code ec;
  if (fs::exists(manifest_path(), ec) || fs::exists(csv_path(), ec)) {
    return ::mscal::Status::fail(
        ::mscal::ErrorCode::InvalidArgument,
        "imu_recording: recording directory already contains recording "
        "data; refusing to overwrite: " +
            recording_dir_.string());
  }

  fs::create_directories(recording_dir_, ec);
  if (ec) {
    return ::mscal::Status::fail(
        ::mscal::ErrorCode::IoError,
        "imu_recording: cannot create workspace: " + recording_dir_.string() +
            ": " + ec.message());
  }

  // CSV header first, so even a zero-sample recording is well-formed.
  {
    std::ofstream csv(csv_path(), std::ios::trunc);
    if (!csv) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::IoError,
          "imu_recording: cannot create csv: " + csv_path().string());
    }
    csv << kCsvHeader;
    if (!csv.good()) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::IoError,
          "imu_recording: cannot write csv header: " + csv_path().string());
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
    state_ = ImuRecordingState::Recording;
  }
  writer_ = std::thread([this] { writer_loop(); });
  return {};
}

void ImuRecordingSession::writer_loop() {
  lc::LiveImuSample sample;
  while (source_->recording_queue().wait_and_pop(sample)) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++counters_.writer_consumed;
    }
    if (!write_sample(sample)) return;  // writer failure: abort, keep error
  }
}

bool ImuRecordingSession::write_sample(const lc::LiveImuSample& sample) {
  // Writer-side value validation (defense in depth over the source-side
  // check): a non-finite sample is counted and skipped, never a row.
  const bool values_ok = std::isfinite(sample.gyro_x_rad_s) &&
                         std::isfinite(sample.gyro_y_rad_s) &&
                         std::isfinite(sample.gyro_z_rad_s) &&
                         std::isfinite(sample.accel_x_m_s2) &&
                         std::isfinite(sample.accel_y_m_s2) &&
                         std::isfinite(sample.accel_z_m_s2);
  if (!values_ok) {
    std::lock_guard<std::mutex> lock(mutex_);
    ++counters_.invalid_payloads;
    return true;
  }

  {
    std::ofstream csv(csv_path(), std::ios::app);
    bool row_ok = static_cast<bool>(csv);
    if (row_ok) {
      csv << csv_row(sample);
      csv.flush();
      row_ok = csv.good();
    }
    if (!row_ok) {
      std::lock_guard<std::mutex> lock(mutex_);
      ++counters_.sidecar_failures;
      writer_failed_ = true;
      last_error_ =
          "imu_recording: csv write failed: " + csv_path().string();
      return false;
    }
  }

  std::lock_guard<std::mutex> lock(mutex_);
  ++counters_.items_written;
  if (!any_written_) {
    first_written_selected_ns_ = sample.selected_ns;
    any_written_               = true;
  }
  last_written_selected_ns_ = sample.selected_ns;
  return true;
}

::mscal::Status ImuRecordingSession::stop_and_finalize() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (state_ == ImuRecordingState::Idle) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::InvalidArgument,
          "imu_recording: stop_and_finalize() before start()");
    }
    if (finalized_once_) {
      // Idempotent: report the already-reached outcome.
      if (state_ == ImuRecordingState::Failed) {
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
    // Dataset validation: csv rows must agree with the writer's accepted
    // count.
    const std::size_t rows = count_csv_data_rows(csv_path());
    if (rows != written) {
      status = std::string{lc::kManifestStatusPartial};
      error  = "imu_recording: dataset validation failed: " +
              std::to_string(rows) + " csv row(s), " +
              std::to_string(written) + " written";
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
    state_      = ImuRecordingState::Failed;
    last_error_ = write_status.message();
    return write_status;
  }
  if (status == lc::kManifestStatusComplete) {
    state_ = ImuRecordingState::Finalized;
    return {};
  }
  if (status == lc::kManifestStatusPartial) {
    state_ = ImuRecordingState::Partial;
    if (!error.empty() && last_error_.empty()) last_error_ = error;
    return {};  // partial is a valid, inspectable outcome
  }
  state_ = ImuRecordingState::Failed;
  if (last_error_.empty()) last_error_ = error;
  return ::mscal::Status::fail(::mscal::ErrorCode::IoError, last_error_);
}

ImuRecordingState ImuRecordingSession::state() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

ImuRecordingStats ImuRecordingSession::stats() const {
  std::lock_guard<std::mutex> lock(mutex_);
  ImuRecordingStats out;
  out.writer          = counters_;
  out.final_row_count = counters_.items_written;
  return out;
}

std::string ImuRecordingSession::last_error() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return last_error_;
}

lc::LiveSourceManifest ImuRecordingSession::build_manifest(
    std::string status) const {
  lc::LiveSourceManifest m;
  const lc::LiveSourceInfo      info = source_->info();
  const lc::LiveImuCapabilities caps = source_->capabilities();
  m.source_type  = "imu";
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
      {"sample_rate_configuration", caps.has_sample_rate_configuration},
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
      {"csv_file", "imu.csv"},
      {"csv_columns",
       "timestamp_ns,wx,wy,wz,ax,ay,az,device_timestamp_ns"},
  };
  return m;
}

}  // namespace mscal::sources::live_recording
