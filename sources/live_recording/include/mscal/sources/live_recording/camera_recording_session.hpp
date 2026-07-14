// CameraRecordingSession — live single-Camera recording pipeline (M8c).
//
// Consumes the loss-sensitive recording delivery path of an M8b
// ILiveCameraSource on a DEDICATED writer thread and materializes the
// finite dataset the existing image_folder adapter reads directly
// (docs/architecture/live_source_architecture.md §7):
//
//   <recording_dir>/
//     images/frame_<seq10>_<selected_ns>.png
//     timestamps.csv          # header: filename,timestamp_ns
//     source_manifest.yaml    # mscal.live_source_manifest.v1
//
// Boundaries:
//   * The session owns the writer thread and the on-disk dataset ONLY. The
//     acquisition-source lifecycle (configure/open/start/stop) stays with
//     the caller; the session never owns or implements a hardware backend.
//   * Record-then-calibrate: no detector, preflight, or calibration logic
//     runs inside the writer; formal calibration input is the finalized
//     recording loaded through the existing adapter.
//   * The caller supplies the recording directory (by convention
//     /tmp/mscal/<sanitized-session>/camera/recording — session-name
//     sanitization stays with the GUI layer that owns session names).
//
// Lifecycle: Idle → Recording → {Finalized, Partial, Failed}.
//   * start() refuses a directory that already contains recording data —
//     an existing (even partial) recording is never deleted or overwritten.
//   * A manifest with status "recording" is written before capture; the
//     final manifest is written atomically (tmp + rename) only after the
//     writer drained and the dataset validated, so a crash or interrupted
//     stop can never leave a manifest claiming successful finalization.
//   * Final status: "complete" (clean stop, no write failures, dataset
//     validated), "partial" (source ended in Error — e.g. disconnect — or
//     dataset validation failed), "failed" (writer aborted on an
//     encode/sidecar failure). Partial/failed image data and sidecar rows
//     remain on disk for inspection.
//
// Threading: the writer blocks on the source recording queue
// (wait_and_pop), so acquisition never blocks on disk I/O — the bounded
// queue absorbs bursts and rejects (counted) when the writer lags.
// stop_and_finalize() stops the source, closes the queue, joins the writer
// after it drains at most queue-capacity items, and is idempotent. Stop is
// bounded by the drain of a bounded queue; the provisional M8a 5 s
// acquisition stop timeout concerns real device reads (M8f) and is not
// implemented here.

#pragma once

#include <cstdint>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>

#include "mscal/core/status.hpp"
#include "mscal/sources/live_common/live_camera_source.hpp"
#include "mscal/sources/live_common/live_source_manifest.hpp"

namespace mscal::sources::live_recording {

namespace lc = ::mscal::sources::live_common;

enum class CameraRecordingState {
  Idle,
  Recording,
  Finalized,  // manifest status "complete"
  Partial,    // manifest status "partial"
  Failed,     // manifest status "failed"
};

constexpr std::string_view camera_recording_state_name(
    CameraRecordingState s) noexcept {
  switch (s) {
    case CameraRecordingState::Idle:      return "idle";
    case CameraRecordingState::Recording: return "recording";
    case CameraRecordingState::Finalized: return "finalized";
    case CameraRecordingState::Partial:   return "partial";
    case CameraRecordingState::Failed:    return "failed";
  }
  return "unknown";
}

struct CameraRecordingConfig {
  // Target directory for THIS recording (…/camera/recording by
  // convention). Created if absent; refused if it already holds data.
  std::filesystem::path recording_dir;
};

// Writer-side statistics; source-side accounting stays in
// LiveSourceStats. Snapshot-consistent via stats().
struct CameraRecordingStats {
  lc::LiveRecordingWriterCounters writer;
  std::uint64_t final_image_count{0};  // == writer.items_written
};

class CameraRecordingSession {
 public:
  explicit CameraRecordingSession(CameraRecordingConfig config);
  ~CameraRecordingSession();  // stops and finalizes (partial) if recording

  CameraRecordingSession(const CameraRecordingSession&)            = delete;
  CameraRecordingSession& operator=(const CameraRecordingSession&) = delete;

  // Creates the workspace, validates the source pixel format, writes the
  // status=recording manifest, and spawns the writer thread. The source
  // must outlive the session or be stopped via stop_and_finalize() first.
  // Legal only from Idle; the source should already be capturing (or about
  // to start) — the session only consumes its recording queue.
  ::mscal::Status start(lc::ILiveCameraSource& source);

  // Idempotent. Stops the source, closes its recording queue, joins the
  // writer after drain, validates the dataset, and atomically writes the
  // final manifest. Returns the finalization outcome (ok also for partial;
  // a Failed writer returns the writer's structured error).
  ::mscal::Status stop_and_finalize();

  CameraRecordingState state() const;
  CameraRecordingStats stats() const;
  std::string          last_error() const;

  const std::filesystem::path& recording_dir() const { return recording_dir_; }
  std::filesystem::path images_dir()   const { return recording_dir_ / "images"; }
  std::filesystem::path sidecar_path() const {
    return recording_dir_ / "timestamps.csv";
  }
  std::filesystem::path manifest_path() const {
    return recording_dir_ / "source_manifest.yaml";
  }

 private:
  void writer_loop();
  bool write_frame(const lc::LiveCameraFrame& frame);
  lc::LiveSourceManifest build_manifest(std::string status) const;

  std::filesystem::path recording_dir_;

  mutable std::mutex        mutex_;
  CameraRecordingState      state_{CameraRecordingState::Idle};
  std::string               last_error_;
  lc::ILiveCameraSource*    source_{nullptr};
  std::thread               writer_;
  bool                      finalized_once_{false};

  // Writer-side counters (guarded by mutex_).
  lc::LiveRecordingWriterCounters counters_;
  bool          writer_failed_{false};
  std::int64_t  first_written_selected_ns_{0};
  std::int64_t  last_written_selected_ns_{0};
  bool          any_written_{false};
};

}  // namespace mscal::sources::live_recording
