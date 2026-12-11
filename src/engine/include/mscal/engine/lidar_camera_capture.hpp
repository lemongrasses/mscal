#pragma once

// Capture session for LiDAR-camera (ADR-0006 principles, ADR-0007 §6): what a static multi-board scene
// offers, shown while it is replayed. Camera side as the run does it: the camera frames the run searches
// (max_detect_frames, spread over the recording), boards with at least 12 corners and a PnP pose within
// max_view_rms_px using the task's intrinsics input, the frame with the most boards. Indicators: boards
// in that frame against the board_planes threshold and the diversity of their camera normals against
// normal_diversity (the task's acceptance settings when a task is given, else the defaults). Both are
// upper bounds: the run counts only boards the LiDAR also sees, which shows only in the run; the
// solver's checks (residual, distance scale, normal agreement) cannot be predicted here. The LiDAR scan
// nearest to a frame is drawn into it under the coarse prior initial_T_cam_lidar (orientation only by
// default). A full indicator means "this aspect meets its check", not that the calibration passed; the
// kind's accuracy is not formally accepted (KI-2, KI-3).

#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/model/records.hpp"

namespace mscal::engine {

class Engine;

struct CameraBoard {
  int id = 0;
  std::vector<std::array<float, 2>> corners;  // image points [px]
  bool posed = false;                         // >= 12 corners within the area of use, PnP within max_view_rms_px
  std::size_t corners_beyond = 0;             // corners beyond the intrinsics' area of use (left out, as the run)
  bool lost_to_area = false;                  // >= 12 corners, but fewer than 12 within the area of use
  double rms_px = 0;
  std::array<double, 3> normal{};             // camera frame, when posed
  double distance_m = 0;                      // board centre, when posed
};

struct LidarCameraFrame {
  std::size_t index = 0;
  std::int64_t timestamp_ns = 0;
  std::string path;            // absolute
  bool searched = false;       // one of the frames the run searches
  std::vector<CameraBoard> boards;
  std::size_t scan = 0;        // nearest LiDAR scan
  double scan_dt_s = 0;        // its time offset from the frame (0 when either has no time)
  std::vector<std::array<float, 3>> lidar_px;  // nearest scan under the prior: u, v [px], range [m]
};

struct LidarCameraCaptureStatus {
  std::size_t frames = 0, searched = 0, searched_seen = 0;
  std::size_t best_frame = 0;        // among the searched frames seen, the one the run would pick so far
  std::size_t boards = 0;            // posed boards in it
  std::size_t boards_detected = 0;   // boards with any corners in it (the run's board_coverage denominator)
  std::size_t required_boards = 3;   // board_planes threshold
  double diversity = 0;              // normal_diversity of the posed boards' camera normals
  double required_diversity = 0.1;   // normal_diversity threshold
  std::size_t best_any_boards = 0;   // most posed boards in any frame seen (searched or not)
  std::size_t best_any_frame = 0;
  bool intrinsics_known = false;
  // Area of use of the intrinsics (benchmark_plan.md addendum 5), as the run binds it: "validated", "validated,
  // narrowed by the task", "declared" (never validated) or "none"; boards in the best searched frame that the
  // area leaves with fewer than 12 corners.
  std::string area_source = "none";
  double area_radius_px = 0;
  bool intrinsics_external = false;
  std::size_t boards_lost_to_area = 0;
  std::size_t scans = 0;
  bool enough = false;               // every searched frame seen, boards and diversity meet their checks
  std::vector<std::string> hints;
};

class LidarCameraCaptureSession {
 public:
  // `camera_stream` / `lidar_stream` of one dataset; `settings` the lidar_camera task settings (target,
  // initial_T_cam_lidar, max_detect_frames, max_view_rms_px, max_range_m); `camera_sensor` and
  // `input_sources` resolve the intrinsics input as a run does (the external parameter set the task
  // names, else the camera's Active intrinsics). `task` (may be null): acceptance thresholds.
  static Result<std::unique_ptr<LidarCameraCaptureSession>> open(Engine& engine, const std::string& dataset_id,
                                                                 const std::string& camera_stream, const std::string& lidar_stream,
                                                                 const model::Json& settings, const std::string& camera_sensor,
                                                                 const std::map<std::string, std::string>& input_sources,
                                                                 const model::Task* task = nullptr);
  ~LidarCameraCaptureSession();

  const std::string& dataset_id() const;
  std::size_t frame_count() const;
  // Detects frame `index` (cached), poses its boards and projects the nearest scan.
  Result<LidarCameraFrame> frame(std::size_t index);
  LidarCameraCaptureStatus status() const;
  // lidar_camera task settings: `base` with the resolved target.
  model::Json task_settings(const model::Json& base = model::Json::object()) const;

 private:
  struct Impl;
  explicit LidarCameraCaptureSession(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};

}  // namespace mscal::engine
