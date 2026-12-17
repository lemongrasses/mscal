#pragma once

// Capture session for camera-IMU (ADR-0006 principles, ADR-0007 §6): what a camera + IMU recording
// offers, shown while it is replayed. The camera frames go through the camera capture session (target
// detection as in the intrinsics capture window); the mean angular rate over one frame interval around
// each frame with the target in view (the run averages the gyro between consecutive poses) feeds the
// rotation excitation the camera_imu validator checks: the square roots of the eigenvalues of the
// angular-rate second moment, the smallest against the rotational_excitation threshold (the task's
// acceptance settings when a task is given, else the default). Per-axis rates say which way to rotate
// more. A full indicator means "this aspect meets its check", not that the calibration passed.
//
// Area of use (benchmark_plan.md addendum 3): as the run, a frame counts only when at least 12 of its corners
// lie within the validated area of use of the camera's Active intrinsics (narrowed by the task's
// intrinsics_area_px); with external intrinsics or none adopted the area is "declared" or "none" and the
// camera-IMU result cannot be formally validated, which the hints say.

#include <array>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/engine/capture.hpp"
#include "mscal/model/records.hpp"

namespace mscal::engine {

class Engine;

struct CameraImuCaptureStatus {
  std::size_t frames_seen = 0;      // frames looked at so far
  std::size_t frames_detected = 0;  // of which with the target
  std::array<double, 3> rate_rms{};  // RMS angular rate per IMU axis while the target is in view [rad/s]
  std::array<double, 3> excitation{};  // sqrt eigenvalues of E[w w^T], smallest first [rad/s]
  double required_rad_s = 0.2;      // rotational_excitation threshold
  double accel_dynamic_rms = 0;     // RMS of |a| - median |a| while in view [m/s^2] (translation, information)
  double overlap_s = 0;             // time span where camera frames and IMU samples overlap
  bool clocks_known = true;         // the IMU format carries absolute times
  bool enough = false;              // weakest direction and IMU gaps meet what the run asks, target in view in >= 20 frames
  // As the imu_support check counts, with the frame interval around each frame in view as the pair: an estimate, because
  // the run pairs consecutive posed frames and knows the time shift. Motion across an IMU gap counts towards no rate.
  std::size_t imu_pairs = 0, imu_pairs_with_gap = 0;
  double imu_support = 0;           // share of the pairs without a gap; 0 before the first
  double required_support = 0.5;    // imu_support threshold
  // The lever arm needs IMU data without a gap over two of its windows (1 s) in a row, so short gaps that come often can
  // leave it nothing although most pairs are whole: the same count over the stretch that ends at each frame in view.
  std::size_t imu_stretches = 0, imu_stretches_with_gap = 0;
  bool stretches_enough = true;     // no gap at all, or >= 20 stretches without one (the run needs 20)
  std::vector<std::string> hints;
  // Area of use of the intrinsics the run will bind ("validated", "validated, narrowed by the task",
  // "declared", "none"); frames_in_area: frames with the target keeping >= 12 corners inside it (the frames the
  // run poses); with source "none" every frame with the target.
  std::string area_source = "none";
  double area_radius_px = 0;
  std::array<double, 2> area_centre_px{};  // principal point of the intrinsics the run will bind (else the image centre)
  bool intrinsics_stale = false;  // the Active intrinsics are no longer valid (their reasons in the status)
  bool intrinsics_adopted = false;  // an Active camera_intrinsics result exists for the camera
  bool intrinsics_external = false;  // the task binds external intrinsics
  std::size_t frames_in_area = 0;
  std::size_t corners_in_area = 0, corners_beyond = 0;
};

struct CameraImuReviewOptions {
  // As the camera_imu task will have them; a given task's values are used when these are left empty / 0.
  std::map<std::string, std::string> input_sources;  // input name -> external parameter set id
  double intrinsics_area_px = 0;
};

class CameraImuCaptureSession {
 public:
  // `camera_stream` / `imu_stream` of one dataset; `target` as in the camera_imu task setting.
  static Result<std::unique_ptr<CameraImuCaptureSession>> open(Engine& engine, const std::string& dataset_id,
                                                               const std::string& camera_stream, const std::string& imu_stream,
                                                               const model::Json& target, const model::Task* task = nullptr,
                                                               const CameraImuReviewOptions& options = {});
  // A session without a dataset (ADR-0008): camera frames and IMU samples are pushed as a live source delivers them,
  // all on the host receive clock, and status() is computed by the same code as for a recording. `camera_sensor`:
  // the workspace sensor whose Active intrinsics give the area of use. Not thread-safe: push and status from one
  // thread (or under one lock).
  static Result<std::unique_ptr<CameraImuCaptureSession>> live(Engine& engine, const std::string& camera_sensor,
                                                               const model::Json& target, const model::Task* task = nullptr,
                                                               const CameraImuReviewOptions& options = {});
  void push_imu(const devices::ImuSample& sample);
  // The interval between the camera's frames [s], also when only some of them are pushed (default 0.05).
  void set_frame_interval(double seconds);
  Result<CaptureFrame> push_frame(const devices::ImageSample& image, const std::string& stated = "");
  ~CameraImuCaptureSession();

  CaptureSession& camera();
  std::size_t frame_count() const;
  // Detects frame `index` (cached) and adds the IMU samples around it when the target is in view.
  Result<CaptureFrame> frame(std::size_t index);
  // Indicators over the frames looked at so far.
  CameraImuCaptureStatus status() const;
  // camera_imu task settings: the resolved target; other keys from `base`.
  model::Json task_settings(const model::Json& base = model::Json::object()) const;

 private:
  struct Impl;
  explicit CameraImuCaptureSession(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};

}  // namespace mscal::engine
