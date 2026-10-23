#pragma once

// Capture session for camera-IMU (ADR-0006 principles, ADR-0007 §6): what a camera + IMU recording
// offers, shown while it is replayed. The camera frames go through the camera capture session (target
// detection as in the intrinsics capture window); the mean angular rate over one frame interval around
// each frame with the target in view (the run averages the gyro between consecutive poses) feeds the
// rotation excitation the camera_imu validator checks: the square roots of the eigenvalues of the
// angular-rate second moment, the smallest against the rotational_excitation threshold (the task's
// acceptance settings when a task is given, else the default). Per-axis rates say which way to rotate
// more. A full indicator means "this aspect meets its check", not that the calibration passed.

#include <array>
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
  bool enough = false;              // weakest direction meets the check, target in view in >= 20 frames
  std::vector<std::string> hints;
};

class CameraImuCaptureSession {
 public:
  // `camera_stream` / `imu_stream` of one dataset; `target` as in the camera_imu task setting.
  static Result<std::unique_ptr<CameraImuCaptureSession>> open(Engine& engine, const std::string& dataset_id,
                                                               const std::string& camera_stream, const std::string& imu_stream,
                                                               const model::Json& target, const model::Task* task = nullptr);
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
