#pragma once

// Capture session for IMU noise (ADR-0006 principles, ADR-0007 §6): what the IMU recording offers for
// Allan variance, shown while it is replayed (and, later, while it is recorded). The recording is
// summarised in 1 s windows; a window is "at rest" when its accelerometer magnitude stays within the
// static_gravity_deviation threshold of the recording's median and its gyro and accelerometer spread
// stays near the recording's quietest level (the sensor's own noise). Indicators use the thresholds of
// the existing checks (the task's acceptance settings when a task is given, else the defaults): the
// duration_s check for the length, rate_jitter for the timing. A full indicator means "this aspect meets
// its check", not that the calibration passed.

#include <memory>
#include <string>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/model/records.hpp"

namespace mscal::engine {

class Engine;

struct ImuWindow {
  double t0_s = 0, t1_s = 0;   // relative to the first sample
  double gyro_spread = 0;      // max over axes of the std of the angular rate [rad/s]
  double accel_spread = 0;     // std of |a| [m/s^2]
  double accel_offset = 0;     // |mean |a| - median |a|| [m/s^2]
  bool lossy = false;          // samples are missing in it, so the noise cannot be measured over it
  bool still = false;          // at rest (says nothing about losses)
};

struct ImuCaptureStatus {
  double position_s = 0;          // replayed up to here
  double length_s = 0;            // recording length
  double required_s = 7200;       // duration_s check threshold
  double still_s = 0;             // time at rest so far
  double lossy_s = 0;             // time in windows with missing samples so far
  double longest_still_s = 0;     // longest segment at rest and without missing samples so far
  double longest_start_s = 0, longest_end_s = 0;
  double rate_hz = 0;
  double jitter_ratio = 0;        // max |dt - mean dt| / mean dt (the rate_jitter check value)
  double jitter_limit = 0.2;      // rate_jitter check threshold
  double gravity_m_s2 = 0;        // median |a|
  double gravity_limit_m_s2 = 0.3;  // static_gravity_deviation threshold
  bool enough = false;            // the longest segment at rest meets the duration check
  std::vector<std::string> hints;
};

class ImuCaptureSession {
 public:
  // Replay of `stream` of a dataset (empty: the first IMU stream). `task` (may be null): acceptance
  // thresholds to use instead of the check defaults.
  static Result<std::unique_ptr<ImuCaptureSession>> open(Engine& engine, const std::string& dataset_id,
                                                         const std::string& stream, const model::Task* task = nullptr);
  ~ImuCaptureSession();

  const std::string& dataset_id() const;
  const std::string& stream() const;
  double length_s() const;
  const std::vector<ImuWindow>& windows() const;
  // Indicators over the recording up to `up_to_s` (the replay position; the whole recording by default).
  ImuCaptureStatus status(double up_to_s = 1e18) const;
  // imu_noise task settings: the stream and the longest segment at rest (start_s, end_s).
  model::Json task_settings(const model::Json& base = model::Json::object()) const;

 private:
  struct Impl;
  explicit ImuCaptureSession(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};

}  // namespace mscal::engine
