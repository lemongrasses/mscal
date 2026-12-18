#pragma once

// Capture session for LiDAR-IMU (ADR-0006 principles, ADR-0007 §6): what a LiDAR + IMU recording offers,
// shown while it is replayed. The indicators are the IMU statistics the lidar_imu checks use, computed as
// the run computes them but before any LiDAR odometry: the rotation excitation from the mean angular rate
// between consecutive scans (the run uses the registered pairs and removes the gyro bias), and the
// angular-acceleration excitation from gyro means over 0.05 s windows (the run uses the whole IMU stream;
// so does the status at the last scan). Thresholds are those of the rotational_excitation and
// angular_acceleration_excitation checks (the task's acceptance settings when a task is given, else the
// defaults); the scan count against the run's minimum of 50 scan pairs. Whether the odometry registers
// the scans (structure in view) shows only in the run. A full indicator means "this aspect meets its
// check", not that the calibration passed; the kind's accuracy is not formally accepted (KI-4).

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/model/records.hpp"

namespace mscal::engine {

class Engine;

struct LidarScanView {
  std::int64_t timestamp_ns = 0;
  std::vector<std::array<float, 3>> points;  // LiDAR frame [m], within the task's range limits
  std::size_t points_total = 0;              // before the range limits
};

struct LidarImuCaptureStatus {
  std::size_t scan_index = 0, scans = 0;     // replayed up to scan_index (inclusive) of `scans`
  double position_s = 0, length_s = 0;       // after the first scan
  double scan_rate_hz = 0;
  std::size_t pairs = 0;                     // consecutive scan pairs the IMU covers, so far
  std::size_t required_pairs = 50;           // the run needs 50 registered pairs
  std::size_t gap_pairs = 0;                 // pairs the run would leave out: an IMU gap within, so far
  double required_support = 0.5;             // imu_support threshold (share of pairs without a gap)
  std::array<double, 3> rate_rms{};          // RMS of the mean rate between scans per IMU axis [rad/s]
  std::array<double, 3> excitation{};        // sqrt eigenvalues of its second moment, smallest first [rad/s]
  double required_rad_s = 0.2;               // rotational_excitation threshold
  std::array<double, 3> angular_acceleration{};  // smallest first [rad/s^2]
  double required_rad_s2 = 0.2;              // angular_acceleration_excitation threshold
  double overlap_s = 0;                      // time span where scans and IMU samples overlap
  bool clocks_known = true;                  // IMU and scans carry absolute times
  bool enough = false;                       // the excitations, pair count and IMU support meet their checks
  std::vector<std::string> hints;
};

class LidarImuCaptureSession {
 public:
  // `lidar_stream` / `imu_stream` of one dataset. `settings`: the lidar_imu task settings the task will
  // get (max_scans, min_range_m, max_range_m are honoured as the run honours them). `task` (may be null):
  // acceptance thresholds to use instead of the check defaults.
  static Result<std::unique_ptr<LidarImuCaptureSession>> open(Engine& engine, const std::string& dataset_id,
                                                              const std::string& lidar_stream, const std::string& imu_stream,
                                                              const model::Json& settings = model::Json::object(),
                                                              const model::Task* task = nullptr);
  // A session without a dataset (ADR-0008, the simple page): scan times and gyro samples are pushed as a source delivers
  // them, on one clock; status() gives the same indicators over everything pushed so far, as at the last scan of a
  // recording. scan() has nothing to load.
  static Result<std::unique_ptr<LidarImuCaptureSession>> live(Engine& engine);
  void push_scan(std::int64_t timestamp_ns);
  void push_gyro(std::int64_t timestamp_ns, const std::array<double, 3>& rate);
  LidarImuCaptureStatus status() const;  // live: over all that was pushed
  ~LidarImuCaptureSession();

  const std::string& dataset_id() const;
  std::size_t scan_count() const;
  // Loads scan `index` for display (not cached).
  Result<LidarScanView> scan(std::size_t index) const;
  // Indicators over the recording up to scan `index` (the whole recording at the last scan).
  LidarImuCaptureStatus status(std::size_t index) const;

 private:
  struct Impl;
  explicit LidarImuCaptureSession(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};

}  // namespace mscal::engine
