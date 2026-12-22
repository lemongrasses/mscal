#pragma once

// LiDAR odometry for motion-based LiDAR-IMU calibration, independent of the IMU: each scan is
// registered to the previous one by point-to-plane Gauss-Newton on plane cells of a voxel hash.
// The first pass de-skews each scan with the motion of its own pair (constant velocity), which
// lags the sweep by one scan period; further passes (offline) de-skew each sweep along the previous
// pass's trajectory and register again. Each pose is the LiDAR pose at the scan timestamp (start of
// the sweep when per-point times count from it). Scans are read one after another (once per pass);
// nothing is merged in memory.
//
// Convention: T_wl maps LiDAR points into the odometry world frame (the first scan's frame):
// p_w = R_wl p_l + p_wl.

#include <cstddef>
#include <functional>
#include <vector>

#include <opencv2/core.hpp>

namespace mscal::algorithms::lidar_imu {

struct Scan {
  std::vector<cv::Vec3d> points;  // LiDAR frame, as measured (not de-skewed)
  std::vector<float> time_s;      // per point, seconds after the scan timestamp (empty: all 0)
};

struct OdometryParams {
  double min_range_m = 1.0, max_range_m = 60.0;
  double source_voxel_m = 0.25;  // scan points registered (voxel centroids of the de-skewed scan)
  double cell_m = 0.6;           // plane cells of the previous scan
  int min_cell_points = 6;
  double max_planarity = 0.05;   // smallest / largest eigenvalue of a cell (0 = perfect plane)
  double min_spread = 0.05;      // middle / largest eigenvalue (a single scan ring is a line, not a plane)
  int max_iterations = 30;
  double huber_m = 0.05;
  double max_rms_m = 0.08;       // a pair with a larger inlier RMS (or < min_match matched) fails
  double min_match = 0.3;        // fraction of source points with a plane within the final gate
  bool deskew = true;
  int passes = 3;  // with deskew: further passes de-skew each sweep along the previous pass's trajectory
  int map_scans = 10;        // refinement passes register to a local map of this many scans (1 = previous scan)
  double map_voxel_m = 0.1;  // map points: voxel centroids
};

struct ScanPose {
  double t = 0;           // scan timestamp [s]
  cv::Matx33d R_wl = cv::Matx33d::eye();
  cv::Vec3d p_wl{0, 0, 0};
  bool pair_ok = true;    // registration to the previous scan succeeded (true for the first scan)
  double rms_m = 0;       // inlier point-to-plane RMS of that registration
  double matched = 1.0;   // fraction of source points matched
};

// `load(k)` returns scan k (k = 0 .. t.size()-1); `cancelled()` is polled between scans.
// `progress(done, total)` is called after each scan of each pass: every pass reads all scans again, and total counts them all.
// Returns one pose per scan; a failed pair keeps the constant-velocity prediction.
std::vector<ScanPose> run_odometry(const std::vector<double>& t, const std::function<Scan(std::size_t)>& load,
                                   const OdometryParams& params, const std::function<bool()>& cancelled = {},
                                   const std::function<void(std::size_t, std::size_t)>& progress = {});

// Refinement passes only (`passes` of them), starting from a given trajectory (one pose per scan):
// each sweep de-skewed along the current trajectory, registered to the local map.
std::vector<ScanPose> refine_odometry(const std::vector<double>& t, const std::function<Scan(std::size_t)>& load,
                                      const OdometryParams& params, std::vector<ScanPose> initial, int passes,
                                      const std::function<bool()>& cancelled = {});

cv::Matx33d exp_so3(const cv::Vec3d& w);
cv::Vec3d log_so3(const cv::Matx33d& R);

}  // namespace mscal::algorithms::lidar_imu
