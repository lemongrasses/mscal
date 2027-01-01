#pragma once

// LiDAR odometry for motion-based LiDAR-IMU calibration, independent of the IMU: each scan is
// registered to the previous one by point-to-plane Gauss-Newton on plane cells of a voxel hash.
// The first pass de-skews each scan with the motion of its own pair (constant velocity), which
// lags the sweep by one scan period; further passes (offline) de-skew each sweep along the previous
// pass's trajectory and register again. Two ways to do the further passes (`OdometryMap`):
//
// Surroundings (since 1.4.0, on trial; KI-52). One pass against a map that grows with every scan it has placed,
//   then two against the map of all scans before and after, as far as the path is not longer than
//   `map_reach_m`. Cells are split until they are flat, so none lies across an edge. Between two poses the
//   motion follows a curve through the poses around it. Each pose is the one in the MIDDLE of its sweep
//   (ScanPose::t says when): an error in the assumed motion then moves the two halves of the sweep in
//   opposite ways and hardly the pose. Up to nine scans say where the middle is, before the first pass.
//   The thinned scans within the reach are kept in memory, about 0.2 MB each with 128 lines,
//   so `map_reach_scans` bounds the memory.
// LastScans (the usual way). `passes` - 1 passes, each scan against the `map_scans`
//   scans before it; straight lines between the poses. Each pose is the one at the scan timestamp (start of
//   the sweep when per-point times count from it). Scans are read one after another, once per pass.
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

enum class OdometryMap { LastScans, Surroundings };

struct OdometryParams {
  OdometryMap map = OdometryMap::LastScans;
  double min_range_m = 1.0, max_range_m = 60.0;
  // The first pass, and LastScans throughout.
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
  // LastScans only.
  int passes = 3;  // with deskew: further passes de-skew each sweep along the previous pass's trajectory
  int map_scans = 10;        // refinement passes register to a local map of this many scans (1 = previous scan)
  double map_voxel_m = 0.1;  // map points: voxel centroids
  // Surroundings only.
  double map_reach_m = 100;    // a scan is matched with those up to this length of path before and after it: a room as a whole, but
                               // not a place that a vehicle comes back to after a long drive, where the path has drifted
  std::size_t map_reach_scans = 1500;  // and at most so many scans before and after it: a rig that stays in a room never leaves it behind
  double flat_cell_m = 0.8;    // largest plane cell; one that is not flat is split in two along each side,
  int flat_levels = 3;         // down to this many sizes
  double flat_m = 0.035;       // flat: standard deviation of its points across the plane (range noise and the path's own errors)
  int flat_points = 10;        // points that a cell needs
  double flat_voxel_m = 0.1;   // scan and map points: voxel centroids
  double flat_gate_m = 0.15;   // a point farther from its plane is left out
};

struct ScanPose {
  double t = 0;           // time of the pose [s]: LastScans the scan timestamp, Surroundings the middle of the sweep
  cv::Matx33d R_wl = cv::Matx33d::eye();
  cv::Vec3d p_wl{0, 0, 0};
  // LastScans: the scan was registered to the ones before it; false: the step to this pose is bad (true for the first scan).
  // Surroundings: every pass against a map could place it; false: the pose itself is bad, so are the steps to it and from it.
  bool pair_ok = true;
  double rms_m = 0;       // inlier point-to-plane RMS of that registration
  double matched = 1.0;   // fraction of source points matched
};

// `load(k)` returns scan k (k = 0 .. t.size()-1); `cancelled()` is polled between scans.
// `progress(done, total)` is called after each scan of each pass: every pass reads all scans again, and total counts them all.
// Returns one pose per scan; a failed pair keeps the constant-velocity prediction.
std::vector<ScanPose> run_odometry(const std::vector<double>& t, const std::function<Scan(std::size_t)>& load,
                                   const OdometryParams& params, const std::function<bool()>& cancelled = {},
                                   const std::function<void(std::size_t, std::size_t)>& progress = {});

// LastScans' refinement passes only (`passes` of them), starting from a given trajectory (one pose per scan):
// each sweep de-skewed along the current trajectory, registered to the local map.
std::vector<ScanPose> refine_odometry(const std::vector<double>& t, const std::function<Scan(std::size_t)>& load,
                                      const OdometryParams& params, std::vector<ScanPose> initial, int passes,
                                      const std::function<bool()>& cancelled = {});

cv::Matx33d exp_so3(const cv::Vec3d& w);
cv::Vec3d log_so3(const cv::Matx33d& R);

}  // namespace mscal::algorithms::lidar_imu
