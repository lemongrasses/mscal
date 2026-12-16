#pragma once

// Plane geometry for target-based LiDAR-camera calibration: plane fitting, region-growing plane
// segmentation of a point cloud, closed-form plane-to-plane alignment and point-to-plane
// refinement. Convention: x_cam = R * x_lidar + t (KITTI velo_to_cam).

#include <cstddef>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>

namespace mscal::algorithms::lidar_camera {

// n . x + d = 0, |n| = 1, d >= 0 (the sensor origin is on the side n points to).
struct Plane {
  cv::Vec3d n{0, 0, 1};
  double d = 0;
};
Plane oriented(cv::Vec3d n, double d);
// Least-squares plane; `rms` (optional) is the point-to-plane RMS and `normal_sigma_deg`
// (optional) the approximate standard deviation of the fitted normal (rms over the in-plane spread).
Plane fit_plane(const std::vector<cv::Vec3d>& pts, double* rms = nullptr, double* normal_sigma_deg = nullptr);
// fit_plane with up to three trimming passes (points beyond 2.5 RMS dropped) while more than
// `min_points` remain; `used` (optional) receives the number of points in the final fit.
Plane fit_plane_trimmed(std::vector<cv::Vec3d> pts, std::size_t min_points, double* rms = nullptr,
                        double* normal_sigma_deg = nullptr, std::size_t* used = nullptr);
// The camera-frame plane expressed in the LiDAR frame for pose (R, t).
Plane to_lidar(const Plane& cam, const cv::Matx33d& R, const cv::Vec3d& t);

// Centroid of the points in each occupied voxel.
std::vector<cv::Vec3d> voxel_downsample(const std::vector<cv::Vec3d>& pts, double voxel);

struct Segment {
  Plane plane;
  double rms = 0;
  std::vector<cv::Vec3d> points;
};
struct SegmentParams {
  double radius = 0.12;         // neighbourhood for normals and growth [m]
  double max_angle_deg = 8.0;   // normal deviation from the region's plane
  double max_offset = 0.04;     // distance from the region's plane [m]
  double max_curvature = 0.02;  // seeds: smallest-eigenvalue fraction
  std::size_t min_points = 30;
};
std::vector<Segment> segment_planes(const std::vector<cv::Vec3d>& pts, const SegmentParams& params);

struct Pose {
  cv::Matx33d R = cv::Matx33d::eye();
  cv::Vec3d t{0, 0, 0};
};

// Rotation from the normals (Kabsch), translation from n_c . t = d_l - d_c by least squares,
// regularised towards `t_prior` with weight `lambda` (keeps unconstrained directions).
// Pairs are (camera-frame plane, LiDAR-frame plane).
Pose align_planes(const std::vector<std::pair<Plane, Plane>>& pairs, const cv::Vec3d& t_prior, double lambda);

struct PlaneGroup {
  Plane cam_plane;
  std::vector<cv::Vec3d> lidar_points;
  double weight = 1.0;  // per-point weight in the refinement (e.g. 1/points for equal boards)
};
struct RefineResult {
  bool ok = false;
  Pose pose;
  double scale = 1.0;       // camera distance scale s (estimated only on request)
  double rms = 0;           // point-to-plane RMS [m]
  std::size_t points = 0;
  cv::Matx66d covariance;   // (rotation [rad], translation [m]), scaled by the residual variance
};
// Levenberg-Marquardt on sum (n_c . (R p + t) + s d_c)^2 over all groups, s = 1 unless
// `estimate_scale`. A fitted s far from 1 means camera board distances and LiDAR ranges disagree
// in scale (wrong square size or focal length, or a LiDAR range bias), which no rigid T absorbs.
RefineResult refine_point_to_plane(const std::vector<PlaneGroup>& groups, const Pose& init, int max_iterations = 50,
                                   bool estimate_scale = false, double init_scale = 1.0);
double point_to_plane_rms(const std::vector<PlaneGroup>& groups, const Pose& pose, double scale = 1.0);

// Rotation R minimising sum |R a - b|^2 over pairs (a, b) of unit vectors, every pair equally.
cv::Matx33d rotation_from_normals(const std::vector<std::pair<cv::Vec3d, cv::Vec3d>>& pairs);
// Two steps: R from each group's own LiDAR plane normal (fit_plane_trimmed, oriented by init.R)
// against its camera normal, every board equally; then, with R fixed, translation [and distance
// scale] in closed form from the point-to-plane residuals n_c . (R p + t) + s d_c (group weights).
// The point-to-plane terms then decide only t and s, so they cannot trade rotation for translation.
// Covariance and RMS as for refine_point_to_plane at the result.
RefineResult solve_from_normals(const std::vector<PlaneGroup>& groups, const Pose& init, std::size_t min_points,
                                bool estimate_scale);

// Board outline: the board's own LiDAR points, from a generous window (camera plane +- 0.25 m,
// inner-corner rectangle + 0.5 m) kept by a trimmed plane fit in the LiDAR frame, are mapped by
// `pose` into board coordinates (board -> camera: Rb, tb; inner corners in [lo, hi]); the midpoint
// of their extent (0.5 / 99.5 percentiles) minus the centre of the corner grid is the board's
// in-plane offset, returned in the camera frame. Not ok when the points reach the window edge (a
// board flush with a wall cannot be outlined) or too few remain. Assumes borders of equal width on
// opposite sides. Uses no plane distances, but cannot see a rotation/translation trade-off that
// leaves the boards in place (all boards at one depth).
struct OutlineResult {
  bool ok = false;
  cv::Vec3d offset{0, 0, 0};
  std::size_t points = 0;
};
OutlineResult board_outline(const cv::Matx33d& Rb, const cv::Vec3d& tb, const cv::Vec2d& lo, const cv::Vec2d& hi,
                            const Plane& cam_plane, double scale, const std::vector<cv::Vec3d>& lidar, const Pose& pose,
                            std::size_t min_points);

// sqrt of the smallest eigenvalue of mean(n n^T) over unit normals: 0 when all normals lie in
// one plane (a translation direction is unobservable), 1/sqrt(3) for three orthogonal ones.
// KI-2 translation sensitivity of a board layout (Advisory information only, requirement 4.12.13).
// Linearised: if every board's plane distance were independently wrong by one metre, the fitted
// translation would move by `translation` metres (the boards' contributions added in quadrature).
// A property of the layout's geometry, not of this result's error: it says how strongly plane-distance
// errors of any origin are turned into translation, not how large those errors are.
//
// H is the 7-parameter (rotation, translation, distance scale) normal matrix at `R`, every board
// weighted equally (its points averaged), as `scripts/kitti/ki2_layouts.py` builds it; the gain of
// board k is pinv(H) times that board's mean Jacobian row. Defined for the point-to-plane estimator
// with equal board weights and a free scale, which is what KI-2 measured; `ok` is false for fewer than
// two boards, a board without points, or a non-finite result.
struct GainResult {
  bool ok = false;
  double translation = 0;  // m of translation per m of independent plane-distance offset per board
  double dt_y = 0;         // its vertical (camera y) component alone
  double condition = 0;    // largest / smallest retained singular value of H
};
GainResult translation_gain(const std::vector<PlaneGroup>& groups, const cv::Matx33d& R);

double normal_diversity(const std::vector<cv::Vec3d>& normals);
double rotation_angle_deg(const cv::Matx33d& a, const cv::Matx33d& b);

}  // namespace mscal::algorithms::lidar_camera
