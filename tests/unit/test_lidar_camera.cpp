// LiDAR-camera plane geometry: known-answer tests on synthetic points.

#include <gtest/gtest.h>

#include <random>

#include <opencv2/calib3d.hpp>

#include "lidar_camera/planes.hpp"

namespace mscal::algorithms::lidar_camera {
namespace {

cv::Matx33d rot(const cv::Vec3d& w) {
  cv::Matx33d R;
  cv::Rodrigues(w, R);
  return R;
}

// Points on a w x h patch of the plane through `centre` with normal `n` (grid spacing `step`).
std::vector<cv::Vec3d> patch(const cv::Vec3d& centre, cv::Vec3d n, double w, double h, double step, double noise,
                             std::mt19937& rng) {
  n /= cv::norm(n);
  cv::Vec3d u = std::abs(n[0]) < 0.9 ? cv::Vec3d(1, 0, 0) : cv::Vec3d(0, 1, 0);
  u -= u.dot(n) * n;
  u /= cv::norm(u);
  const cv::Vec3d v = n.cross(u);
  std::normal_distribution<double> e(0.0, noise);
  std::vector<cv::Vec3d> out;
  for (double a = -w / 2; a <= w / 2; a += step) {
    for (double b = -h / 2; b <= h / 2; b += step) out.push_back(centre + a * u + b * v + e(rng) * n);
  }
  return out;
}

// Ground truth used by several tests: x_cam = R x_lidar + t.
const Pose kTruth{rot({0.02, -0.03, 0.01}) * cv::Matx33d(0, -1, 0, 0, 0, -1, 1, 0, 0), {0.06, -0.08, -0.27}};

// Board planes in the camera frame (centre, normal pointing back at the camera).
struct CamBoard {
  cv::Vec3d centre, normal;
};
const std::vector<CamBoard> kBoards = {
    {{-1.5, 0.2, 3.0}, {0.5, 0.0, -0.87}}, {{0.0, 0.5, 2.6}, {0.0, -0.45, -0.9}}, {{1.4, 0.3, 3.2}, {-0.45, 0.0, -0.9}},
    {{0.3, -0.8, 6.5}, {0.1, 0.1, -0.99}},  {{-0.6, 1.0, 3.4}, {0.15, -0.6, -0.78}}, {{1.0, -0.2, 4.0}, {-0.2, 0.3, -0.93}},
};

std::vector<PlaneGroup> board_groups(double noise, unsigned seed, double distance_scale = 1.0) {
  std::mt19937 rng(seed);
  std::vector<PlaneGroup> groups;
  for (const auto& b : kBoards) {
    PlaneGroup g;
    const cv::Vec3d n = b.normal / cv::norm(b.normal);
    // The camera's plane, optionally with its distance mis-scaled (e.g. a wrong square size).
    g.cam_plane = oriented(n, -n.dot(b.centre) / distance_scale);
    for (const auto& pc : patch(b.centre, n, 0.6, 0.45, 0.03, noise, rng)) {
      g.lidar_points.push_back(kTruth.R.t() * (pc - kTruth.t));
    }
    groups.push_back(std::move(g));
  }
  return groups;
}

TEST(LidarCameraPlanes, FitAndTransformPlane) {
  std::mt19937 rng(1);
  const auto pts = patch({0.5, -0.2, 4.0}, {0.2, 0.1, -1.0}, 1.0, 1.0, 0.05, 0.0, rng);
  double rms = 1;
  const Plane p = fit_plane(pts, &rms);
  EXPECT_LT(rms, 1e-9);
  EXPECT_GT(p.d, 0);
  for (const auto& q : pts) EXPECT_NEAR(p.n.dot(q) + p.d, 0.0, 1e-9);
  // A camera plane moved into the LiDAR frame contains the transformed points.
  const Plane l = to_lidar(p, kTruth.R, kTruth.t);
  for (const auto& q : pts) EXPECT_NEAR(l.n.dot(kTruth.R.t() * (q - kTruth.t)) + l.d, 0.0, 1e-9);
}

TEST(LidarCameraPlanes, AlignPlanesRecoversPoseExactly) {
  std::vector<std::pair<Plane, Plane>> pairs;
  for (const auto& b : kBoards) {
    const cv::Vec3d n = b.normal / cv::norm(b.normal);
    const Plane cam = oriented(n, -n.dot(b.centre));
    pairs.push_back({cam, to_lidar(cam, kTruth.R, kTruth.t)});
  }
  const Pose p = align_planes(pairs, {0, 0, 0}, 1e-9);
  EXPECT_LT(rotation_angle_deg(p.R, kTruth.R), 1e-6);
  EXPECT_LT(cv::norm(p.t - kTruth.t), 1e-6);
}

TEST(LidarCameraPlanes, PointToPlaneRefinementFromPerturbedStart) {
  const auto groups = board_groups(0.01, 3);
  Pose start = kTruth;
  start.R = rot({0.06, -0.05, 0.04}) * start.R;  // ~5 deg
  start.t += cv::Vec3d(0.15, -0.1, 0.12);
  const auto r = refine_point_to_plane(groups, start);
  ASSERT_TRUE(r.ok);
  EXPECT_LT(rotation_angle_deg(r.pose.R, kTruth.R), 0.15);
  EXPECT_LT(cv::norm(r.pose.t - kTruth.t), 0.01);
  EXPECT_NEAR(r.rms, 0.01, 0.002);  // ~ the injected noise
  // The reported uncertainty is consistent with the actual error (synthetic, independent noise).
  EXPECT_LT(cv::norm(r.pose.t - kTruth.t), 5 * std::sqrt(r.covariance(3, 3) + r.covariance(4, 4) + r.covariance(5, 5)));
  EXPECT_NEAR(r.scale, 1.0, 1e-12);  // not estimated
}

TEST(LidarCameraPlanes, DistanceScaleIsRecovered) {
  const auto groups = board_groups(0.005, 4, 0.98);  // camera distances 2% too long
  const auto rigid = refine_point_to_plane(groups, kTruth);
  const auto scaled = refine_point_to_plane(groups, kTruth, 50, true);
  ASSERT_TRUE(scaled.ok);
  EXPECT_NEAR(scaled.scale, 0.98, 0.002);
  EXPECT_LT(scaled.rms, rigid.rms);
  EXPECT_LT(rotation_angle_deg(scaled.pose.R, kTruth.R), 0.2);  // scale, translation and rotation are coupled
}

// rotation_from = board_normals: rotation from the boards' LiDAR normals, then t and s in closed form.
TEST(LidarCameraPlanes, SolveFromNormalsIsExactWithoutNoise) {
  const auto groups = board_groups(0.0, 5, 0.98);
  Pose start = kTruth;
  start.R = rot({0.03, -0.02, 0.02}) * start.R;  // ~2 deg: only orients the LiDAR normals
  start.t += cv::Vec3d(0.1, -0.1, 0.1);           // not used
  const auto r = solve_from_normals(groups, start, 30, true);
  ASSERT_TRUE(r.ok);
  EXPECT_LT(rotation_angle_deg(r.pose.R, kTruth.R), 1e-6);
  EXPECT_LT(cv::norm(r.pose.t - kTruth.t), 1e-9);
  EXPECT_NEAR(r.scale, 0.98, 1e-9);
  EXPECT_LT(r.rms, 1e-9);
  const auto rigid = solve_from_normals(board_groups(0.0, 5), start, 30, false);
  ASSERT_TRUE(rigid.ok);
  EXPECT_LT(cv::norm(rigid.pose.t - kTruth.t), 1e-9);
  EXPECT_NEAR(rigid.scale, 1.0, 1e-12);  // not estimated
}

// Board outline: a 0.7 x 0.5 m board (inner corners 0.5 x 0.3 m, 10 cm border all round) tilted
// 4 m in front of the camera, a wall 1 m behind it; LiDAR points on a 1 cm grid.
TEST(LidarCameraPlanes, BoardOutlineMeasuresInPlaneOffset) {
  const cv::Matx33d Rb = rot({0.3, -0.4, 0.1});
  const cv::Vec3d tb(-0.3, 0.2, 4.0);
  const cv::Vec2d lo(0, 0), hi(0.5, 0.3);
  const cv::Vec3d n(Rb(0, 2), Rb(1, 2), Rb(2, 2));
  const Plane cam = oriented(n, -n.dot(tb));
  const auto to_lidar_pt = [](const cv::Vec3d& pc) { return kTruth.R.t() * (pc - kTruth.t); };
  std::vector<cv::Vec3d> board, wall;
  for (double x = -0.1; x <= 0.6 + 1e-9; x += 0.01) {
    for (double y = -0.1; y <= 0.4 + 1e-9; y += 0.01) board.push_back(to_lidar_pt(Rb * cv::Vec3d(x, y, 0) + tb));
  }
  for (double x = -3; x <= 3; x += 0.02) {
    for (double y = -2; y <= 2; y += 0.02) wall.push_back(to_lidar_pt({x, y, 5.5}));
  }
  std::vector<cv::Vec3d> scene = board;
  scene.insert(scene.end(), wall.begin(), wall.end());

  const auto exact = board_outline(Rb, tb, lo, hi, cam, 1.0, scene, kTruth, 30);
  ASSERT_TRUE(exact.ok);
  EXPECT_LT(cv::norm(exact.offset), 0.005);

  // The extrinsic shifted 4 cm along the board's x axis: the outline moves by that shift.
  Pose shifted = kTruth;
  const cv::Vec3d along(Rb(0, 0), Rb(1, 0), Rb(2, 0));
  shifted.t += 0.04 * along;
  const auto moved = board_outline(Rb, tb, lo, hi, cam, 1.0, scene, shifted, 30);
  ASSERT_TRUE(moved.ok);
  EXPECT_NEAR(moved.offset.dot(along), 0.04, 0.005);
  EXPECT_LT(cv::norm(moved.offset - moved.offset.dot(along) * along), 0.005);

  // A board flush with a wall has no outline in the LiDAR data.
  std::vector<cv::Vec3d> flush = board;
  for (double x = -1.5; x <= 2.0; x += 0.01) {
    for (double y = -1.5; y <= 1.8; y += 0.01) flush.push_back(to_lidar_pt(Rb * cv::Vec3d(x, y, 0) + tb));
  }
  EXPECT_FALSE(board_outline(Rb, tb, lo, hi, cam, 1.0, flush, kTruth, 30).ok);
}

TEST(LidarCameraPlanes, NormalDiversity) {
  EXPECT_NEAR(normal_diversity({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}), 1.0 / std::sqrt(3.0), 1e-9);
  EXPECT_NEAR(normal_diversity({{1, 0, 0}, {0, 1, 0}, {0.7071, 0.7071, 0}}), 0.0, 1e-6);  // all in one plane
}

TEST(LidarCameraPlanes, SegmentationSeparatesBoardFromWall) {
  std::mt19937 rng(5);
  std::vector<cv::Vec3d> pts = patch({0, 0, 6}, {0, 0, -1}, 6, 3, 0.03, 0.01, rng);         // wall
  const auto floor = patch({0, 1.5, 3.5}, {0, -1, 0}, 6, 5, 0.04, 0.01, rng);               // floor
  const auto board = patch({-0.5, 0.2, 3.0}, {0.4, -0.3, -0.87}, 0.7, 0.5, 0.02, 0.01, rng);  // free-standing
  pts.insert(pts.end(), floor.begin(), floor.end());
  pts.insert(pts.end(), board.begin(), board.end());
  const auto segs = segment_planes(voxel_downsample(pts, 0.03), SegmentParams{});
  ASSERT_GE(segs.size(), 3u);
  const cv::Vec3d n = cv::Vec3d(0.4, -0.3, -0.87) / cv::norm(cv::Vec3d(0.4, -0.3, -0.87));
  const Plane truth = oriented(n, -n.dot(cv::Vec3d(-0.5, 0.2, 3.0)));
  bool found = false;
  for (const auto& s : segs) {
    if (s.plane.n.dot(truth.n) > std::cos(2.0 * CV_PI / 180) && std::abs(s.plane.d - truth.d) < 0.02 && s.points.size() > 100) {
      found = true;
    }
  }
  EXPECT_TRUE(found) << "free-standing board not segmented on its own";
}

}  // namespace
}  // namespace mscal::algorithms::lidar_camera
