// Known-answer tests for the camera intrinsics solver (synthetic evidence).

#include <gtest/gtest.h>

#include <random>

#include "camera_intrinsics/camera_intrinsics.hpp"
#include "synthetic.hpp"

namespace mscal::algorithms::camera_intrinsics {
namespace {

std::vector<View> synthetic_views(const CameraModel& gt, int n, double noise_px, unsigned seed) {
  const int rows = 6, cols = 9;
  const double sq = 0.03;
  std::vector<cv::Point3f> obj;
  std::vector<int> ids;
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      obj.emplace_back(static_cast<float>(c * sq), static_cast<float>(r * sq), 0.f);
      ids.push_back(r * cols + c);
    }
  }
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.0, noise_px);
  std::vector<View> views;
  for (const auto& pose : testing::random_poses(n, (cols - 1) * sq, (rows - 1) * sq, seed)) {
    View v;
    v.ids = ids;
    v.object_points = obj;
    for (auto p : project(gt, obj, pose.rvec, pose.tvec)) {
      p.x += static_cast<float>(noise(rng));
      p.y += static_cast<float>(noise(rng));
      v.image_points.push_back(p);
    }
    views.push_back(std::move(v));
  }
  return views;
}

TEST(CameraIntrinsics, RecoversPinholeRadtan) {
  CameraModel gt;
  gt.model = "pinhole-radtan";
  gt.width = 752;
  gt.height = 480;
  gt.fx = 458.0;
  gt.fy = 457.0;
  gt.cx = 367.0;
  gt.cy = 248.0;
  gt.dist = {-0.28, 0.07, 0.0002, 0.00002};
  auto views = synthetic_views(gt, 40, 0.1, 11);
  const SolveResult r = solve("pinhole-radtan", {gt.width, gt.height}, views);
  ASSERT_TRUE(r.ok) << r.message;
  EXPECT_NEAR(r.camera.fx, gt.fx, gt.fx * 0.003);
  EXPECT_NEAR(r.camera.fy, gt.fy, gt.fy * 0.003);
  EXPECT_NEAR(r.camera.cx, gt.cx, 1.0);
  EXPECT_NEAR(r.camera.cy, gt.cy, 1.0);
  EXPECT_NEAR(r.camera.dist[0], gt.dist[0], 0.01);
  EXPECT_LT(r.rms, 0.2);  // ~ the injected 0.1 px noise
}

TEST(CameraIntrinsics, RecoversPinholeEquidistant) {
  CameraModel gt;
  gt.model = "pinhole-equi";
  gt.width = 512;
  gt.height = 512;
  gt.fx = 191.0;
  gt.fy = 191.0;
  gt.cx = 255.0;
  gt.cy = 257.0;
  gt.dist = {0.0035, 0.0007, -0.002, 0.0002};
  auto views = synthetic_views(gt, 40, 0.1, 5);
  const SolveResult r = solve("pinhole-equi", {gt.width, gt.height}, views);
  ASSERT_TRUE(r.ok) << r.message;
  EXPECT_NEAR(r.camera.fx, gt.fx, gt.fx * 0.005);
  EXPECT_NEAR(r.camera.cx, gt.cx, 1.0);
  EXPECT_NEAR(r.camera.cy, gt.cy, 1.0);
  EXPECT_LT(r.rms, 0.2);
}

TEST(CameraIntrinsics, HeldOutPoseWithFixedIntrinsics) {
  CameraModel gt;
  gt.model = "pinhole-radtan";
  gt.width = 640;
  gt.height = 480;
  gt.fx = gt.fy = 500;
  gt.cx = 320;
  gt.cy = 240;
  gt.dist = {0, 0, 0, 0};
  auto views = synthetic_views(gt, 5, 0.0, 3);
  for (auto& v : views) ASSERT_TRUE(solve_pose(gt, v));
  EXPECT_LT(rms_error(gt, views, nullptr), 1e-3);
}

// TUM-VI 1024 px fisheye corners reach past 90 deg; cv::fisheye::projectPoints mirrors those
// through the principal point, which once turned a correct held-out view into a ~1000 px error.
TEST(CameraIntrinsics, EquidistantBeyondNinetyDegrees) {
  CameraModel cam;
  cam.model = "pinhole-equi";
  cam.width = cam.height = 1024;
  cam.fx = cam.fy = 381.0;
  cam.cx = 510.0;
  cam.cy = 514.0;
  cam.dist = {0.01, -0.01, 0.006, -0.0017};
  // Below 90 deg: identical to OpenCV's fisheye model.
  const std::vector<cv::Point3f> front = {{0.1f, -0.2f, 1.0f}, {-0.8f, 0.3f, 0.5f}};
  std::vector<cv::Point2f> cv_out;
  cv::fisheye::projectPoints(front, cv_out, cv::Vec3d(), cv::Vec3d(), cam.K(),
                             cv::Vec4d(cam.dist[0], cam.dist[1], cam.dist[2], cam.dist[3]));
  const auto ours = project(cam, front, cv::Vec3d(), cv::Vec3d());
  for (std::size_t i = 0; i < front.size(); ++i) EXPECT_NEAR(cv::norm(ours[i] - cv_out[i]), 0.0, 1e-3);
  // Beyond 90 deg (z < 0): stays on the side of the point.
  const auto behind = project(cam, {{1.0f, 0.0f, -0.05f}}, cv::Vec3d(), cv::Vec3d());
  EXPECT_GT(behind[0].x, cam.cx + cam.fx * M_PI / 2);

  // A board spanning ~40..100 deg off-axis is posed exactly.
  View v;
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 9; ++c) v.object_points.emplace_back(c * 0.03f, r * 0.03f, 0.f);
  }
  const cv::Vec3d rvec(0, 0.7, 0), tvec(0.05, -0.075, 0.1);
  v.image_points = project(cam, v.object_points, rvec, tvec);
  cv::Matx33d R;
  cv::Rodrigues(rvec, R);
  const cv::Vec3d far = R * cv::Vec3d(0.24, 0, 0) + tvec;
  ASSERT_LT(far[2], 0.0) << "test board must reach past 90 deg";
  ASSERT_TRUE(solve_pose(cam, v));
  EXPECT_LT(rms_error(cam, {v}, nullptr), 1e-3);
}

TEST(CameraIntrinsics, ModelJsonRoundTripAndValidation) {
  CameraModel c;
  c.model = "pinhole-radtan";
  c.width = 10;
  c.height = 10;
  c.fx = c.fy = 5;
  c.cx = c.cy = 5;
  c.dist = {0.1, 0.2, 0.3, 0.4, 0.5};
  auto back = CameraModel::from_json(c.to_json());
  ASSERT_TRUE(back.ok());
  EXPECT_EQ(back.value().dist.size(), 5u);
  c.model = "pinhole-equi";  // equidistant has exactly 4 coefficients
  EXPECT_FALSE(CameraModel::from_json(c.to_json()).ok());
}

TEST(CameraIntrinsics, InfoDeclaresCheckClasses) {
  const AlgorithmInfo info = make_info();
  ASSERT_NE(find_check(info, "result_valid"), nullptr);
  EXPECT_EQ(find_check(info, "result_valid")->check_class, model::CheckClass::Mandatory);
  EXPECT_EQ(find_check(info, "holdout_rms_px")->check_class, model::CheckClass::Required);
  EXPECT_EQ(find_check(info, "focal_std_ratio")->check_class, model::CheckClass::Advisory);
}

}  // namespace
}  // namespace mscal::algorithms::camera_intrinsics
