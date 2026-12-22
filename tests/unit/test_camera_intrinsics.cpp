// Known-answer tests for the camera intrinsics solver (synthetic evidence).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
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

// Views whose target tilt stays within +-tilt_deg about the camera x and y axes (the rest as
// random_poses): the degenerate end of pose diversity.
std::vector<View> tilt_limited_views(const CameraModel& gt, int n, double tilt_deg, double noise_px, unsigned seed) {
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
  const double a = tilt_deg * CV_PI / 180;
  std::uniform_real_distribution<double> tilt(-a, a), roll(-0.3, 0.3), dist(0.5, 0.9), shift(-0.15, 0.15);
  std::normal_distribution<double> noise(0.0, noise_px);
  std::vector<View> views;
  for (int i = 0; i < n; ++i) {
    const cv::Vec3d r(tilt(rng), tilt(rng), roll(rng));
    cv::Matx33d R;
    cv::Rodrigues(r, R);
    const cv::Vec3d t = cv::Vec3d(shift(rng), shift(rng), dist(rng)) - R * cv::Vec3d((cols - 1) * sq / 2, (rows - 1) * sq / 2, 0);
    View v;
    v.frame_index = i;
    v.ids = ids;
    v.object_points = obj;
    for (auto p : project(gt, obj, r, t)) {
      p.x += static_cast<float>(noise(rng));
      p.y += static_cast<float>(noise(rng));
      v.image_points.push_back(p);
    }
    views.push_back(std::move(v));
  }
  return views;
}

// Evidence for the pose_diversity threshold (synthetic, known answer): focal length and principal
// point error against the tilt spread of the views. Printed; the assertions only pin the trend. The
// full table (benchmark_plan.md addendum 1) with MSCAL_POSE_SWEEP=1 (about a minute: near-degenerate
// solves converge slowly); by default only the 5 and 35 degree levels.
TEST(CameraIntrinsics, PoseDiversitySweep) {
  CameraModel gt;
  gt.model = "pinhole-radtan";
  gt.width = 752;
  gt.height = 480;
  gt.fx = 458.0;
  gt.fy = 457.0;
  gt.cx = 367.0;
  gt.cy = 248.0;
  gt.dist = {-0.28, 0.07, 0.0002, 0.00002};
  std::printf("tilt +-[deg]  spread[deg]  |dfx| median/max [%%]  |dc| median/max [px]  (5 seeds, 25 views, 0.3 px noise)\n");
  const bool full = std::getenv("MSCAL_POSE_SWEEP") != nullptr;
  std::vector<double> tilts = full ? std::vector<double>{0.5, 2, 5, 10, 20, 35} : std::vector<double>{5, 35};
  std::vector<double> spread_at(tilts.size()), dfx_max_at(tilts.size());
  for (std::size_t k = 0; k < tilts.size(); ++k) {
    std::vector<double> dfx, dc, sp;
    for (unsigned seed = 1; seed <= 5; ++seed) {
      auto views = tilt_limited_views(gt, 25, tilts[k], 0.3, seed);
      const SolveResult r = solve("pinhole-radtan", {gt.width, gt.height}, views);
      if (!r.ok) {
        dfx.push_back(100), dc.push_back(1000);
        continue;
      }
      dfx.push_back(std::abs(r.camera.fx / gt.fx - 1) * 100);
      dc.push_back(std::hypot(r.camera.cx - gt.cx, r.camera.cy - gt.cy));
      sp.push_back(tilt_spread_deg(views));
    }
    std::sort(dfx.begin(), dfx.end());
    std::sort(dc.begin(), dc.end());
    std::sort(sp.begin(), sp.end());
    spread_at[k] = sp.empty() ? 0 : sp[sp.size() / 2];
    dfx_max_at[k] = dfx.back();
    std::printf("  %5.1f        %6.2f       %7.3f / %7.3f       %7.2f / %7.2f\n", tilts[k], spread_at[k], dfx[2], dfx.back(), dc[2], dc.back());
  }
  EXPECT_LT(spread_at.front(), spread_at.back());
  EXPECT_GT(dfx_max_at.front(), dfx_max_at.back());  // weakly tilted views determine the focal length worse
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
  // Validator 1.1 (KI-5): frames, pose diversity and distortion range decide the outcome.
  EXPECT_EQ(find_check(info, "independent_frames")->check_class, model::CheckClass::Mandatory);
  EXPECT_EQ(find_check(info, "pose_diversity")->check_class, model::CheckClass::Required);
  EXPECT_EQ(find_check(info, "distortion_monotonic")->check_class, model::CheckClass::Required);
  EXPECT_EQ(find_check(info, "coverage_fraction")->check_class, model::CheckClass::Required);
  EXPECT_EQ(find_check(info, "extrapolation_ratio")->check_class, model::CheckClass::Advisory);
}

// KI-5: many boards in one image are many views but one frame.
TEST(CameraIntrinsics, ViewsOfOneImageAreOneFrame) {
  CameraModel gt;
  gt.model = "pinhole-radtan";
  gt.width = 752, gt.height = 480, gt.fx = 458, gt.fy = 457, gt.cx = 367, gt.cy = 248;
  gt.dist = {-0.28, 0.07, 0, 0};
  auto views = synthetic_views(gt, 13, 0.1, 3);
  for (auto& v : views) v.frame_index = 7;  // a static multi-board scene: one image
  EXPECT_EQ(distinct_frames(views), 1u);
  for (std::size_t i = 0; i < views.size(); ++i) views[i].frame_index = static_cast<int>(i);
  EXPECT_EQ(distinct_frames(views), 13u);
}

TEST(CameraIntrinsics, TiltSpreadSeesDegeneratePoses) {
  CameraModel gt;
  gt.model = "pinhole-radtan";
  gt.width = 752, gt.height = 480, gt.fx = 458, gt.fy = 457, gt.cx = 367, gt.cy = 248;
  gt.dist = {-0.28, 0.07, 0, 0};
  auto flat = tilt_limited_views(gt, 25, 1.0, 0.1, 5), tilted = tilt_limited_views(gt, 25, 30.0, 0.1, 5);
  ASSERT_TRUE(solve("pinhole-radtan", {gt.width, gt.height}, tilted).ok);
  // Poses from the generator (solve may not pose near-degenerate views reliably): set them directly.
  for (auto& v : flat) v.has_pose = solve_pose(gt, v);
  EXPECT_LT(tilt_spread_deg(flat), 5.0);
  EXPECT_GT(tilt_spread_deg(tilted), 5.0);
}

TEST(CameraIntrinsics, DistortionRangeFindsFoldingModels) {
  CameraModel euroc;  // EuRoC cam0 (published): strong barrel distortion, invertible over the image
  euroc.model = "pinhole-radtan";
  euroc.width = 752, euroc.height = 480, euroc.fx = 458.654, euroc.fy = 457.296, euroc.cx = 367.215, euroc.cy = 248.375;
  euroc.dist = {-0.28340811, 0.07395907, 0.00019359, 1.76187114e-05};
  EXPECT_TRUE(distortion_range(euroc).monotonic_to_corners);
  CameraModel folding = euroc;  // k1 alone, no compensating k2: r_d(r) peaks at r = 0.82 (r_d 0.54) < corners
  folding.dist = {-0.5, 0.0, 0.0, 0.0};
  const auto fr = distortion_range(folding);
  EXPECT_FALSE(fr.monotonic_to_corners);
  EXPECT_LT(fr.reachable_radius, fr.corner_radius);
  CameraModel tum;  // TUM-VI cam0 512 (published, equidistant)
  tum.model = "pinhole-equi";
  tum.width = 512, tum.height = 512, tum.fx = 190.978, tum.fy = 190.973, tum.cx = 254.932, tum.cy = 256.897;
  tum.dist = {0.0034823894, 0.00071503485, -0.0020532361, 0.00020293674};
  EXPECT_TRUE(distortion_range(tum).monotonic_to_corners);
  CameraModel tum_bad = tum;  // a runaway k4 term folds theta_d inside the image
  tum_bad.dist = {0.0034823894, 0.00071503485, -0.0020532361, -0.05};
  EXPECT_FALSE(distortion_range(tum_bad).monotonic_to_corners);
}

// Validator 1.2 measures (synthetic): the valid image radius follows a lit image circle, falls back to
// the corners, and the supported radius needs two frames.
TEST(CameraIntrinsics, ValidImageRadiusFollowsTheLitArea) {
  const cv::Size size(512, 512);
  cv::Mat circle(size, CV_8UC1, cv::Scalar(3));  // dark outside the image circle (sensor noise level)
  cv::circle(circle, {256, 256}, 200, cv::Scalar(180), cv::FILLED);
  cv::Mat lit = circle.clone();
  lit.setTo(cv::Scalar(120));
  const double corner = corner_radius_px(256, 256, size);
  EXPECT_NEAR(valid_image_radius(lit_maximum({circle}), 256, 256, size), 200.0, 4.0);
  EXPECT_NEAR(valid_image_radius(lit_maximum({circle, lit}), 256, 256, size), corner, 2.0);  // max over images
  EXPECT_DOUBLE_EQ(valid_image_radius(cv::Mat(), 256, 256, size), corner);                   // unreadable: strict
  EXPECT_DOUBLE_EQ(grid_cell_px({640, 480}), 80.0);

  View a, b, c;
  a.frame_index = 0, b.frame_index = 1, c.frame_index = 1;
  a.image_points = {{256 + 300, 256}};
  b.image_points = {{256, 256 + 150}};
  c.image_points = {{256 - 220, 256}};  // a second board in frame 1
  EXPECT_DOUBLE_EQ(supported_radius_px(256, 256, {a}), 0.0);
  EXPECT_DOUBLE_EQ(supported_radius_px(256, 256, {a, b, c}), 220.0);  // second-largest per-frame maximum
  // Cells beyond the valid radius do not count: only the 4 central cells of an 8x6 grid lie within 70 px.
  EXPECT_DOUBLE_EQ(coverage_fraction_within({b}, {512, 512}, 256, 256, 70.0), 0.0);
  View centre;
  centre.image_points = {{250, 250}, {270, 270}, {250, 270}, {270, 250}};
  EXPECT_DOUBLE_EQ(coverage_fraction_within({centre}, {512, 512}, 256, 256, 70.0), 1.0);
}

// The rule written out a second time, as it was before the cells had a function of their own: the check must not have
// changed, and the page draws the cells the check counts.
double covered_as_before(const std::vector<View>& views, cv::Size size, double cx, double cy, double valid_radius_px) {
  bool cell[6][8] = {};
  for (const auto& v : views) {
    for (const auto& p : v.image_points) {
      const int c = std::clamp(static_cast<int>(p.x / static_cast<float>(size.width) * 8), 0, 7);
      const int r = std::clamp(static_cast<int>(p.y / static_cast<float>(size.height) * 6), 0, 5);
      cell[r][c] = true;
    }
  }
  int hit = 0, counted = 0;
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 8; ++c) {
      if (std::hypot((c + 0.5) * size.width / 8 - cx, (r + 0.5) * size.height / 6 - cy) > valid_radius_px) continue;
      ++counted;
      hit += cell[r][c] ? 1 : 0;
    }
  }
  return counted ? static_cast<double>(hit) / counted : 0.0;
}

TEST(CameraIntrinsicsAreaOfUse, TheCellsAreThoseOfTheFraction) {
  std::mt19937 rng(7);
  const auto pick = [&](double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(rng); };
  int partly = 0;
  for (int k = 0; k < 500; ++k) {
    const cv::Size size(static_cast<int>(pick(300, 2000)), static_cast<int>(pick(300, 1300)));
    std::vector<View> views(static_cast<std::size_t>(pick(0, 5)));
    for (auto& v : views) {
      for (int i = 0; i < 12; ++i) {  // also beyond the edges
        v.image_points.emplace_back(static_cast<float>(pick(-0.1, 1.1) * size.width), static_cast<float>(pick(-0.1, 1.1) * size.height));
      }
      const auto w = static_cast<float>(size.width), h = static_cast<float>(size.height);
      if (k % 5 == 0) v.image_points.insert(v.image_points.end(), {{0, 0}, {w, h}, {w, 0}, {w / 8, h / 6}});  // and on them
    }
    const double cx = size.width * pick(0.4, 0.6), cy = size.height * pick(0.4, 0.6);
    const double radius = k % 10 == 0 ? std::numeric_limits<double>::infinity() : pick(0, 0.7) * size.width;
    const auto grid = coverage_cells(views, size, cx, cy, radius);
    ASSERT_EQ(grid.cells.size(), static_cast<std::size_t>(grid.columns * grid.rows));
    int counted = 0, hit = 0;
    for (const auto& c : grid.cells) counted += c.counted, hit += c.counted && c.hit;
    const double f = coverage_fraction_within(views, size, cx, cy, radius);
    EXPECT_DOUBLE_EQ(f, counted ? static_cast<double>(hit) / counted : 0.0);
    EXPECT_DOUBLE_EQ(f, covered_as_before(views, size, cx, cy, radius));
    partly += f > 0 && f < 1;
  }
  EXPECT_GT(partly, 200);
  EXPECT_DOUBLE_EQ(coverage_fraction_within({}, {640, 480}, 320, 240, 0), 0.0);  // no cell counts
}

// Counting on, only the better border of each corner separation can still be the answer. The counts are those of the rig's
// board (2026-12-11) and of EuRoC cam_april's first pictures.
TEST(Print, OnlyWhatCanChangeTheAnswerIsCountedOn) {
  targets::AprilGrid open;
  open.tag_border_bits = 0, open.separate_corners = -1;
  EXPECT_EQ(open_prints(open).size(), 4u);
  for (const auto& [counts, separate] : {std::pair{PrintCounts{{{1, 0}, 52}, {{1, 1}, 6640}, {{2, 0}, 6558}, {{2, 1}, 11311}}, 0},
                                         {PrintCounts{{{1, 0}, 0}, {{1, 1}, 125}, {{2, 0}, 35}, {{2, 1}, 170}}, 1}}) {
    const auto left = open_prints(open, &counts);
    EXPECT_EQ(left, (std::vector<Print>{{2, 0}, {2, 1}}));
    PrintCounts only;
    for (const auto& p : left) only[p] = counts.at(p);
    for (const auto& c : {counts, only}) {
      const auto g = decide_print(open, c);
      EXPECT_EQ(g.tag_border_bits, 2);
      EXPECT_EQ(g.separate_corners, separate);
    }
  }
  open.tag_border_bits = 1;  // stated: not asked
  const PrintCounts none;
  EXPECT_EQ(open_prints(open, &none), (std::vector<Print>{{1, 0}, {1, 1}}));
}

}  // namespace
}  // namespace mscal::algorithms::camera_intrinsics
