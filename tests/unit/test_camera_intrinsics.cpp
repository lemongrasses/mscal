// Known-answer tests for the camera intrinsics solver (synthetic evidence).

#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <limits>
#include <random>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "camera_intrinsics/camera_intrinsics.hpp"
#include "mscal/data/pixel_format.hpp"
#include "synthetic.hpp"
#include "tree_path.hpp"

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
    const double rz = roll(rng);  // the last one first: draws.hpp
    const double ry = tilt(rng);
    const double rx = tilt(rng);
    const cv::Vec3d r(rx, ry, rz);
    cv::Matx33d R;
    cv::Rodrigues(r, R);
    const double tz = dist(rng);
    const double ty = shift(rng);
    const double tx = shift(rng);
    const cv::Vec3d t = cv::Vec3d(tx, ty, tz) - R * cv::Vec3d((cols - 1) * sq / 2, (rows - 1) * sq / 2, 0);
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

// KI-41: corners on one line leave the turn about that line open. Such a view was "solved", with a pose that is not a number.
TEST(CameraIntrinsics, CornersOnOneLineDoNotFixAPose) {
  CameraModel pinhole, fisheye;
  pinhole.model = "pinhole-radtan", pinhole.width = 1920, pinhole.height = 1200;
  pinhole.fx = pinhole.fy = 2400, pinhole.cx = 960, pinhole.cy = 600, pinhole.dist = {-0.1, 0.05, 0, 0};
  fisheye.model = "pinhole-equi", fisheye.width = fisheye.height = 1024;
  fisheye.fx = fisheye.fy = 381, fisheye.cx = 510, fisheye.cy = 514, fisheye.dist = {0.01, -0.01, 0.006, -0.0017};
  const auto seen = [](const CameraModel& cam, const std::vector<cv::Point3f>& board, const cv::Vec3d& r, double noise) {
    View v;
    v.object_points = board;
    v.image_points = project(cam, board, r, {-0.2, -0.05, 2.0});
    std::mt19937 rng(3);
    std::normal_distribution<double> n(0, noise > 0 ? noise : 1);
    for (std::size_t i = 0; i < board.size(); ++i) {
      v.ids.push_back(static_cast<int>(i));
      if (noise > 0) v.image_points[i].x += static_cast<float>(n(rng)), v.image_points[i].y += static_cast<float>(n(rng));
    }
    return v;
  };
  for (const auto& cam : {pinhole, fisheye}) {
    for (const cv::Vec3d& r : {cv::Vec3d(0, 0, 0), cv::Vec3d(0.3, -0.2, 0.1)}) {
      for (const double noise : {0.0, 0.3}) {
        for (const cv::Point2f& along : {cv::Point2f(1, 0), cv::Point2f(0, 1), cv::Point2f(1, 1)}) {
          std::vector<cv::Point3f> line;
          for (int i = 0; i < 12; ++i) line.emplace_back(0.04f * static_cast<float>(i) * along.x, 0.172f + 0.04f * static_cast<float>(i) * along.y, 0.f);
          auto v = seen(cam, line, r, noise);
          EXPECT_FALSE(solve_pose(cam, v)) << cam.model << ", noise " << noise << ", along " << along;
          EXPECT_FALSE(v.has_pose);
        }
        // Narrow, but enough: three tags of 66 mm side by side, the width of the board one tag. It must stay solved.
        std::vector<cv::Point3f> row;
        for (int i = 0; i < 3; ++i) {
          const float x = 0.086f * static_cast<float>(i);
          row.insert(row.end(), {{x, 0.f, 0.f}, {x + 0.066f, 0.f, 0.f}, {x + 0.066f, 0.066f, 0.f}, {x, 0.066f, 0.f}});
        }
        auto v = seen(cam, row, r, noise);
        ASSERT_TRUE(solve_pose(cam, v)) << cam.model << ", noise " << noise;
        EXPECT_TRUE(std::isfinite(cv::norm(v.rvec)) && std::isfinite(cv::norm(v.tvec)));
        EXPECT_LT(rms_error(cam, {v}, nullptr), noise > 0 ? 0.6 : 1e-2);
      }
    }
  }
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
// Validator 1.3 (KI-15): how far the data reaches is what two separate holds of the board reach.
TEST(CameraIntrinsics, OneHoldOfTheBoardReachesOnce) {
  constexpr std::int64_t s = 1'000'000'000;
  const auto at = [](double radius, double seconds, double x, double skew = 0.1) {
    return FrameReach{radius, static_cast<std::int64_t>(seconds * 1e9), {x, 0.5, 0.4, skew}};
  };
  const auto expect = [](const Reach& r, double any, double two, double three) {
    EXPECT_DOUBLE_EQ(r.any_two_px, any);
    EXPECT_DOUBLE_EQ(r.two_holds_px, two);
    EXPECT_DOUBLE_EQ(r.three_holds_px, three);
  };
  expect(reach_of({}), 0, 0, 0);
  expect(reach_of({at(300, 1, 0.9)}), 0, 0, 0);
  // Three pictures of one hold and two from elsewhere.
  const std::vector<FrameReach> held = {at(300, 1, 0.9), at(299, 1.5, 0.9), at(298, 2.9, 0.92), at(200, 10, 0.1), at(180, 20, 0.5)};
  expect(reach_of(held), 299, 200, 180);
  // The same pose later is a second look, and so is another tilt within the two seconds.
  expect(reach_of({at(300, 1, 0.9), at(299, 1.5, 0.9), at(298, 4, 0.9), at(200, 10, 0.1)}), 299, 298, 200);
  expect(reach_of({at(300, 1, 0.9), at(299, 1.5, 0.9, 0.35), at(200, 10, 0.1)}), 299, 299, 200);
  // The limits themselves are still one hold; `kAlikePose` is what the page calls the same picture (CaptureTest).
  expect(reach_of({at(300, 1, 0), at(299, 3, 0.2)}), 299, 0, 0);
  expect(reach_of({at(300, 1, 0), at(299, 3.001, 0.2)}), 299, 299, 0);
  expect(reach_of({at(300, 1, 0), at(299, 3, 0.201)}), 299, 299, 0);
  // Two far looks from separate holds stay two, whatever lies between them: the one in the middle is one hold with both.
  expect(reach_of({at(300, 1, 0), at(290, 2, 0.3), at(200, 10, 0.9)}), 290, 290, 200);
  expect(reach_of({at(310, 1.5, 0.15), at(300, 1, 0), at(290, 2, 0.3), at(200, 10, 0.9)}), 300, 290, 0);  // (three are looked for from the furthest inwards)
  // Without times (all 0, or counted) alike alone decides.
  expect(reach_of({at(300, 0, 0.9), at(299, 0, 0.9), at(200, 0, 0.1)}), 299, 200, 0);
  expect(reach_of({at(300, 1e-9, 0.9), at(299, 2e-9, 0.9), at(200, 3e-9, 0.1)}), 299, 200, 0);
  // Of any set: never more than any two pictures reach, and three holds never more than two. Without what is alike, as before.
  std::mt19937 rng(4);
  std::uniform_real_distribution<double> u(0, 1);
  for (int n = 0; n < 2000; ++n) {
    std::vector<FrameReach> f;
    double t = 0;
    for (int k = static_cast<int>(12 * u(rng)); k >= 0; --k) f.push_back({400 * u(rng), static_cast<std::int64_t>((t += 1.5 * u(rng)) * s), {u(rng) / 2, u(rng) / 4, 0.4, 0.1}});
    const auto r = reach_of(f);
    EXPECT_LE(r.three_holds_px, r.two_holds_px);
    EXPECT_LE(r.two_holds_px, r.any_two_px);
    for (std::size_t k = 0; k < f.size(); ++k) {  // one picture less never reaches further: none makes it worse
      auto less = f;
      less.erase(less.begin() + static_cast<std::ptrdiff_t>(k));
      EXPECT_LE(reach_of(less).two_holds_px, r.two_holds_px);
    }
    for (std::size_t k = 0; k < f.size(); ++k) f[k].pose.size = static_cast<double>(k);
    const auto apart = reach_of(f);
    EXPECT_DOUBLE_EQ(apart.two_holds_px, apart.any_two_px);
    std::sort(f.begin(), f.end(), [](const auto& a, const auto& b) { return a.radius_px > b.radius_px; });
    EXPECT_DOUBLE_EQ(apart.three_holds_px, f.size() >= 3 ? f[2].radius_px : 0);
  }
  // From views: several boards in one image are one picture, with the pose of the board that reaches furthest.
  const auto view = [](int frame, double seconds, float x0, float y0, float step) {
    View v;
    v.frame_index = frame, v.timestamp_ns = static_cast<std::int64_t>(seconds * 1e9);
    for (int row = 0; row < 3; ++row) for (int col = 0; col < 4; ++col) {
      v.object_points.emplace_back(0.03F * static_cast<float>(col), 0.03F * static_cast<float>(row), 0.F);
      v.image_points.emplace_back(x0 + step * static_cast<float>(col), y0 + step * static_cast<float>(row));
    }
    return v;
  };
  const cv::Size size(640, 480);
  const auto far = [](const View& v) { return std::hypot(v.image_points.back().x - 320.0, v.image_points.back().y - 240.0); };
  const View corner = view(0, 1, 420, 300, 60), again = view(1, 1.2, 418, 299, 60), other = view(2, 9, 300, 200, 60);
  const View beside = view(0, 1, 250, 200, 20);  // a second board in frame 0
  auto r = reach_of(320, 240, {corner, again, other, beside}, size);
  EXPECT_DOUBLE_EQ(r.any_two_px, far(again));
  EXPECT_DOUBLE_EQ(r.two_holds_px, far(other));
  View later = again;
  later.timestamp_ns += 3 * s;
  EXPECT_DOUBLE_EQ(reach_of(320, 240, {corner, later, other, beside}, size).two_holds_px, far(again));
  EXPECT_DOUBLE_EQ(reach_of(320, 240, {corner, beside}, size).any_two_px, 0.0);  // one picture
}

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
    const int height = static_cast<int>(pick(300, 1300));  // the last one first: draws.hpp
    const int width = static_cast<int>(pick(300, 2000));
    const cv::Size size(width, height);
    std::vector<View> views(static_cast<std::size_t>(pick(0, 5)));
    for (auto& v : views) {
      for (int i = 0; i < 12; ++i) {  // also beyond the edges
        const auto y = static_cast<float>(pick(-0.1, 1.1) * size.height);
        const auto x = static_cast<float>(pick(-0.1, 1.1) * size.width);
        v.image_points.emplace_back(x, y);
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

// The numbers of real recordings (docs/evidence/aprilgrid_print.md): tags read not separated and separated, and the typical fit [px]
// of the blocks both find. By the number of tags alone the rig's board was decided wrongly in three of four recordings.
PrintEvidence evidence(std::size_t joined, std::size_t separated, std::size_t blocks, float fit_joined, float fit_separated) {
  PrintEvidence e;
  e.tags = {{{1, 0}, joined / 100}, {{1, 1}, separated / 2}, {{2, 0}, joined}, {{2, 1}, separated}};
  e.fit.assign(blocks, {fit_joined, fit_separated});
  return e;
}

TEST(Print, TheCornersThatFitAFlatBoardDecide) {
  targets::AprilGrid open;
  for (const auto& [e, separate] : {std::pair{evidence(494, 696, 292, 0.592F, 0.462F), 1},     // rig 2026-12-16
                                    {evidence(481, 436, 228, 0.666F, 0.498F), 1},              // rig 2026-12-22, third
                                    {evidence(171, 356, 62, 0.768F, 0.670F), 1},               // rig 2026-12-11
                                    {evidence(243, 265, 39, 0.572F, 0.742F), 0},               // EuRoC cam_april
                                    {evidence(55, 182, 7, 0.349F, 0.423F), 0},                 // its first pictures: over twice the tags
                                    {evidence(0, 698, 0, 0, 0), 1}, {evidence(659, 0, 0, 0, 0), 0}, {evidence(0, 0, 0, 0, 0), 0}}) {
    const auto g = decide_print(open, e);
    EXPECT_EQ(g.separate_corners, separate) << e.tags.at({2, 0}) << " : " << e.tags.at({2, 1});
    EXPECT_TRUE(g.corners_decided);
    EXPECT_TRUE(g.border_decided);
    if (e.tags.at({2, 0}) + e.tags.at({2, 1}) > 0) EXPECT_EQ(g.tag_border_bits, 2);
  }
  // One of them never sees two tags beside each other (TUM-VI, 512 px): the other, though it reads fewer.
  auto lone = evidence(109, 127, 0, 0, 0);
  lone.fit.assign(51, {std::numeric_limits<float>::quiet_NaN(), 0.54F});
  EXPECT_EQ(decide_print(open, lone).separate_corners, 1);
  // Pictures blurred by movement fit badly either way and do not outvote the sharp ones.
  auto blurred = evidence(500, 500, 40, 0.60F, 0.20F);
  blurred.fit.insert(blurred.fit.end(), 60, {1.50F, 1.60F});
  EXPECT_EQ(decide_print(open, blurred).separate_corners, 1);
  // The border is one for both: rig 2026-12-22, second. The wrong one reads a tag more, but only where they are separated.
  auto close = evidence(96, 119, 49, 0.550F, 0.225F);
  close.tags[{1, 0}] = 0, close.tags[{1, 1}] = 120;
  EXPECT_EQ(decide_print(open, close).tag_border_bits, 2);
  EXPECT_EQ(decide_print(open, close).separate_corners, 1);
  EXPECT_EQ(open_prints(open, &close.tags), (std::vector<Print>{{2, 0}, {2, 1}}));
  // Only what is open is decided.
  open.separate_corners = 0;
  EXPECT_EQ(open_prints(open), (std::vector<Print>{{1, 0}, {2, 0}}));
  open.separate_corners = -1, open.tag_border_bits = 1;
  EXPECT_EQ(open_prints(open), (std::vector<Print>{{1, 0}, {1, 1}}));
}

// Counting on, only the better border can still be the answer.
TEST(Print, OnlyWhatCanChangeTheAnswerIsCountedOn) {
  const targets::AprilGrid open;
  EXPECT_EQ(open_prints(open).size(), 4u);
  for (const auto& e : {evidence(6558, 11311, 1458, 0.735F, 0.643F), evidence(1852, 1876, 264, 0.500F, 0.685F)}) {
    const auto left = open_prints(open, &e.tags);
    EXPECT_EQ(left, (std::vector<Print>{{2, 0}, {2, 1}}));
    PrintEvidence only = e;
    std::erase_if(only.tags, [&](const auto& t) { return std::find(left.begin(), left.end(), t.first) == left.end(); });
    const auto a = decide_print(open, e), b = decide_print(open, only);
    EXPECT_EQ(a.tag_border_bits, b.tag_border_bits);
    EXPECT_EQ(a.separate_corners, b.separate_corners);
  }
  targets::AprilGrid one;
  one.tag_border_bits = 1;  // stated: not asked
  const PrintCounts none;
  EXPECT_EQ(open_prints(one, &none), (std::vector<Print>{{1, 0}, {1, 1}}));
}

// The fixture's board with the small black squares of a Kalibr print, `gap` px (of a tag of 96) from the tags' corners, seen by a
// camera; `corners`: where the tags' corners really are in the picture.
cv::Mat seen_board(double gap, double scale, double sigma, int tilt, std::vector<cv::Point2f>* corners) {
  const cv::Mat tags = cv::imread(mscal::testing::tree_path(MSCAL_FIXTURES_DIR) + "/images/aprilgrid_synthetic/aprilgrid_3x3.png", cv::IMREAD_GRAYSCALE);
  cv::Mat big;
  cv::resize(tags, big, {}, 4, 4, cv::INTER_NEAREST);
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {  // the tags are 60 px apart, the first begins at 72
      const cv::Point at(cvRound(4 * (12 + 156 * c + gap)), cvRound(4 * (12 + 156 * r + gap)));
      const int side = cvRound(4 * (60 - 2 * gap));
      cv::rectangle(big, cv::Rect(at, cv::Size(side, side)) & cv::Rect({}, big.size()), cv::Scalar(0), cv::FILLED);
    }
  }
  const auto w = static_cast<float>(big.cols), s = static_cast<float>(12 * tilt), f = static_cast<float>(scale);
  const cv::Mat H = cv::getPerspectiveTransform(std::vector<cv::Point2f>{{0, 0}, {w, 0}, {w, w}, {0, w}},
                                                std::vector<cv::Point2f>{{60 * f, (40 + s) * f}, {640 * f, 60 * f}, {(620 - s) * f, 650 * f}, {(50 + s) * f, 620 * f}});
  // Drawn four times as large and averaged, as a sensor does.
  const cv::Mat up = (cv::Mat_<double>(3, 3) << 4, 0, 1.5, 0, 4, 1.5, 0, 0, 1);
  cv::Mat large, out;
  cv::warpPerspective(big, large, up * H, {cvRound(2880 * scale), cvRound(2800 * scale)}, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(255));
  cv::resize(large, out, {}, 0.25, 0.25, cv::INTER_AREA);
  cv::GaussianBlur(out, out, {}, sigma);
  std::vector<cv::Point2f> flat;
  for (int k = 0; k < 36; ++k) {
    flat.emplace_back(static_cast<float>(4 * (72 + 156 * (k % 3) + 96 * (k / 9 % 2)) - 0.5), static_cast<float>(4 * (72 + 156 * (k / 3 % 3) + 96 * (k / 18)) - 0.5));
  }
  cv::perspectiveTransform(flat, *corners, H);
  return out;
}

// The pictures are searched on several threads; what they say must not depend on how many, nor on which is ready first.
TEST(Print, TheEvidenceIsTheSameWithAnyNumberOfThreads) {
  targets::AprilGrid open;
  open.tag_rows = open.tag_cols = 3, open.tag_size_m = 0.096, open.tag_spacing = 60.0 / 96.0;
  std::vector<cv::Mat> pictures;
  for (int i = 0; i < 7; ++i) {
    std::vector<cv::Point2f> corners;
    pictures.push_back(i == 3 ? cv::Mat(200, 200, CV_8U, cv::Scalar(255)) : seen_board(0, i < 5 ? 1 : 0.3, 0.8, i % 4, &corners));  // one without a board
  }
  pictures.emplace_back();  // one that cannot be read
  const auto picture = [&](std::size_t i) { return pictures[i]; };
  PrintDetectors detectors;
  const auto before = probe_prints(open, open_prints(open), pictures.size(), picture, {}, false, detectors).value();
  ASSERT_GT(before.fit.size(), 8u);
  for (int threads : {1, 4, 6, 8, 0}) {
    SCOPED_TRACE(threads);
    const auto e = probe_open_prints(open, pictures.size(), picture, {}, false, threads).value();
    EXPECT_EQ(e.tags, before.tags);
    ASSERT_EQ(e.fit.size(), before.fit.size());
    EXPECT_EQ(std::memcmp(e.fit.data(), before.fit.data(), e.fit.size() * sizeof(e.fit[0])), 0);  // to the last bit, NaN too
  }
  EXPECT_EQ(probe_open_prints(open, 0, picture, {}, false, 4).value().tags.size(), open_prints(open).size());
  CancelToken cancel;
  cancel.request();
  const auto stopped = probe_open_prints(open, pictures.size(), picture, cancel, false, 4);
  ASSERT_FALSE(stopped.ok());
  EXPECT_EQ(stopped.error().code, "run.cancelled");
}

// OpenCV throws on a picture that says it is 40000 x 40000. In a thread that would end the program (as KI-10 did).
TEST(Print, APictureThatThrowsIsAnErrorNotTheEndOfTheProgram) {
  const auto dir = std::filesystem::temp_directory_path() / ("mscal_damaged_" + std::to_string(::getpid()));
  std::filesystem::create_directories(dir);
  const auto file = testing::write_damaged_png(dir / "1000.png");
  ASSERT_THROW((void)data::read_gray(file), std::exception);
  targets::AprilGrid open;
  open.tag_rows = open.tag_cols = 3, open.tag_size_m = 0.096, open.tag_spacing = 60.0 / 96.0;
  const std::vector<data::ImageFrame> frames(6, data::ImageFrame{1000, file});
  const auto quiet = [](const Progress&) {};
  for (int threads : {1, 4}) {
    SCOPED_TRACE(threads);
    const auto print = resolve_target(targets::TargetConfig{open}, frames, {}, quiet, nullptr, threads);
    ASSERT_FALSE(print.ok());
    EXPECT_EQ(print.error().code, "detect.error");
    EXPECT_NE(print.error().message.find("1000.png"), std::string::npos);
    const auto found = detect_frames(frames, {0, 1, 2, 3, 4, 5}, targets::TargetConfig{targets::Checkerboard{6, 9, 0.03}}, threads, {}, quiet);
    ASSERT_FALSE(found.ok());
    EXPECT_NE(found.error().message.find("1000.png"), std::string::npos);
  }
  std::filesystem::remove_all(dir);
}

// With a known answer: the way that is chosen is the one whose corners are nearer to where they really are, up to a shift of
// the whole picture (KI-18), and each way is the better one somewhere. A stated one is taken as it is, right or wrong.
TEST(Print, TheMoreAccurateWayIsChosenAndAStatedOneIsNotProbed) {
  targets::AprilGrid open;
  open.tag_rows = open.tag_cols = 3, open.tag_size_m = 0.096, open.tag_spacing = 60.0 / 96.0;
  struct Case { double gap, scale, sigma; int separate; };
  for (const auto& c : {Case{0, 1, 1.8, 1}, {0, 1, 0.5, 1}, {2, 1, 1.0, 1}, {0, 0.3, 0.8, 0}}) {
    SCOPED_TRACE(std::to_string(c.gap) + " " + std::to_string(c.scale) + " " + std::to_string(c.sigma));
    std::size_t looked = 0;
    std::vector<cv::Point2f> corners;
    const auto picture = [&](std::size_t i) { return ++looked, seen_board(c.gap, c.scale, c.sigma, static_cast<int>(i), &corners); };
    Json probe;
    const auto r = resolve_target(targets::TargetConfig{open}, 4, picture, {}, [](const Progress&) {}, &probe);
    ASSERT_TRUE(r.ok());
    const auto g = std::get<targets::AprilGrid>(r.value());
    EXPECT_EQ(g.separate_corners, c.separate) << probe.dump();
    EXPECT_TRUE(g.corners_decided);
    EXPECT_GT(looked, 0u);

    std::array<double, 2> error{};
    std::array<std::size_t, 2> found{};
    for (int way : {0, 1}) {
      targets::AprilGrid s = open;
      s.tag_border_bits = 1, s.separate_corners = way;
      looked = 0, probe = nullptr;
      const auto as_is = resolve_target(targets::TargetConfig{s}, 4, picture, {}, [](const Progress&) {}, &probe);
      ASSERT_TRUE(as_is.ok());
      EXPECT_EQ(targets::to_json(as_is.value()), targets::to_json(targets::TargetConfig{s}));
      EXPECT_EQ(looked, 0u);
      EXPECT_TRUE(probe.is_null());
      auto detector = targets::make_detector(as_is.value()).value();
      double sum = 0;
      for (std::size_t i = 0; i < 4; ++i) {
        const auto d = detector->detect(picture(i));
        std::vector<cv::Point2d> off;
        cv::Point2d mean;
        for (const auto& p : d.image_points) {
          const cv::Point2d q(p[0], p[1]);
          const auto near = std::min_element(corners.begin(), corners.end(), [&](const auto& a, const auto& b) { return cv::norm(cv::Point2d(a) - q) < cv::norm(cv::Point2d(b) - q); });
          off.push_back(q - cv::Point2d(*near)), mean += off.back();
        }
        for (const auto& o : off) sum += (o - mean / static_cast<double>(off.size())).ddot(o - mean / static_cast<double>(off.size()));
        found[static_cast<std::size_t>(way)] += off.size();
      }
      error[static_cast<std::size_t>(way)] = std::sqrt(sum / static_cast<double>(std::max<std::size_t>(1, found[static_cast<std::size_t>(way)])));
    }
    const auto k = static_cast<std::size_t>(c.separate);
    EXPECT_GT(found[k], 0u);
    if (found[1 - k] > 0) EXPECT_LT(error[k], error[1 - k]);
  }
}

}  // namespace
}  // namespace mscal::algorithms::camera_intrinsics
