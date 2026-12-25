// Camera-IMU with the turning taken from the gyro, on simulated recordings with a known answer (synthetic evidence).
// The motion is the collecting guide's recipe: circling about two axes, then a roll with a push toward the board. The
// limits are regression guards, not product tolerances.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <random>

#include <opencv2/calib3d.hpp>

#include "camera_imu/gyro_attitude.hpp"
#include "camera_imu/observations.hpp"
#include "camera_imu/rotation_offset.hpp"
#include "draws.hpp"
#include "mscal/algorithms/algorithm.hpp"

namespace mscal::algorithms::camera_imu {
namespace {

cv::Matx33d turn(const cv::Vec3d& w) {
  cv::Matx33d R;
  cv::Rodrigues(w, R);
  return R;
}
double rad(double deg) { return deg * CV_PI / 180.0; }

struct Truth {
  cv::Matx33d R_ci = turn({0.02, -0.01, 0.015}) * cv::Matx33d(0, 1, 0, 0, 0, 1, 1, 0, 0);  // the camera looks along the IMU's x
  cv::Vec3d t_ci = -(R_ci * cv::Vec3d(0.07, 0.05, -0.03));
  double shift = -0.020;  // t_imu = t_cam + shift
  cv::Vec3d gyro_bias{0.001, -0.001, 0.001}, accel_bias{0.02, -0.01, 0.02}, gravity{0, 9.79, 0};
};

struct Recipe {
  double seconds = 68;
  double side_m = 0;            // a push to the side as well
  double focal_factor = 1.0;    // the camera model given to the calculation has a focal length wrong by this
  double corner_noise_px = 0, gyro_noise = 0, accel_noise = 0;
  double lost = 0;              // share of the pictures lost
  unsigned seed = 1;
  enum class Motion { Recipe, OneAxis, Rest } motion = Motion::Recipe;
};

// 1 inside [a, b], with soft ends.
double inside(double t, double a, double b) { return 0.5 * (std::tanh((t - a) / 0.3) - std::tanh((t - b) / 0.3)); }

void camera_pose(const Recipe& r, double t, cv::Matx33d* R_tc, cv::Vec3d* p_tc) {
  if (r.motion == Recipe::Motion::Rest) {
    *R_tc = cv::Matx33d::eye();
    *p_tc = {0.25, 0.25, -2.5};
    return;
  }
  if (r.motion == Recipe::Motion::OneAxis) {
    *R_tc = turn({0, 0.15 * std::sin(2.0 * t), 0});
    *p_tc = {0.25, 0.25, -2.5 + 0.2 * std::sin(2.3 * t)};
    return;
  }
  double circle = 0, back = 0, tilt = 0;
  for (double b = 0; b < r.seconds; b += 34) {
    circle += inside(t, b, b + 10), tilt += inside(t, b + 10, b + 17) + inside(t, b + 27, b + 34), back += inside(t, b + 17, b + 27);
  }
  const double A = rad(6.5), rate = rad(35), c = rate / A * (t + 0.1 * std::sin(0.9 * t)), k = rate / rad(15) * t;
  const double pan = A * std::cos(c) * (circle + back), nod = A * std::sin(c) * (circle - back), roll = rad(15) * tilt * std::sin(k);
  *R_tc = turn({0, pan, 0}) * turn({nod, 0, 0}) * turn({0, 0, roll});
  *p_tc = {0.25 - 0.26 * std::sin(pan) + 0.02 * std::sin(0.8 * t) + r.side_m * tilt * std::sin(2.9 * t),
           0.25 + 0.26 * std::sin(nod) + 0.02 * std::sin(1.1 * t + 1), -2.5 + 0.2 * tilt * std::sin(2.3 * t) + 0.02 * std::sin(0.7 * t)};
}

GyroAttitudeInput simulate(const Truth& x, const Recipe& r) {
  GyroAttitudeInput d;
  camera_intrinsics::CameraModel lens;
  lens.model = "pinhole-radtan", lens.width = 1920, lens.height = 1200;
  lens.fx = 2424, lens.fy = 2424, lens.cx = 960, lens.cy = 600, lens.dist = {-0.1, 0.05, 0, 0};
  d.cam = lens;
  d.cam.fx *= r.focal_factor, d.cam.fy *= r.focal_factor;
  std::mt19937 rng(r.seed);
  std::normal_distribution<double> n01(0.0, 1.0);
  std::uniform_real_distribution<double> u01(0.0, 1.0);
  const auto noise = [&] { return testing::draw_vec3(n01, rng); };
  const auto imu_pose = [&](double t, cv::Matx33d* R, cv::Vec3d* p) {
    cv::Matx33d R_tc;
    cv::Vec3d p_tc;
    camera_pose(r, t, &R_tc, &p_tc);
    *R = R_tc * x.R_ci;
    *p = p_tc + R_tc * x.t_ci;
  };
  for (int i = 0; i <= static_cast<int>((r.seconds + 2) * 100); ++i) {
    const double t = i / 100.0, h = 1e-3;
    cv::Matx33d R0, R1, Rm;
    cv::Vec3d p0, p1, pm, w;
    imu_pose(t - h, &R0, &p0), imu_pose(t + h, &R1, &p1), imu_pose(t, &Rm, &pm);
    cv::Rodrigues(R0.t() * R1, w);
    ImuSample s;
    s.t = t;
    s.gyro = w * (1 / (2 * h)) + x.gyro_bias + noise() * r.gyro_noise;
    s.accel = Rm.t() * ((p1 - 2 * pm + p0) * (1 / (h * h)) - x.gravity) + x.accel_bias + noise() * r.accel_noise;
    d.imu.push_back(s);
  }
  std::vector<cv::Point3f> board;
  for (int a = 0; a < 6; ++a) {
    for (int b = 0; b < 6; ++b) {
      for (const auto& c : {cv::Point2f(0, 0), {0.066f, 0}, {0.066f, 0.066f}, {0, 0.066f}}) {
        board.emplace_back(0.086f * static_cast<float>(b) + c.x, 0.086f * static_cast<float>(a) + c.y, 0.f);
      }
    }
  }
  for (double tc = 1.0; tc < r.seconds + 1; tc += 0.05) {
    if (u01(rng) < r.lost) continue;
    PoseSample pose;
    cv::Matx33d R_tc;
    cv::Vec3d rvec, tvec;
    camera_pose(r, tc + x.shift, &R_tc, &pose.p_tc);
    cv::Rodrigues(R_tc.t(), rvec);
    tvec = -(R_tc.t() * pose.p_tc);
    std::vector<cv::Point2f> px;
    cv::projectPoints(board, rvec, tvec, lens.K(), lens.opencv_radtan(), px);
    camera_intrinsics::View v;
    for (std::size_t j = 0; j < px.size(); ++j) {
      v.ids.push_back(static_cast<int>(j));
      const auto dy = static_cast<float>(r.corner_noise_px * n01(rng));  // y first: draws.hpp
      const auto dx = static_cast<float>(r.corner_noise_px * n01(rng));
      v.image_points.emplace_back(px[j].x + dx, px[j].y + dy);
      v.object_points.push_back(board[j]);
    }
    cv::solvePnP(v.object_points, v.image_points, d.cam.K(), d.cam.opencv_radtan(), rvec, tvec, true);  // as the run: with the intrinsics it is given
    pose.t = tc;
    pose.R_ct = turn(rvec);
    pose.p_tc = -(pose.R_ct.t() * tvec);
    d.poses.push_back(pose);
    d.views.push_back(v);
  }
  d.R_ci = x.R_ci, d.gyro_bias = {0, 0, 0}, d.shift_s = x.shift;
  return d;
}

struct Outcome {
  TurnFit turning;
  GyroLeverArm lever;
  double deg = 1e9, mm = 1e9, ms = 1e9;
};
Outcome calculate(const Truth& x, const GyroAttitudeInput& d, const GyroAttitudeParams& p = {}, const char* tag = "") {
  Outcome o;
  o.turning = fit_turning(d, p);
  if (!o.turning.ok) return o;
  o.lever = fit_lever_arm(d, o.turning, camera_places(d, o.turning), p);
  o.deg = rotation_angle_deg(o.turning.R_ci, x.R_ci);
  o.ms = std::abs(o.turning.shift_s - x.shift) * 1e3;
  if (o.lever.ok) o.mm = cv::norm(o.lever.t_ci - x.t_ci) * 1e3;
  std::printf("[ gyro att. ] %-28s %.4f deg, %.4f ms, %.2f mm, scale %.4f, focal %+.4f, board %+.4f; %zu stretches, %zu triples\n", tag, o.deg, o.ms, o.mm,
              o.lever.scale, o.lever.focal_error, o.lever.board_error, o.turning.stretches, o.lever.triples);
  return o;
}

TEST(GyroAttitude, FindsThePerfectAnswerFromAGoodAndFromAWrongStart) {
  const Truth x;
  auto d = simulate(x, {});
  const auto good = calculate(x, d, {}, "perfect data");
  ASSERT_TRUE(good.turning.ok) << good.turning.message;
  ASSERT_TRUE(good.lever.ok);
  EXPECT_LT(good.deg, 0.03);
  EXPECT_LT(good.ms, 0.01);
  EXPECT_LT(good.mm, 2.0);
  ASSERT_TRUE(good.lever.scale_ok);
  EXPECT_NEAR(good.lever.scale, 1.0, 0.002);
  EXPECT_LT(cv::norm(good.turning.gyro_bias - x.gyro_bias), 1e-4);
  EXPECT_NEAR(cv::norm(good.lever.gravity_t), 9.79, 0.01);

  d.R_ci = x.R_ci * turn({rad(3), rad(-3), rad(2.6)});
  d.shift_s = x.shift + 0.015;
  const auto wrong = calculate(x, d, {}, "start 5 deg and 15 ms off");
  ASSERT_TRUE(wrong.lever.ok);
  EXPECT_LT(rotation_angle_deg(wrong.turning.R_ci, good.turning.R_ci), 1e-3);
  EXPECT_LT(cv::norm(wrong.lever.t_ci - good.lever.t_ci), 1e-5);
}

TEST(GyroAttitude, NeedsTheTurningOfTheAxisBetweenSamples) {
  const Truth x;
  const auto d = simulate(x, {});
  GyroAttitudeParams p;
  p.attitude_error_deg = 0, p.velocity_error_m_s = 0;  // nothing that hides a small error of the integration
  const auto with = calculate(x, d, p, "with coning");
  p.coning = false;
  const auto without = calculate(x, d, p, "without coning");
  ASSERT_TRUE(with.turning.ok);
  ASSERT_TRUE(without.turning.ok);
  // Regression guards. Predicted before building: 25 % less rotation error. Measured 2026-12-23: 24.8 % (0.0427 against
  // 0.0568 deg; the Python reference 23.9 %), so the prediction was missed. Asked: 15 %, which leaves room for another
  // compiler or OpenCV, and fails without the term (0 %).
  EXPECT_LT(with.deg, 0.85 * without.deg);
  // Added after the measurement: how well gyro and pictures agree (measured 37 % better), and the time shift (0.7 against 3.7 us).
  EXPECT_LT(with.turning.sigma, 0.8 * without.turning.sigma);
  EXPECT_LT(with.ms, without.ms);
}

TEST(GyroAttitude, AStretchEndsAtAnImuGap) {
  const Truth x;
  auto d = simulate(x, {});
  const auto whole = calculate(x, d, {}, "no gap");
  // 0.4 s of the IMU data lost, three times, while the rig turns: across them the motion is not known.
  std::vector<ImuSample> kept;
  for (const auto& s : d.imu) {
    bool lost = false;
    for (const double a : {6.0, 24.0, 40.0}) lost = lost || (s.t > a && s.t < a + 0.4);
    if (!lost) kept.push_back(s);
  }
  d.imu = kept;
  const auto o = calculate(x, d, {}, "three gaps of 0.4 s");
  ASSERT_TRUE(o.turning.ok) << o.turning.message;
  ASSERT_TRUE(o.lever.ok);
  EXPECT_GT(o.turning.stretches, whole.turning.stretches);
  EXPECT_GT(o.turning.pictures_out, 0u);
  EXPECT_GT(o.lever.gap_triples, 0u);
  EXPECT_LT(o.turning.held_s, whole.turning.held_s);
  EXPECT_LT(o.turning.median_error_deg, 0.05);  // integrated across a gap it would be degrees
  EXPECT_LT(o.deg, 0.03);
  EXPECT_LT(o.mm, 2.5);
  for (std::size_t k = 1; k < o.turning.index.size(); ++k) {  // no stretch on both sides of a gap
    const double a = d.poses[o.turning.index[k - 1]].t + o.turning.shift_s, b = d.poses[o.turning.index[k]].t + o.turning.shift_s;
    if (imu_gap(d.imu, a, b)) EXPECT_NE(o.turning.stretch[k - 1], o.turning.stretch[k]) << "at " << a << " s";
  }
}

TEST(GyroAttitude, NoiseAndLostPictures) {
  const Truth x;
  for (unsigned seed = 1; seed <= 3; ++seed) {
    Recipe r;
    r.corner_noise_px = 0.3, r.gyro_noise = 0.001, r.accel_noise = 0.01, r.lost = 0.4, r.seed = seed;
    const auto o = calculate(x, simulate(x, r), {}, ("noise, 40 % lost, seed " + std::to_string(seed)).c_str());
    ASSERT_TRUE(o.lever.ok);
    // Regression guards, 2026-12-23. The rotation was predicted under 0.1 deg before building and is not.
    EXPECT_LT(o.deg, 0.2);  // measured at most 0.116, in the Python reference on the same data 0.116
    EXPECT_LT(o.ms, 0.1);   // measured at most 0.028
    EXPECT_LT(o.mm, 3.0);   // measured at most 1.54
  }
}

// The board taken for one turned by 90 deg in every 20th picture: far beyond 6 sigma.
GyroAttitudeInput with_turned_boards(const Truth& x) {
  Recipe r;
  r.corner_noise_px = 0.3, r.gyro_noise = 0.001, r.accel_noise = 0.01;
  auto d = simulate(x, r);
  for (std::size_t k = 7; k < d.poses.size(); k += 20) d.poses[k].R_ct = d.poses[k].R_ct * turn({0, 0, rad(90)});
  return d;
}

TEST(GyroAttitude, BeyondSixSigmaNoPictureIsLeftOutUnlessAsked) {
  const Truth x;
  const auto d = with_turned_boards(x);
  const auto o = calculate(x, d, {}, "boards turned, weights only");
  ASSERT_TRUE(o.lever.ok);
  EXPECT_EQ(o.turning.inliers, o.turning.pictures);
  EXPECT_EQ(o.turning.beyond_6_sigma, 0u);
  EXPECT_EQ(left_out_note(o.turning, {}), "");  // and nothing is said about it
}

TEST(GyroAttitude, WithTheSixSigmaRuleTheValuesOfVersion100ComeAgain) {
  const Truth x;
  const auto d = with_turned_boards(x);
  GyroAttitudeParams p;
  p.leave_out_beyond_6_sigma = true;
  const auto o = calculate(x, d, p, "boards turned, 6 sigma rule");
  ASSERT_TRUE(o.lever.ok);
  EXPECT_GT(o.turning.beyond_6_sigma, 0u);
  EXPECT_EQ(o.turning.inliers + o.turning.beyond_6_sigma, o.turning.pictures);
  EXPECT_NE(left_out_note(o.turning, p).find(std::to_string(o.turning.beyond_6_sigma) + " pictures beyond 6 sigma"), std::string::npos);
  // Calculated by the code of 1.0.0 on this same input (82db0ab, 2026-12-23), printed with nine digits; the room is for other processors.
  EXPECT_EQ(o.turning.pictures, 1361u);
  EXPECT_EQ(o.turning.inliers, 1293u);
  EXPECT_NEAR(o.deg, 0.042904827, 1e-5);
  EXPECT_NEAR(o.turning.shift_s, -0.020003732963, 1e-9);
  EXPECT_NEAR(o.lever.t_ci[0], -0.049566747418, 1e-7);
  EXPECT_NEAR(o.lever.t_ci[1], 0.030757008076, 1e-7);
  EXPECT_NEAR(o.lever.t_ci[2], -0.070675037221, 1e-7);
  EXPECT_NEAR(o.turning.sigma, 0.290333344, 1e-6);
}

// Pictures whose corners are all off in one direction put the camera some centimetres away from its place. The lever arm must
// hold, and must follow a small turn of the rotation by a small step: no rule may switch between two answers.
TEST(GyroAttitude, WrongPicturesNeitherMoveTheLeverArmNorMakeItJump) {
  const Truth x;
  Recipe r;
  r.corner_noise_px = 0.3, r.gyro_noise = 0.001, r.accel_noise = 0.01;
  auto d = simulate(x, r);
  for (std::size_t k = 7; k < d.views.size(); k += 20) {  // 5 % of them, by 20 px
    const double a = static_cast<double>(k);
    const cv::Point2f off(static_cast<float>(20 * std::cos(a)), static_cast<float>(20 * std::sin(a)));
    for (auto& q : d.views[k].image_points) q += off;
    cv::Vec3d rvec, tvec;
    cv::solvePnP(d.views[k].object_points, d.views[k].image_points, d.cam.K(), d.cam.opencv_radtan(), rvec, tvec);
    d.poses[k].R_ct = turn(rvec);
    d.poses[k].p_tc = -(d.poses[k].R_ct.t() * tvec);
  }
  const auto o = calculate(x, d, {}, "5 % of the pictures wrong");
  ASSERT_TRUE(o.lever.ok);
  EXPECT_LT(o.deg, 0.1);  // regression guards, 2026-12-23: measured 0.038 deg and 0.85 mm
  EXPECT_LT(o.mm, 3.0);
  const auto places = camera_places(d, o.turning);
  std::mt19937 rng(3);
  std::normal_distribution<double> n01(0.0, 1.0);
  double most = 0;
  for (int i = 0; i < 12; ++i) {
    const cv::Vec3d v = testing::draw_vec3(n01, rng);
    const cv::Matx33d D = turn(v * (rad(0.05) / cv::norm(v)));
    TurnFit t = o.turning;
    t.R_ci = D * o.turning.R_ci;
    for (std::size_t k = 0; k < t.R_ti.size(); ++k) {  // the camera's own attitude kept: the IMU's turns, and the stretch with it
      t.R_ti[k] = o.turning.R_ti[k] * o.turning.R_ci.t() * t.R_ci;
      t.R_ts[k] = t.R_ti[k] * o.turning.R_ti[k].t() * o.turning.R_ts[k];
    }
    const auto moved = fit_lever_arm(d, t, places, {});
    ASSERT_TRUE(moved.ok);
    most = std::max(most, cv::norm(moved.t_ci - o.lever.t_ci) * 1e3);
  }
  std::printf("[ gyro att. ] R_ci turned by 0.05 deg in 12 directions moves the lever arm by %.2f mm at most\n", most);
  EXPECT_GT(most, 0.01);  // the turn reached the calculation
  EXPECT_LT(most, 1.5);   // regression guard, 2026-12-23: measured 0.61
}

TEST(GyroAttitude, SaysThatTheFocalLengthIsWrongAndDoesNotCorrectIt) {
  const Truth x;
  Recipe r;
  r.side_m = 0.2;  // only a push to the side as well tells the focal length from the size of the board
  r.focal_factor = 1.01;
  const auto o = calculate(x, simulate(x, r), {}, "focal length 1 % too long");
  ASSERT_TRUE(o.lever.ok);
  ASSERT_TRUE(o.lever.size_ok);
  EXPECT_NEAR(o.lever.focal_error, 0.01, 0.003);
  EXPECT_NEAR(o.lever.board_error, 0.0, 0.003);
  EXPECT_GT(o.mm, 10.0);  // 1 % of 2.5 m along the view: the lever arm carries the error, as it must while nothing is corrected
}

TEST(GyroAttitude, RefusesWhatTheMotionDoesNotDetermine) {
  const Truth x;
  for (const auto motion : {Recipe::Motion::OneAxis, Recipe::Motion::Rest}) {
    Recipe r;
    r.motion = motion;
    const auto f = fit_turning(simulate(x, r), {});
    EXPECT_FALSE(f.ok);
    EXPECT_NE(f.message.find("more than one axis"), std::string::npos) << f.message;
  }
}

// KI-41: the area of use can cut a board down to one line of corners. The gate of every camera + IMU run and of the
// collecting page took such a picture with a pose that is not a number. Synthetic, the rig's board and camera.
TEST(TargetPose, OneLineOfCornersIsNotAPoseAndARowOfTagsIs) {
  const auto cam = simulate(Truth{}, {}).cam;
  targets::AprilGrid grid;
  grid.tag_rows = grid.tag_cols = 6, grid.tag_size_m = 0.066, grid.tag_spacing = 0.30303;
  const targets::TargetConfig target = grid;
  std::vector<int> ids;
  std::vector<cv::Point3f> board;
  for (int i = 0; i < 144; ++i) {
    const auto o = targets::object_point(target, i);
    ids.push_back(i);
    board.emplace_back(static_cast<float>(o[0]), static_cast<float>(o[1]), static_cast<float>(o[2]));
  }
  std::mt19937 rng(5);
  std::uniform_real_distribution<double> u(-1, 1);
  std::normal_distribution<double> n(0, 0.3);
  int lines = 0;
  for (int k = 0; k < 4000 && lines < 100; ++k) {
    const double rx = 0.4 * u(rng), ry = 0.4 * u(rng), rz = 0.05 * u(rng), x = -0.25 + 0.05 * u(rng), y = 0.42 + 0.15 * u(rng), z = 2.0 + 0.7 * u(rng);
    std::vector<cv::Point2f> px;
    cv::projectPoints(board, cv::Vec3d(rx, ry, rz), cv::Vec3d(x, y, z), cam.K(), cam.opencv_radtan(), px);
    std::vector<std::array<double, 2>> corners;
    double line = 0, after_line = 1e9;  // how far out the first line of corners reaches, and where the others begin
    for (std::size_t i = 0; i < px.size(); ++i) {
      const double cx = px[i].x + n(rng), cy = px[i].y + n(rng), r = std::hypot(cx - cam.cx, cy - cam.cy);
      corners.push_back({cx, cy});
      if (board[i].y < 1e-6f) line = std::max(line, r);
      else after_line = std::min(after_line, r);
    }
    if (line >= after_line) continue;
    AreaOfUse area;
    area.source = "validated", area.cx = cam.cx, area.cy = cam.cy, area.radius_px = 0.5 * (line + after_line);
    const auto cut = target_pose(cam, target, ids, corners, area, 3.0);
    ASSERT_EQ(cut.view.ids.size(), 12u);
    EXPECT_EQ(cut.outcome, TargetPose::Outcome::Unsolved) << "picture " << k;
    ++lines;
    // One row of tags of the same picture, one tag high, is enough (ids 0 to 23: the first six tags).
    const auto row = target_pose(cam, target, {ids.begin(), ids.begin() + 24}, {corners.begin(), corners.begin() + 24}, {}, 3.0);
    EXPECT_EQ(row.outcome, TargetPose::Outcome::Posed) << "picture " << k;
  }
  EXPECT_EQ(lines, 100);
}

TEST(GyroAttitude, RefusesTooLittleData) {
  const Truth x;
  auto d = simulate(x, {});
  auto few = d;
  few.poses.resize(4), few.views.resize(4);
  const auto f = fit_turning(few, {});
  EXPECT_FALSE(f.ok);
  EXPECT_NE(f.message.find("no stretch"), std::string::npos) << f.message;
  // A gap in every second: the turning may be found, but no two half-second steps hang together.
  std::vector<ImuSample> kept;
  for (const auto& s : d.imu) {
    if (std::fmod(s.t, 1.0) < 0.9) kept.push_back(s);
  }
  d.imu = kept;
  const auto o = calculate(x, d, {}, "a gap in every second");
  EXPECT_FALSE(o.lever.ok);
  if (o.turning.ok) EXPECT_GT(o.lever.gap_triples, 0u);
}

// ---- the method in the program: a candidate, with today's turning check deciding and its own measures as information

model::Run recorded_run() {
  model::Run run;
  run.algorithm_id = "camera_imu.gyro_attitude";
  run.algorithm_version = "1.1.0";
  run.status = model::RunStatus::Succeeded;
  run.result = {{"timeshift_cam_imu_s", -0.02}};
  run.diagnostics = {
      {"excitation_rad_s", {0.3, 0.4, 0.5}}, {"correlation_peak", 0.99}, {"residual_rms_rad_s", 0.01}, {"max_shift_s", 0.1},
      {"segments", {{"rotation_diff_deg", 0.1}, {"timeshift_diff_ms", 0.1}, {"translation_diff_m", 0.002}}},
      {"accel", {{"residual_rms_m_s", 0.01}, {"gravity_norm_m_s2", 9.80}, {"trajectory_scale", 1.001}, {"triples", 900}, {"triples_with_gap", 0}}},
      {"imu_support", {{"pairs", 1000}, {"pairs_with_gap", 0}}},
      {"intrinsics_area_of_use", {{"source", "validated"}, {"radius_px", 1000.0}, {"max_corner_radius_used_px", 900.0}, {"views_posed", 100},
                                  {"views_posed_without_area", 100}}},
      {"gyro_attitude", {{"stretches", 12}, {"pictures", 2000}, {"pictures_left_out", 3}, {"held_s", 118.0}, {"span_s", 120.0}, {"sigma_px", 0.6},
                         {"median_difference_deg", 0.2}, {"excitation_rad_s", {0.31, 0.41, 0.51}}, {"stated_translation_std_m", {0.001, 0.002, 0.001}}}}};
  return run;
}
std::vector<model::CheckResult> judge(const model::Run& run) {
  model::Task task;
  CancelToken never;
  const ValidationContext ctx{run, fs::path(), task, model::ValidationMode::Acceptance, {}, {}, never};
  return Registry::builtin().validator("camera_imu.gyro_attitude.checks")->validate(ctx).checks;
}
const model::CheckResult& named(const std::vector<model::CheckResult>& checks, const std::string& id) {
  const auto it = std::find_if(checks.begin(), checks.end(), [&](const model::CheckResult& c) { return c.id == id; });
  EXPECT_NE(it, checks.end()) << id;
  static const model::CheckResult none;
  return it == checks.end() ? none : *it;
}

TEST(GyroAttitudeChecks, ACandidateThatIsNotTheDefault) {
  const auto algo = Registry::builtin().algorithm("camera_imu.gyro_attitude");
  ASSERT_TRUE(algo);
  EXPECT_FALSE(algo->info().caution.empty());
  EXPECT_FALSE(algo->info().default_for_kind);
  EXPECT_FALSE(algo->check_settings({{"target", {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}}}, {"refine", "ceres"}}).ok());
}

TEST(GyroAttitudeChecks, TheSixSigmaRuleIsASettingAndOff) {
  const auto algo = Registry::builtin().algorithm("camera_imu.gyro_attitude");
  EXPECT_EQ(algo->info().version, "1.2.2");
  auto settings = algo->info().default_settings();
  EXPECT_EQ(settings.at("leave_out_beyond_6_sigma"), false);
  settings["target"] = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
  EXPECT_TRUE(algo->check_settings(settings).ok());
  settings["leave_out_beyond_6_sigma"] = true;
  EXPECT_TRUE(algo->check_settings(settings).ok());
  settings["leave_out_beyond_6_sigma"] = "yes";
  EXPECT_FALSE(algo->check_settings(settings).ok());
  auto before = recorded_run();  // a run of 1.0.0 is still judged
  before.algorithm_version = "1.0.0";
  EXPECT_EQ(model::compute_outcome(judge(before)), model::Outcome::Passed);
}

TEST(GyroAttitudeChecks, TodaysTurningCheckDecides) {
  auto run = recorded_run();
  EXPECT_EQ(model::compute_outcome(judge(run)), model::Outcome::Passed);
  run.diagnostics["excitation_rad_s"] = {0.19, 0.4, 0.5};  // whatever the gyro's own measure says
  const auto checks = judge(run);
  EXPECT_EQ(named(checks, "rotational_excitation").status, model::CheckStatus::Failed);
  EXPECT_EQ(named(checks, "rotational_excitation").check_class, model::CheckClass::Mandatory);
  EXPECT_EQ(model::compute_outcome(checks), model::Outcome::Failed);
}

// Two checks that decide are kept from the standard method, with its class and limit.
TEST(GyroAttitudeChecks, CameraAndImuMustShowTheSameMotion) {
  const auto& own = Registry::builtin().algorithm("camera_imu.gyro_attitude")->info();
  const auto& standard = Registry::builtin().algorithm("camera_imu.accel_lever_arm")->info();
  for (const char* id : {"rotational_excitation", "correlation_peak", "residual_rms"}) {
    const auto *a = find_check(own, id), *b = find_check(standard, id);
    ASSERT_TRUE(a && b) << id;
    EXPECT_EQ(a->check_class, b->check_class) << id;
    EXPECT_EQ(a->default_threshold, b->default_threshold) << id;
  }
  auto run = recorded_run();
  run.diagnostics["correlation_peak"] = 0.89;
  EXPECT_EQ(model::compute_outcome(judge(run)), model::Outcome::Failed);
  run = recorded_run();
  run.diagnostics["residual_rms_rad_s"] = 0.051;
  EXPECT_EQ(model::compute_outcome(judge(run)), model::Outcome::Failed);
}

TEST(GyroAttitudeChecks, HalvesThatDisagreeFail) {
  auto run = recorded_run();
  run.diagnostics["segments"]["translation_diff_m"] = 0.03;
  EXPECT_EQ(model::compute_outcome(judge(run)), model::Outcome::Failed);
}

TEST(GyroAttitudeChecks, ItsOwnMeasuresAreInformationWithoutALimit) {
  auto run = recorded_run();
  const auto checks = judge(run);
  for (const char* id : {"gyro_turning", "picture_gyro_difference", "pictures_with_imu", "stretches_held", "stated_translation_std", "focal_and_board"}) {
    EXPECT_TRUE(model::is_information(named(checks, id))) << id;
    EXPECT_FALSE(named(checks, id).reason.empty()) << id;
  }
  EXPECT_DOUBLE_EQ(named(checks, "gyro_turning").value.get<double>(), 0.31);
  // A focal length is named only where the motion tells it from the size of the board.
  EXPECT_TRUE(named(checks, "focal_and_board").value.is_null());
  auto& size = run.diagnostics["gyro_attitude"]["focal_and_board"];
  size = {{"focal_error", 0.011}, {"focal_stated_std", 0.001}, {"board_error", 0.0}, {"board_stated_std", 0.001}, {"correlation", 0.95}};
  EXPECT_TRUE(named(judge(run), "focal_and_board").value.is_null());
  size["correlation"] = 0.4;
  const auto told = judge(run);
  EXPECT_NEAR(named(told, "focal_and_board").value.get<double>(), 1.1, 1e-9);
  EXPECT_NE(named(told, "focal_and_board").reason.find("Nothing was corrected"), std::string::npos);
  EXPECT_EQ(model::compute_outcome(told), model::Outcome::Passed);  // said, and decides nothing
}

}  // namespace
}  // namespace mscal::algorithms::camera_imu
