// Camera-IMU rotation / time-offset: synthetic known answers that pin the conventions
// (T_cam_imu direction and the sign of timeshift_cam_imu, t_imu = t_cam + shift).

#include <gtest/gtest.h>

#include <algorithm>

#include <iostream>
#include <random>

#include <opencv2/calib3d.hpp>

#include "camera_imu/imu_support.hpp"
#include "camera_imu/lever_arm.hpp"
#include "mscal/algorithms/algorithm.hpp"
#include "camera_imu/rotation_offset.hpp"

namespace mscal::algorithms::camera_imu {
namespace {

cv::Vec3d true_rate(double t) {  // rotation about all axes, IMU frame
  return {0.9 * std::sin(2 * M_PI * 0.31 * t + 0.2) + 0.4 * std::sin(2 * M_PI * 1.3 * t),
          0.7 * std::sin(2 * M_PI * 0.47 * t + 1.1) + 0.3 * std::sin(2 * M_PI * 0.9 * t + 2.0),
          1.1 * std::sin(2 * M_PI * 0.23 * t + 2.3) + 0.2 * std::sin(2 * M_PI * 1.7 * t + 0.5)};
}

struct Scene {
  GyroSeries measured;
  std::vector<CameraRate> cam;
};

Scene make_scene(const cv::Matx33d& R, double shift, const cv::Vec3d& bias, unsigned seed) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> gyro_noise(0, 0.005), cam_noise(0, 0.01);
  // Noise-free fine signal for exact interval means.
  std::vector<double> tf;
  std::vector<cv::Vec3d> wf;
  for (double t = 0; t <= 62.0; t += 0.0005) {
    tf.push_back(t);
    wf.push_back(true_rate(t));
  }
  const GyroSeries truth(tf, wf);
  std::vector<double> tg;
  std::vector<cv::Vec3d> wg;
  for (double t = 0; t <= 62.0; t += 0.005) {  // 200 Hz gyro with bias and noise (IMU clock)
    tg.push_back(t);
    wg.push_back(true_rate(t) + bias + cv::Vec3d(gyro_noise(rng), gyro_noise(rng), gyro_noise(rng)));
  }
  std::vector<CameraRate> cam;
  for (double t = 1.0; t + 0.05 <= 60.0; t += 0.05) {  // 20 Hz camera (camera clock)
    const cv::Vec3d w = R * truth.mean(t + shift, t + 0.05 + shift);  // t_imu = t_cam + shift
    cam.push_back({t, t + 0.05, w + cv::Vec3d(cam_noise(rng), cam_noise(rng), cam_noise(rng))});
  }
  return {GyroSeries(tg, wg), cam};
}

void expect_recovers(double shift) {
  cv::Matx33d R;
  cv::Rodrigues(cv::Vec3d(0.3, -1.2, 2.0), R);
  const cv::Vec3d bias(0.01, -0.02, 0.005);
  const Scene s = make_scene(R, shift, bias, 3);
  const auto e = estimate_shift(s.cam, s.measured, 0.1);
  ASSERT_TRUE(e.ok);
  EXPECT_NEAR(e.shift_s, shift, 0.001) << "timeshift sign or value wrong";
  EXPECT_GT(e.peak, 0.95);
  const auto r = estimate_rotation(s.cam, s.measured, e.shift_s);
  ASSERT_TRUE(r.ok);
  EXPECT_LT(rotation_angle_deg(r.R_cam_imu, R), 0.2) << "T_cam_imu direction wrong";
  EXPECT_LT(cv::norm(r.gyro_bias - bias), 0.002);
  EXPECT_LT(r.residual_rms, 0.03);
  EXPECT_GT(r.excitation[0], 0.2);  // all axes excited
}

TEST(CameraImu, RecoversPositiveShiftRotationAndBias) { expect_recovers(+0.0123); }
TEST(CameraImu, RecoversNegativeShift) { expect_recovers(-0.020); }

// KI-11: the gyro mean across a gap is a straight line, not the motion. Such pairs are left out, so a recording
// with pauses gives the answer of the motion that was measured.
TEST(CameraImu, MotionAcrossAnImuGapIsLeftOut) {
  const GyroSeries g({0.0, 0.04, 0.08, 0.5, 0.54}, std::vector<cv::Vec3d>(5));
  EXPECT_TRUE(g.covers(0.01, 0.08));
  EXPECT_TRUE(g.covers(0.5, 0.54));
  EXPECT_FALSE(g.covers(0.07, 0.09));
  EXPECT_FALSE(g.covers(0.2, 0.3));
  EXPECT_FALSE(g.covers(0.49, 0.52));
  EXPECT_TRUE(g.spans(0.2, 0.3));
  EXPECT_FALSE(g.covers(0.5, 0.6));  // past the end

  cv::Matx33d R;
  cv::Rodrigues(cv::Vec3d(0.3, -1.2, 2.0), R);
  const Scene s = make_scene(R, 0.0123, {0.01, -0.02, 0.005}, 3);
  std::vector<double> t;
  std::vector<cv::Vec3d> w;
  std::vector<ImuSample> imu;
  data::ImuColumns c;
  c.origin_ns = 1, c.nominal_dt_s = 0.005, c.dt_max_s = 0.4;
  for (double ti = 0; ti <= 62.0; ti += 0.005) {
    if (std::fmod(ti, 2.0) < 0.4) continue;  // 0.4 s lost every 2 s
    t.push_back(ti), w.push_back(true_rate(ti) + cv::Vec3d(0.01, -0.02, 0.005));
    imu.push_back({ti, w.back(), {}});
  }
  c.count = t.size();
  EXPECT_TRUE(imu_gap(imu, 1.9, 2.5));
  EXPECT_TRUE(imu_gap(imu, 2.1, 2.2));
  EXPECT_FALSE(imu_gap(imu, 2.5, 3.9));
  const GyroSeries gyro(t, w);
  const auto e = estimate_shift(s.cam, gyro, 0.1);
  const auto r = estimate_rotation(s.cam, gyro, e.shift_s);
  ASSERT_TRUE(e.ok && r.ok);
  EXPECT_NEAR(e.shift_s, 0.0123, 0.001);
  EXPECT_LT(rotation_angle_deg(r.R_cam_imu, R), 0.2);
  EXPECT_GT(r.inliers, r.pairs * 95 / 100) << "nothing interpolated is left for the outlier rule to find";

  // The record of it, and the check on that record.
  const Json d = imu_support(c, s.cam, gyro, e.shift_s);
  const double lost = d["pairs_with_gap"].get<double>() / d["pairs"].get<double>();
  EXPECT_GT(lost, 0.2);
  EXPECT_LT(lost, 0.3);
  AlgorithmInfo info;
  info.checks = {imu_support_spec()};
  model::Run run;
  const auto check = [&] {
    std::vector<model::CheckResult> out;
    push_imu_support(info, run, Json::object(), [](const CheckSpec&) { return true; }, out);
    return out.at(0);
  };
  EXPECT_EQ(check().status, model::CheckStatus::Skipped) << "a run from before the check";
  run.diagnostics[kImuSupportKey] = d;
  EXPECT_EQ(check().status, model::CheckStatus::Passed);
  EXPECT_NE(check().reason.find("pairs left out"), std::string::npos) << check().reason;
  EXPECT_TRUE(enough_pairs(d, "frame pairs").ok());
  EXPECT_FALSE(enough_pairs(Json{{"pairs", 100}, {"pairs_with_gap", 51}}, "frame pairs").ok());
  run.diagnostics[kImuSupportKey]["pairs_with_gap"] = 0.6 * d["pairs"].get<double>();
  EXPECT_EQ(check().status, model::CheckStatus::Failed);

  // An IMU that always samples farther apart than that cannot be used, and says why.
  c.nominal_dt_s = 0.1;
  const auto slow = check_imu(c, "the camera");
  ASSERT_FALSE(slow.ok());
  EXPECT_NE(slow.error().message.find("100 ms apart"), std::string::npos) << slow.error().message;
}

// A half whose motion the IMU did not measure has no time shift. Its default of 0 is close to most real offsets and
// must not read as agreement between the halves.
TEST(CameraImu, AHalfWithoutATimeShiftDoesNotAgree) {
  const Scene s = make_scene(cv::Matx33d::eye(), 0.002, {}, 3);
  std::vector<CameraRate> first, late = s.cam;
  for (const auto& c : s.cam) {
    if (c.t1 < 30) first.push_back(c);
  }
  for (auto& c : late) c.t0 += 100, c.t1 += 100;  // after the IMU stopped
  const auto a = estimate_shift(first, s.measured, 0.1), b = estimate_shift(late, s.measured, 0.1), all = estimate_shift(s.cam, s.measured, 0.1);
  ASSERT_TRUE(a.ok && all.ok);
  ASSERT_FALSE(b.ok);
  EXPECT_LT(shift_diff_ms(a, all), 1);
  EXPECT_EQ(shift_diff_ms(a, b), 1e9);
  EXPECT_EQ(shift_diff_ms(b, a), 1e9);
  EXPECT_EQ(shift_diff_ms(b, b), 1e9);
}

// Advisory lever_arm_support on the run's record.
TEST(CameraImu, LeverArmSupportIsShownAndDecidesNothing) {
  AlgorithmInfo info;
  info.checks = {lever_arm_support_spec()};
  model::Run run;
  const auto check = [&] {
    std::vector<model::CheckResult> out;
    push_lever_arm_support(info, run, Json::object(), [](const CheckSpec&) { return true; }, out);
    return out.at(0);
  };
  EXPECT_EQ(check().status, model::CheckStatus::Skipped);
  run.diagnostics["accel"] = {{"triples", 1365}};
  EXPECT_EQ(check().status, model::CheckStatus::Skipped) << "a run from before the windows were counted";
  run.diagnostics["accel"]["triples_with_gap"] = 0;
  EXPECT_EQ(check().status, model::CheckStatus::Passed);
  EXPECT_TRUE(check().reason.empty()) << check().reason;
  run.diagnostics["accel"] = {{"triples", 114}, {"triples_with_gap", 1251}};
  const auto few = check();
  EXPECT_EQ(few.check_class, model::CheckClass::Advisory);
  EXPECT_EQ(few.status, model::CheckStatus::Failed);
  EXPECT_NEAR(few.value.get<double>(), 0.0835, 1e-3);
  EXPECT_NE(few.reason.find("114 of 1365 windows"), std::string::npos) << few.reason;
}

// Short gaps that come often leave most pairs whole and the lever arm nothing: the run has to say that it was the gaps.
TEST(CameraImu, TheLeverArmNamesTheGapsThatTookItsData) {
  const auto estimate = [](double lost_s, double every_s, double posed_s) {
    std::vector<ImuSample> imu;
    std::vector<PoseSample> poses;
    for (int i = 0; i <= 6000; ++i) {
      const double t = i * 0.005;
      if (lost_s == 0 || std::fmod(t, every_s) >= lost_s) imu.push_back({t, {}, {0, 0, 9.81}});
    }
    for (double t = 1; t < 1 + posed_s; t += 0.05) poses.push_back({t, cv::Matx33d::eye(), {}});
    return estimate_lever_arm(poses, imu, cv::Matx33d::eye(), {}, 0, {});
  };
  const auto often = estimate(0.08, 0.6, 20);
  EXPECT_FALSE(often.ok);
  EXPECT_EQ(often.triples, 0u);
  EXPECT_GT(often.gap_triples, 300u);
  EXPECT_EQ(lever_arm_failure(often, 0.5, "camera poses"),
            "accelerometer fit failed: only 0 stretches of 1.0 s have camera poses and IMU data throughout (need >= 20); " +
                std::to_string(often.gap_triples) + " more have an IMU gap within");
  // Too few poses: no word of gaps.
  const auto brief = estimate(0, 1, 1.2);
  EXPECT_FALSE(brief.ok);
  EXPECT_EQ(brief.gap_triples, 0u);
  EXPECT_EQ(lever_arm_failure(brief, 0.5, "camera poses").find("gap"), std::string::npos);
  // Enough data, no motion.
  const auto still = estimate(0, 1, 20);
  EXPECT_FALSE(still.ok);
  EXPECT_NE(lever_arm_failure(still, 0.5, "camera poses").find("does not determine"), std::string::npos);
}

TEST(CameraImu, CameraRatesFromPoses) {
  // Camera rotating at a constant body rate w: R_tc(t) = R0 exp([w]x t), R_ct = R_tc^T.
  const cv::Vec3d w(0.2, -0.5, 0.9);
  std::vector<double> t;
  std::vector<cv::Matx33d> Rct;
  cv::Matx33d R0;
  cv::Rodrigues(cv::Vec3d(0.1, 0.2, 0.3), R0);
  for (int k = 0; k < 20; ++k) {
    cv::Matx33d E;
    cv::Rodrigues(w * (0.05 * k), E);
    t.push_back(0.05 * k);
    Rct.push_back((R0 * E).t());
  }
  t.erase(t.begin() + 10);  // a missed detection creates a 0.1 s gap
  Rct.erase(Rct.begin() + 10);
  const auto rates = camera_rates(t, Rct, 0.075);
  ASSERT_EQ(rates.size(), 17u);  // 18 pairs minus the gap
  for (const auto& r : rates) EXPECT_LT(cv::norm(r.w - w), 1e-9);
}

TEST(CameraImu, EurocTbsConvention) {
  // EuRoC sensor.yaml T_BS maps sensor -> body (body = IMU): p_imu = T_BS p_cam,
  // so T_cam_imu = inverse(T_BS). Check with a point round trip.
  cv::Matx33d R;
  cv::Rodrigues(cv::Vec3d(0.02, -0.03, 1.57), R);
  const cv::Vec3d t(-0.0216, -0.0647, 0.0098);
  const cv::Vec3d p_cam(0.3, -0.2, 1.5);
  const cv::Vec3d p_imu = R * p_cam + t;              // T_BS
  const cv::Vec3d back = R.t() * p_imu - R.t() * t;   // T_cam_imu = [R^T, -R^T t]
  EXPECT_LT(cv::norm(back - p_cam), 1e-12);
  EXPECT_NEAR(rotation_angle_deg(R.t(), R.t()), 0.0, 1e-9);
}

TEST(CameraImu, QuaternionOfIdentityAndHalfTurn) {
  const auto q = quaternion_xyzw(cv::Matx33d::eye());
  EXPECT_NEAR(q[3], 1.0, 1e-12);
  cv::Matx33d R;
  cv::Rodrigues(cv::Vec3d(0, 0, M_PI), R);
  const auto h = quaternion_xyzw(R);
  EXPECT_NEAR(std::abs(h[2]), 1.0, 1e-9);
}

// ---- translation (lever arm) from the accelerometer: pose-level synthetic known answers

// Smooth 6-DoF camera motion in front of a target (target frame = world).
struct Motion {
  double rot_amp = 1.0;  // scales the rotation (low values: lever arm barely observable)
  cv::Matx33d R_tc(double t) const {
    const cv::Vec3d phi(rot_amp * 0.5 * std::sin(1.7 * t), rot_amp * 0.45 * std::sin(2.1 * t + 1.0), rot_amp * 0.35 * std::sin(1.3 * t + 0.4));
    cv::Matx33d R;
    cv::Rodrigues(phi, R);
    return cv::Matx33d(1, 0, 0, 0, -1, 0, 0, 0, -1) * R;  // camera looking at the target (z towards it)
  }
  cv::Vec3d p_tc(double t) const {
    return {0.3 * std::sin(0.9 * t + 0.3) + 0.1 * std::sin(2.3 * t), 0.25 * std::sin(1.1 * t), 1.0 + 0.15 * std::sin(0.7 * t + 1.0)};
  }
};

struct ImuTruth {
  cv::Matx33d R_ci;
  cv::Vec3d t_ci{0.07, -0.03, 0.05}, gyro_bias{0.01, -0.02, 0.005}, accel_bias{0.05, -0.08, 0.1};
  cv::Vec3d gravity{0, 0, 0};
  double shift = 0.0123;
  ImuTruth() {
    cv::Rodrigues(cv::Vec3d(0.3, -1.2, 2.0), R_ci);
    gravity = cv::Vec3d(1.2, 1.5, 9.6) * (9.81 / cv::norm(cv::Vec3d(1.2, 1.5, 9.6)));
  }
};

void simulate(const Motion& m, const ImuTruth& x, unsigned seed, std::vector<PoseSample>* poses, std::vector<ImuSample>* imu) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> pos_noise(0, 0.001), rot_noise(0, 0.05 * CV_PI / 180), gyro_noise(0, 0.003),
      acc_noise(0, 0.03);
  const double h = 1e-4;
  for (double t = 0; t <= 60.0; t += 0.05) {  // 20 Hz camera
    cv::Matx33d E;
    cv::Rodrigues(cv::Vec3d(rot_noise(rng), rot_noise(rng), rot_noise(rng)), E);
    poses->push_back({t, (m.R_tc(t) * E).t(), m.p_tc(t) + cv::Vec3d(pos_noise(rng), pos_noise(rng), pos_noise(rng))});
  }
  for (double ti = 0.5; ti <= 59.5; ti += 0.005) {  // 200 Hz IMU, IMU clock: t_imu = t_cam + shift
    const double t = ti - x.shift;
    const cv::Matx33d R = m.R_tc(t);
    const cv::Matx33d W = R.t() * (m.R_tc(t + h) - m.R_tc(t - h)) * (1 / (2 * h));  // [w_c]x
    const cv::Vec3d w_c(W(2, 1), W(0, 2), W(1, 0));
    // IMU position p_ti = p_tc + R_tc t_ci; specific force in the IMU frame.
    const auto p_ti = [&](double s) { return m.p_tc(s) + m.R_tc(s) * x.t_ci; };
    const cv::Vec3d acc = (p_ti(t + h) - 2 * p_ti(t) + p_ti(t - h)) * (1 / (h * h));
    const cv::Matx33d R_ti = R * x.R_ci;  // target <- camera <- IMU
    ImuSample s;
    s.t = ti;
    s.gyro = x.R_ci.t() * w_c + x.gyro_bias + cv::Vec3d(gyro_noise(rng), gyro_noise(rng), gyro_noise(rng));
    s.accel = R_ti.t() * (acc - x.gravity) + x.accel_bias + cv::Vec3d(acc_noise(rng), acc_noise(rng), acc_noise(rng));
    imu->push_back(s);
  }
}

TEST(CameraImu, LeverArmRecoveredWithKnownRotation) {
  const ImuTruth x;
  std::vector<PoseSample> poses;
  std::vector<ImuSample> imu;
  simulate(Motion{}, x, 5, &poses, &imu);
  LeverArmParams p;
  p.estimate_scale = true;
  const auto e = estimate_lever_arm(poses, imu, x.R_ci, x.gyro_bias, x.shift, p);
  ASSERT_TRUE(e.ok);
  std::cout << "lever arm error " << cv::norm(e.t_ci - x.t_ci) << " m, std " << std::sqrt(cv::trace(e.cov_t)) << ", scale "
            << e.scale << ", |g| " << cv::norm(e.gravity_t) << ", residual " << e.residual_rms << ", inliers " << e.inliers << "/"
            << e.triples << "\n";
  EXPECT_LT(cv::norm(e.t_ci - x.t_ci), 0.003);
  EXPECT_NEAR(cv::norm(e.gravity_t), 9.81, 0.02);
  EXPECT_LT(cv::norm(e.gravity_t - x.gravity), 0.05);
  EXPECT_LT(cv::norm(e.accel_bias - x.accel_bias), 0.02);
  // Noise in the spline acceleration attenuates the fitted scale slightly (errors in variables).
  EXPECT_NEAR(e.scale, 1.0, 0.01);
  // The reported uncertainty covers the actual error.
  EXPECT_LT(cv::norm(e.t_ci - x.t_ci), 5 * std::sqrt(cv::trace(e.cov_t)));
}

TEST(CameraImu, FullChainFromPosesAndImu) {
  // Rotation, bias and shift estimated first (as the algorithm does), then the lever arm.
  const ImuTruth x;
  std::vector<PoseSample> poses;
  std::vector<ImuSample> imu;
  simulate(Motion{}, x, 6, &poses, &imu);
  std::vector<double> tc, tg;
  std::vector<cv::Matx33d> Rct;
  std::vector<cv::Vec3d> wg;
  for (const auto& q : poses) tc.push_back(q.t), Rct.push_back(q.R_ct);
  for (const auto& s : imu) tg.push_back(s.t), wg.push_back(s.gyro);
  const GyroSeries gyro(tg, wg);
  const auto rates = camera_rates(tc, Rct, 0.08);
  const auto shift = estimate_shift(rates, gyro, 0.1);
  ASSERT_TRUE(shift.ok);
  const auto rot = estimate_rotation(rates, gyro, shift.shift_s);
  ASSERT_TRUE(rot.ok);
  const auto e = estimate_lever_arm(poses, imu, rot.R_cam_imu, rot.gyro_bias, shift.shift_s, LeverArmParams{});
  ASSERT_TRUE(e.ok);
  EXPECT_NEAR(shift.shift_s, x.shift, 0.001);
  EXPECT_LT(rotation_angle_deg(rot.R_cam_imu, x.R_ci), 0.1);
  EXPECT_LT(cv::norm(e.t_ci - x.t_ci), 0.005);
}

TEST(CameraImu, LeverArmUnobservableWithoutRotation) {
  // Little rotation: the lever arm only enters through angular rate and acceleration.
  const ImuTruth x;
  Motion m;
  m.rot_amp = 0.02;
  std::vector<PoseSample> poses;
  std::vector<ImuSample> imu;
  simulate(m, x, 7, &poses, &imu);
  const auto e = estimate_lever_arm(poses, imu, x.R_ci, x.gyro_bias, x.shift, LeverArmParams{});
  ASSERT_TRUE(e.ok);
  // The (advisory) uncertainty reveals it: well-excited case 4.0 mm, this one more than 5 mm.
  EXPECT_GT(std::sqrt(cv::trace(e.cov_t)), 0.005) << "uncertainty must reveal the poor observability";
  // Acceptance rejects it through the hard observability check (mandatory rotational excitation
  // >= 0.2 rad/s), not through the uncertainty.
  std::vector<double> tc, tg;
  std::vector<cv::Matx33d> Rct;
  std::vector<cv::Vec3d> wg;
  for (const auto& q : poses) tc.push_back(q.t), Rct.push_back(q.R_ct);
  for (const auto& s : imu) tg.push_back(s.t), wg.push_back(s.gyro);
  const auto rot = estimate_rotation(camera_rates(tc, Rct, 0.08), GyroSeries(tg, wg), x.shift);
  EXPECT_LT(rot.excitation[0], 0.2);
}

TEST(CameraImu, FailedScaleFitIsSkippedNotPassed) {
  // A run whose trajectory-scale fit failed has no "trajectory_scale" (NaN is not JSON; an old
  // record could hold null). Validation must skip that required check, never pass or throw.
  auto validator = Registry::builtin().validator("camera_imu.checks");
  ASSERT_TRUE(validator);
  model::Run run;
  run.algorithm_id = "camera_imu.accel_lever_arm";
  run.algorithm_version = "1.0.0";
  run.status = model::RunStatus::Succeeded;
  run.result = {{"timeshift_cam_imu_s", 0.0}};
  run.diagnostics = {{"excitation_rad_s", {0.5, 0.6, 0.7}}, {"correlation_peak", 0.99}, {"residual_rms_rad_s", 0.01},
                     {"max_shift_s", 0.1},
                     {"segments", {{"rotation_diff_deg", 0.1}, {"timeshift_diff_ms", 0.1}, {"translation_diff_m", 0.001}}},
                     {"accel", {{"residual_rms_m_s", 0.01}, {"gravity_norm_m_s2", 9.81}, {"translation_std_m", 0.001}}}};
  model::Task task;
  CancelToken never;
  for (const bool null_value : {false, true}) {
    if (null_value) run.diagnostics["accel"]["trajectory_scale"] = nullptr;
    const ValidationContext ctx{run, fs::path(), task, model::ValidationMode::Acceptance, {}, {}, never};
    const auto out = validator->validate(ctx);
    const auto it = std::find_if(out.checks.begin(), out.checks.end(), [](const model::CheckResult& c) { return c.id == "trajectory_scale"; });
    ASSERT_NE(it, out.checks.end());
    EXPECT_NE(it->status, model::CheckStatus::Passed);
    EXPECT_NE(model::compute_outcome(out.checks), model::Outcome::Passed);
  }
}

}  // namespace
}  // namespace mscal::algorithms::camera_imu
