// lidar_imu: LiDAR-IMU extrinsic and time offset from motion (no target). LiDAR odometry (independent
// of the IMU) gives the LiDAR trajectory; rotation, time shift and gyro bias come from angular
// velocities and the translation (lever arm), gravity and accelerometer bias from IMU pre-integration
// between LiDAR poses — the camera-IMU estimators with the LiDAR in place of the camera and the
// odometry world in place of the target. Unweighted: no IMU noise model is used.

#include "lidar_imu.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

#include "../camera_imu/imu_support.hpp"
#include "../camera_imu/lever_arm.hpp"
#include "../camera_imu/rotation_offset.hpp"
#include "gyro_check.hpp"
#include "lidar_odometry.hpp"
#include "mscal/core/fs.hpp"
#include "mscal/data/dataset_reader.hpp"

namespace mscal::algorithms::lidar_imu {
namespace {

using model::CheckClass;
namespace ci = camera_imu;
constexpr double kGravity = 9.81;

struct Settings {
  double max_shift_s = 0.1;
  double window_s = 0.5;
  int max_scans = 0;
  OdometryParams odo;
};

Result<Settings> parse(const Json& j) {
  Settings s;
  try {
    s.max_shift_s = j.value("max_shift_s", 0.1);
    s.window_s = j.value("window_s", 0.5);
    s.max_scans = j.value("max_scans", 0);
    s.odo.min_range_m = j.value("min_range_m", 1.0);
    s.odo.max_range_m = j.value("max_range_m", 60.0);
    s.odo.source_voxel_m = j.value("source_voxel_m", 0.25);
    s.odo.cell_m = j.value("cell_m", 0.6);
    s.odo.deskew = j.value("deskew", true);
    const std::string map = j.value("odometry_map", std::string("last_scans"));
    if (map != "surroundings" && map != "last_scans") return make_error("settings.invalid", "odometry_map must be surroundings or last_scans");
    s.odo.map = map == "surroundings" ? OdometryMap::Surroundings : OdometryMap::LastScans;
    s.odo.map_reach_m = j.value("map_reach_m", 100.0);
    s.odo.passes = j.value("odometry_passes", 3);
    s.odo.map_scans = j.value("map_scans", 10);
  } catch (const std::exception& e) {
    return make_error("settings.invalid", e.what());
  }
  if (!(s.max_shift_s > 0 && s.max_shift_s <= 1.0)) return make_error("settings.invalid", "max_shift_s must be in (0, 1]");
  if (!(s.window_s >= 0.1 && s.window_s <= 5.0)) return make_error("settings.invalid", "window_s must be in [0.1, 5]");
  if (!(s.odo.source_voxel_m > 0.02 && s.odo.cell_m > 0.1)) return make_error("settings.invalid", "voxel / cell sizes too small");
  if (!(s.odo.map_reach_m >= 1)) return make_error("settings.invalid", "map_reach_m must be 1 or more");
  if (s.odo.passes < 1 || s.odo.passes > 5) return make_error("settings.invalid", "odometry_passes must be 1..5");
  if (s.odo.map_scans < 1 || s.odo.map_scans > 50) return make_error("settings.invalid", "map_scans must be 1..50");
  return s;
}

Json mat_json(const cv::Matx33d& R) {
  return Json::array({Json::array({R(0, 0), R(0, 1), R(0, 2)}), Json::array({R(1, 0), R(1, 1), R(1, 2)}),
                      Json::array({R(2, 0), R(2, 1), R(2, 2)})});
}

double max_std(const cv::Matx33d& cov) {
  cv::Mat w;
  cv::eigen(cv::Mat(cov), w);
  return std::sqrt(std::max(w.at<double>(0), 0.0));
}

// sqrt of the eigenvalues (ascending) of the second moment of the angular acceleration, from gyro
// means over 0.05 s windows: the lever arm is seen through w' x r and w x (w x r), so it needs
// angular acceleration about more than one axis.
cv::Vec3d angular_acceleration_excitation(const std::vector<double>& t, const std::vector<cv::Vec3d>& w) {
  constexpr double kStep = 0.05;
  ci::GyroSeries g(t, w);
  cv::Matx33d m = cv::Matx33d::zeros();
  std::size_t n = 0;
  for (double a = t.front(); a + 2 * kStep <= t.back(); a += kStep) {
    if (!g.covers(a, a + 2 * kStep)) continue;
    const cv::Vec3d acc = (g.mean(a + kStep, a + 2 * kStep) - g.mean(a, a + kStep)) * (1.0 / kStep);
    m += acc * acc.t();
    ++n;
  }
  if (n == 0) return {0, 0, 0};
  m *= 1.0 / static_cast<double>(n);
  cv::Mat ev;
  cv::eigen(cv::Mat(m), ev);  // descending
  return {std::sqrt(std::max(ev.at<double>(2), 0.0)), std::sqrt(std::max(ev.at<double>(1), 0.0)),
          std::sqrt(std::max(ev.at<double>(0), 0.0))};
}

}  // namespace

AlgorithmInfo make_info() {
  AlgorithmInfo info;
  info.id = kAlgorithmId;
  info.version = kAlgorithmVersion;
  info.kind = "lidar_imu";
  info.title = "LiDAR–IMU extrinsic and time offset (motion-based)";
  info.description =
      "T_lidar_imu (rotation and translation), timeshift_lidar_imu, gyro and accelerometer bias from a recording with "
      "rotation about all axes. LiDAR odometry (point-to-plane against the scans before, de-skewed, independent of the "
      "IMU) gives the LiDAR trajectory; rotation and time shift from angular velocities, the lever arm, gravity and accelerometer bias "
      "from IMU pre-integration between LiDAR poses (unweighted linear least squares).";
  info.sensors = {{model::SensorRole::Lidar, "lidar"}, {model::SensorRole::Imu, "imu"}};
  info.caution =
      "Accuracy not formally accepted: known answer only on synthetic data; on real data (Hilti 2021) the "
      "validation failed, and on one of two recordings the LiDAR odometry is 1.8 % short (known issue KI-4).";
  info.recording =
      "The rig rotated about every axis and moved along every axis in a structured environment (walls, corners) for "
      "30 s or more; LiDAR and IMU recorded together.";
  info.settings = {
      {"max_shift_s", "number", 0.1, {}, false, "Time-shift search window +/- [s]"},
      {"window_s", "number", 0.5, {}, true, "Pose spacing for IMU pre-integration in the lever-arm fit [s]"},
      {"max_scans", "int", 0, {}, true, "Scans used from the start (0 = all)"},
      {"min_range_m", "number", 1.0, {}, true, "Ignore LiDAR returns closer than this (sensor body, operator)"},
      {"max_range_m", "number", 60.0, {}, true, "Ignore LiDAR returns beyond this"},
      {"source_voxel_m", "number", 0.25, {}, true, "Voxel size of the registered scan points (surroundings: in the first pass only)"},
      {"cell_m", "number", 0.6, {}, true, "Plane-cell size of the previous scan (surroundings: in the first pass only)"},
      {"deskew", "bool", true, {}, true, "Correct the motion during each sweep with the per-point times"},
      {"odometry_map", "enum", "last_scans", {"last_scans", "surroundings"}, true,
       "last_scans: each scan matched with a few before it; too wide with quick turning (known issue KI-52). surroundings: on trial, "
       "with the scans before and after it, in cells split until flat; not confirmed on real recordings"},
      {"map_reach_m", "number", 100.0, {}, true, "surroundings: length of path before and after a scan from which its map is made [m]"},
      {"map_scans", "int", 10, {}, true,
       "last_scans: refinement passes register each scan to a local map of this many scans (1 = previous scan only)"},
      {"odometry_passes", "int", 3, {}, true,
       "last_scans: odometry passes with deskew: the first de-skews each sweep at constant velocity, later ones along the previous pass's trajectory"},
  };
  info.validator_id = kValidatorId;
  info.checks = {
      {"rotational_excitation", "Smallest rotation-rate excitation (all axes rotated)", CheckClass::Mandatory, 0.2, ">=", "rad/s", true, true},
      {"angular_acceleration_excitation", "Smallest angular-acceleration excitation (lever arm observable)", CheckClass::Mandatory, 0.2, ">=", "rad/s^2", true, true},
      {"correlation_peak", "|w| correlation at the estimated time shift", CheckClass::Mandatory, 0.9, ">=", "", true, true},
      {"residual_rms", "Angular-velocity residual after alignment", CheckClass::Required, 0.05, "<=", "rad/s", true, true},
      {"odometry_failed_pairs", "Fraction of scan pairs the odometry could not register", CheckClass::Required, 0.05, "<=", "fraction", true, true},
      // The gyro is not used by the odometry, so it can tell where a path that fits everywhere is wrong (KI-38, KI-52, KI-65). They say it and decide nothing: with quick
      // turning the usual way is over the limits in right results too. Limits: research/lidar_imu/GYRO_CHECK.md.
      {"gyro_turning_share", "|1 - share| of the gyro's turning that the LiDAR's path shows", CheckClass::Advisory, 0.02, "<=", "", true, true},
      {"gyro_largest_step", "Largest difference between the LiDAR's and the gyro's turn from one scan to the next", CheckClass::Advisory, 1.0, "<=", "deg", true, true},
      {"gyro_drift", "Largest difference between the LiDAR's and the gyro's turn over 10 s, less 1 % of the turning", CheckClass::Advisory, 0.5, "<=", "deg", true, true},
      {"gravity_magnitude", "| |g| - 9.81 | of the estimated gravity", CheckClass::Required, 0.1, "<=", "m/s^2", true, true},
      {"trajectory_scale", "|1 - s| for the LiDAR trajectory vs the accelerometer (odometry or accelerometer scale error)", CheckClass::Required, 0.03, "<=", "", true, true},
      {"segment_rotation_diff", "Rotation difference between halves", CheckClass::Required, 1.0, "<=", "deg", true, true},
      {"segment_timeshift_diff", "Time-shift difference between halves", CheckClass::Required, 5.0, "<=", "ms", true, true},
      {"segment_translation_diff", "Translation difference between halves", CheckClass::Required, 0.03, "<=", "m", true, true},
      {"accel_residual_rms", "Velocity-difference residual per axis (pre-integrated accelerometer vs LiDAR)", CheckClass::Optional, 0.1, "<=", "m/s", true, true},
      // Parameter uncertainty is reference only (requirements 4.12.13): advisory, never Passed/Failed.
      {"translation_std", "Translation standard deviation (unweighted fit; from the residual)", CheckClass::Advisory, 0.01, "<=", "m", true, true},
      {"timeshift_margin", "|time shift| / search window", CheckClass::Advisory, 0.8, "<=", "ratio", true, true},
  };
  info.checks.push_back(ci::imu_support_spec());
  info.checks.push_back(ci::lever_arm_support_spec());
  return info;
}

namespace {

class LidarImuAlgorithm final : public Algorithm {
 public:
  LidarImuAlgorithm() : info_(make_info()) {}
  const AlgorithmInfo& info() const override { return info_; }
  Status check_settings(const Json& j) const override {
    auto s = parse(j);
    if (!s.ok()) return s.error();
    return ok_status();
  }

  RunOutput run(const RunContext& ctx) override {
    RunOutput out;
    auto sr = parse(ctx.run.settings);
    if (!sr.ok()) return fail(out, sr.error().to_string());
    const Settings s = sr.value();
    if (ctx.run.sensors.size() != 2) return fail(out, "task needs a LiDAR and an IMU sensor");

    // ---- streams bound to the two sensors
    const ResolvedDataset* lidar_ds = nullptr;
    const ResolvedDataset* imu_ds = nullptr;
    std::string lidar_stream, imu_stream;
    for (const auto& d : ctx.datasets) {
      for (const auto& b : d.record.streams) {
        if (!lidar_ds && b.sensor_id == ctx.run.sensors[0] && b.kind == "lidar") lidar_ds = &d, lidar_stream = b.stream;
        if (!imu_ds && b.sensor_id == ctx.run.sensors[1] && b.kind == "imu") imu_ds = &d, imu_stream = b.stream;
      }
    }
    if (!lidar_ds || !imu_ds) return fail(out, "dataset streams must be bound to both the LiDAR and the IMU");
    auto lidar_reader = data::open_reader(lidar_ds->record.reader, lidar_ds->path);
    if (!lidar_reader.ok()) return fail(out, lidar_reader.error().to_string());
    auto frames_r = lidar_reader.value()->cloud_frames(lidar_stream);
    if (!frames_r.ok()) return fail(out, frames_r.error().to_string());
    std::vector<data::CloudFrame> frames = frames_r.value();
    if (s.max_scans > 0 && frames.size() > static_cast<std::size_t>(s.max_scans)) frames.resize(static_cast<std::size_t>(s.max_scans));
    if (frames.size() < 30 || frames.front().timestamp_ns == 0) return fail(out, "LiDAR stream needs >= 30 scans with absolute timestamps");

    ctx.progress({"read", "reading the IMU", -1});
    auto imu_reader = data::open_reader(imu_ds->record.reader, imu_ds->path);
    if (!imu_reader.ok()) return fail(out, imu_reader.error().to_string());
    auto g = imu_reader.value()->read_imu(imu_stream, {-1, 0, 1, 2, 3, 4, 5});
    if (!g.ok()) return fail(out, g.error().to_string());
    const auto& gc = g.value();
    if (auto st = ci::check_imu(gc, "the LiDAR"); !st.ok()) return fail(out, st.error().message);
    std::vector<ci::ImuSample> imu;
    std::vector<double> gyro_t;
    std::vector<cv::Vec3d> gyro_w;
    for (std::size_t i = 0; i < gc.count; ++i) {
      ci::ImuSample smp;
      smp.t = gc.columns[0][i];
      smp.gyro = {gc.columns[1][i], gc.columns[2][i], gc.columns[3][i]};
      smp.accel = {gc.columns[4][i], gc.columns[5][i], gc.columns[6][i]};
      imu.push_back(smp);
      gyro_t.push_back(smp.t);
      gyro_w.push_back(smp.gyro);
    }

    // ---- LiDAR odometry (times on the IMU clock's origin, LiDAR clock)
    std::vector<double> t;
    for (const auto& f : frames) t.push_back(static_cast<double>(f.timestamp_ns - gc.origin_ns) * 1e-9);
    std::string load_error;
    const auto load = [&](std::size_t k) {
      Scan scan;
      auto c = data::read_cloud(frames[k].path);
      if (!c.ok()) {
        if (load_error.empty()) load_error = c.error().to_string();
        return scan;
      }
      scan.points.reserve(c.value().points.size());
      for (const auto& p : c.value().points) scan.points.emplace_back(p[0], p[1], p[2]);
      scan.time_s = std::move(c.value().time_s);
      return scan;
    };
    const auto poses = run_odometry(t, load, s.odo, [&] { return ctx.cancel.requested(); }, [&](std::size_t done, std::size_t total) {
      ctx.progress({"odometry", "LiDAR odometry", static_cast<double>(done) / static_cast<double>(total)});
    });
    if (ctx.cancel.requested()) {
      out.status = model::RunStatus::Cancelled;
      out.message = "cancelled during LiDAR odometry";
      return out;
    }
    if (!load_error.empty()) return fail(out, load_error);
    // With the surroundings pair_ok says that the POSE is good, the first one's too; otherwise that the step to it is (lidar_odometry.hpp).
    const bool by_pose = s.odo.map == OdometryMap::Surroundings;
    const std::size_t judged_from = by_pose ? 0 : 1;
    std::size_t failed = 0;
    std::vector<double> pair_rms;
    for (std::size_t k = judged_from; k < poses.size(); ++k) {
      if (!poses[k].pair_ok) ++failed;
      else pair_rms.push_back(poses[k].rms_m);
    }
    const double failed_fraction = static_cast<double>(failed) / static_cast<double>(poses.size() - judged_from);
    std::sort(pair_rms.begin(), pair_rms.end());
    out.diagnostics["scans"] = poses.size();
    out.diagnostics["odometry"] = {{"map", by_pose ? "surroundings" : "last_scans"}, {"on_trial", by_pose}, {"failed_pairs", failed}, {"failed_fraction", failed_fraction},
                                   {"median_pair_rms_m", pair_rms.empty() ? 1e9 : pair_rms[pair_rms.size() / 2]},
                                   {"path_length_m", [&] {
                                      double l = 0;
                                      for (std::size_t k = 1; k < poses.size(); ++k) l += cv::norm(poses[k].p_wl - poses[k - 1].p_wl);
                                      return l;
                                    }()}};

    // ---- rotation, time shift, gyro bias from angular velocities (only registered pairs)
    ctx.progress({"align", "estimating time shift and rotation", -1});
    std::vector<ci::CameraRate> rates;
    for (std::size_t a = 0; a < poses.size();) {  // runs of registered pairs
      if (by_pose && !poses[a].pair_ok) {
        ++a;
        continue;
      }
      std::size_t b = a + 1;
      while (b < poses.size() && poses[b].pair_ok) ++b;
      if (b - a >= 2) {
        std::vector<double> ts;
        std::vector<cv::Matx33d> R_lw;
        for (std::size_t k = a; k < b; ++k) ts.push_back(poses[k].t), R_lw.push_back(poses[k].R_wl.t());
        const auto r = ci::camera_rates(ts, R_lw, 1e9);
        rates.insert(rates.end(), r.begin(), r.end());
      }
      a = b;
    }
    out.diagnostics["rate_pairs"] = rates.size();
    if (rates.size() < 50) return fail(out, "only " + std::to_string(rates.size()) + " registered scan pairs (need >= 50)");
    const ci::GyroSeries gyro(gyro_t, gyro_w);
    // |w| correlation for a start, then the full angular velocity (refine_shift).
    const auto align = [&](const std::vector<ci::CameraRate>& rs, ci::ShiftEstimate* coarse) {
      *coarse = ci::estimate_shift(rs, gyro, s.max_shift_s);
      if (!coarse->ok) return ci::RefinedShift{};
      const auto r0 = ci::estimate_rotation(rs, gyro, coarse->shift_s);
      return ci::refine_shift(rs, gyro, coarse->shift_s, r0);
    };
    ci::ShiftEstimate coarse, c1, c2;
    const auto aligned = align(rates, &coarse);
    if (!coarse.ok) return fail(out, "LiDAR and gyro do not overlap in time" + ci::loss_suffix(gc));
    if (!aligned.ok) return fail(out, "not enough overlapping LiDAR/gyro samples for the rotation" + ci::loss_suffix(gc));
    const ci::ShiftEstimate shift{true, aligned.shift_s, coarse.peak, coarse.curve};
    const auto& rot = aligned.rotation;
    out.diagnostics[ci::kImuSupportKey] = ci::imu_support(gc, rates, gyro, shift.shift_s);
    if (auto st = ci::enough_pairs(out.diagnostics[ci::kImuSupportKey], "registered scan pairs"); !st.ok()) {
      return fail(out, st.error().message + ci::loss_suffix(gc));
    }
    const double mid = 0.5 * (rates.front().t0 + rates.back().t1);
    std::vector<ci::CameraRate> h1, h2;
    for (const auto& r : rates) (r.t1 <= mid ? h1 : h2).push_back(r);
    const auto a1 = align(h1, &c1), a2 = align(h2, &c2);
    const ci::ShiftEstimate s1{a1.ok, a1.shift_s, c1.peak, {}}, s2{a2.ok, a2.shift_s, c2.peak, {}};
    const auto &r1 = a1.rotation, &r2 = a2.rotation;

    // ---- translation (lever arm), gravity and accelerometer bias
    ctx.progress({"translate", "estimating the lever arm from the accelerometer", -1});
    std::vector<ci::PoseSample> ps;
    for (const auto& p : poses) {
      if (!by_pose || p.pair_ok) ps.push_back({p.t, p.R_wl.t(), p.p_wl});
    }
    ci::LeverArmParams lp;
    lp.window_s = s.window_s;
    const auto lever = ci::estimate_lever_arm(ps, imu, rot.R_cam_imu, rot.gyro_bias, shift.shift_s, lp);
    if (!lever.ok) return fail(out, ci::lever_arm_failure(lever, s.window_s, "LiDAR poses") + ci::loss_suffix(gc));
    ci::LeverArmParams scaled = lp, first = lp, second = lp;
    scaled.estimate_scale = true;
    first.t_max = mid, second.t_min = mid;
    const auto with_scale = ci::estimate_lever_arm(ps, imu, rot.R_cam_imu, rot.gyro_bias, shift.shift_s, scaled);
    const auto l1 = ci::estimate_lever_arm(ps, imu, rot.R_cam_imu, rot.gyro_bias, shift.shift_s, first);
    const auto l2 = ci::estimate_lever_arm(ps, imu, rot.R_cam_imu, rot.gyro_bias, shift.shift_s, second);
    const cv::Vec3d acc_ex = angular_acceleration_excitation(gyro_t, gyro_w);

    // ---- result
    const cv::Matx33d R_li = rot.R_cam_imu;
    const cv::Vec3d t_li = lever.t_ci;
    const cv::Matx33d R_il = R_li.t();
    const cv::Vec3d t_il = -(R_il * t_li);
    const auto q = ci::quaternion_xyzw(R_li);
    out.result = {
        {"T_lidar_imu", {{"rotation", mat_json(R_li)}, {"translation", {t_li[0], t_li[1], t_li[2]}},
                         {"quaternion_xyzw", {q[0], q[1], q[2], q[3]}}}},
        {"T_imu_lidar", {{"rotation", mat_json(R_il)}, {"translation", {t_il[0], t_il[1], t_il[2]}}}},
        {"timeshift_lidar_imu_s", shift.shift_s},
        {"gyro_bias_rad_s", {rot.gyro_bias[0], rot.gyro_bias[1], rot.gyro_bias[2]}},
        {"accel_bias_m_s2", {lever.accel_bias[0], lever.accel_bias[1], lever.accel_bias[2]}},
        {"estimated", {"rotation", "translation", "timeshift", "gyro_bias", "accel_bias"}},
        {"weighting", "unweighted least squares; no IMU noise model used"},
        {"conventions", {{"T_lidar_imu", "p_lidar = T_lidar_imu * p_imu; T_imu_lidar is its inverse (LiDAR pose in the IMU frame)"},
                         {"timeshift_lidar_imu_s", "t_imu = t_lidar + timeshift_lidar_imu_s"},
                         {"lidar_time", "the LiDAR's clock: a scan's timestamp plus the time of each point; timeshift_lidar_imu_s does not depend on where in the sweep the odometry puts its poses"}}}};
    out.diagnostics["correlation_peak"] = shift.peak;
    out.diagnostics["timeshift_coarse_s"] = coarse.shift_s;  // |w| correlation, before refine_shift
    out.diagnostics["residual_rms_rad_s"] = rot.residual_rms;
    {
      std::vector<ScanPose> used;  // those the lever arm is calculated from
      for (const auto& p : poses) {
        if (!by_pose || p.pair_ok) used.push_back(p);
      }
      const auto c = against_gyro(used, gyro, rot.R_cam_imu.t(), rot.gyro_bias, shift.shift_s);
      out.diagnostics["against_gyro"] = {{"steps", c.steps}, {"steps_without_gyro", c.without_gyro}, {"turning_deg", c.turning_deg}, {"share", c.share},
                                         {"largest_step_deg", c.largest_step_deg}, {"largest_step_t_s", c.largest_step_t}, {"drift_deg", c.drift_deg},
                                         {"drift_window_s", kDriftWindow_s}};
    }
    out.diagnostics["pairs"] = rot.pairs;
    out.diagnostics["inliers"] = rot.inliers;
    out.diagnostics["excitation_rad_s"] = {rot.excitation[0], rot.excitation[1], rot.excitation[2]};
    out.diagnostics["angular_acceleration_excitation_rad_s2"] = {acc_ex[0], acc_ex[1], acc_ex[2]};
    out.diagnostics["accel"] = {{"residual_rms_m_s", lever.residual_rms}, {"triples", lever.triples}, {"inliers", lever.inliers},
                                {"triples_with_gap", lever.gap_triples},
                                {"gravity_norm_m_s2", cv::norm(lever.gravity_t)}, {"translation_std_m", max_std(lever.cov_t)}};
    if (with_scale.ok) out.diagnostics["accel"]["trajectory_scale"] = with_scale.scale;
    out.diagnostics["segments"] = {
        {"timeshift_s", {s1.shift_s, s2.shift_s}},
        {"timeshift_diff_ms", ci::shift_diff_ms(s1, s2)},
        {"rotation_diff_deg", (r1.ok && r2.ok) ? ci::rotation_angle_deg(r1.R_cam_imu, r2.R_cam_imu) : 180.0},
        {"translation_diff_m", (l1.ok && l2.ok) ? cv::norm(l1.t_ci - l2.t_ci) : 1e9}};
    out.diagnostics["max_shift_s"] = s.max_shift_s;
    out.selection = {{"lidar_dataset", lidar_ds->record.id}, {"lidar_stream", lidar_stream}, {"imu_dataset", imu_ds->record.id},
                     {"imu_stream", imu_stream}, {"scans", poses.size()},
                     {"segments", "first half vs second half of the LiDAR time span"}};

    const fs::path adir = ctx.run_dir / "artifacts";
    std::ostringstream traj;
    traj.precision(9);
    traj << "t_s,x,y,z,qx,qy,qz,qw,pair_ok,pair_rms_m,matched\n";
    for (const auto& p : poses) {
      const auto pq = ci::quaternion_xyzw(p.R_wl);
      traj << p.t << "," << p.p_wl[0] << "," << p.p_wl[1] << "," << p.p_wl[2] << "," << pq[0] << "," << pq[1] << "," << pq[2]
           << "," << pq[3] << "," << (p.pair_ok ? 1 : 0) << "," << p.rms_m << "," << p.matched << "\n";
    }
    if (auto st = write_file_atomic(adir / "lidar_trajectory.csv", traj.str()); !st.ok()) return fail(out, st.error().to_string());
    out.artifacts.push_back({"artifacts/lidar_trajectory.csv", "", 0, "LiDAR odometry poses (world = first scan)"});
    std::ostringstream csv;
    csv << "timeshift_s,correlation\n";
    for (const auto& [sh, c] : shift.curve) csv << sh << "," << c << "\n";
    if (auto st = write_file_atomic(adir / "timeshift_correlation.csv", csv.str()); !st.ok()) return fail(out, st.error().to_string());
    out.artifacts.push_back({"artifacts/timeshift_correlation.csv", "", 0, "|w| correlation vs time shift"});
    out.status = model::RunStatus::Succeeded;
    char msg[200];
    std::snprintf(msg, sizeof(msg), "T_lidar_imu from %zu scans (%zu %s failed), time shift %.2f ms, lever arm %.1f mm",
                  poses.size(), failed, by_pose ? "scans" : "pairs", shift.shift_s * 1e3, cv::norm(t_li) * 1e3);
    out.message = msg;
    if (by_pose) out.message += "; scans matched with their surroundings, a way on trial";
    out.message += ci::loss_suffix(gc);
    return out;
  }

 private:
  static RunOutput& fail(RunOutput& o, std::string m) {
    o.status = model::RunStatus::Failed;
    o.message = std::move(m);
    return o;
  }
  AlgorithmInfo info_;
};

class LidarImuValidator final : public Validator {
 public:
  LidarImuValidator() : info_(make_info()) {}
  std::string id() const override { return kValidatorId; }
  std::string version() const override { return kValidatorVersion; }
  bool compatible_with(const std::string& algorithm_id, const std::string& version, std::string* reason) const override {
    if (algorithm_id == kAlgorithmId && version.rfind("1.", 0) == 0) return true;
    if (reason) *reason = "validator handles " + std::string(kAlgorithmId) + " 1.x only";
    return false;
  }
  ValidationOutput validate(const ValidationContext& ctx) override {
    ValidationOutput out;
    const Json& thr = ctx.task.acceptance.thresholds;
    const auto& opt = ctx.task.acceptance.enabled_optional_checks;
    auto enabled = [&](const CheckSpec& c) {
      if (c.check_class != CheckClass::Optional) return true;
      if (opt.empty()) return c.enabled_by_default;
      return std::find(opt.begin(), opt.end(), c.id) != opt.end();
    };
    auto spec = [&](const char* id) { return *find_check(info_, id); };
    std::string reason;
    if (!compatible_with(ctx.run.algorithm_id, ctx.run.algorithm_version, &reason)) {
      out.compatibility = reason;
      for (const auto& c : info_.checks) out.checks.push_back(skipped_check(c, "incompatible run: " + reason, enabled(c)));
      return out;
    }
    if (ctx.run.status != model::RunStatus::Succeeded) {
      for (const auto& c : info_.checks) out.checks.push_back(skipped_check(c, "run did not succeed", enabled(c)));
      return out;
    }
    const Json& d = ctx.run.diagnostics;
    const Json& a = d["accel"];
    auto push = [&](const char* id, double v) {
      const auto c = spec(id);
      out.checks.push_back(numeric_check(c, thr, v, enabled(c)));
    };
    push("rotational_excitation", d["excitation_rad_s"][0].get<double>());
    push("angular_acceleration_excitation", d["angular_acceleration_excitation_rad_s2"][0].get<double>());
    push("correlation_peak", d.value("correlation_peak", 0.0));
    push("residual_rms", d.value("residual_rms_rad_s", 1e9));
    push("odometry_failed_pairs", d["odometry"].value("failed_fraction", 1.0));
    push_against_gyro(ctx.run, thr, enabled, out.checks);
    push("gravity_magnitude", std::abs(a.value("gravity_norm_m_s2", 0.0) - kGravity));
    if (a.contains("trajectory_scale") && a["trajectory_scale"].is_number()) {
      push("trajectory_scale", std::abs(a["trajectory_scale"].get<double>() - 1.0));
    } else {
      const auto c = spec("trajectory_scale");
      out.checks.push_back(skipped_check(c, "trajectory-scale fit failed", enabled(c)));
    }
    push("segment_rotation_diff", d["segments"].value("rotation_diff_deg", 180.0));
    push("segment_timeshift_diff", d["segments"].value("timeshift_diff_ms", 1e9));
    push("segment_translation_diff", d["segments"].value("translation_diff_m", 1e9));
    push("accel_residual_rms", a.value("residual_rms_m_s", 1e9));
    push("translation_std", a.value("translation_std_m", 1e9));
    push("timeshift_margin", std::abs(ctx.run.result.value("timeshift_lidar_imu_s", 0.0)) / d.value("max_shift_s", 0.1));
    ci::push_imu_support(info_, ctx.run, thr, enabled, out.checks);
    ci::push_lever_arm_support(info_, ctx.run, thr, enabled, out.checks);
    out.data = {{"evaluated", "recorded statistics of the run (same recording; halves are not independent recordings)"}};
    out.metrics = {{"timeshift_ms", ctx.run.result.value("timeshift_lidar_imu_s", 0.0) * 1e3}};
    return out;
  }

 private:
  static std::string text(const char* format, double a, double b) {
    char s[200];
    std::snprintf(s, sizeof(s), format, a, b);
    return s;
  }
  void push_against_gyro(const model::Run& run, const Json& thr, const std::function<bool(const CheckSpec&)>& enabled, std::vector<model::CheckResult>& out) const {
    const Json c = run.diagnostics.value("against_gyro", Json::object());  // since 1.4.1
    // `says`: what disagrees, for a check that failed.
    const auto one = [&](const char* id, const char* key, const auto& value, const std::string& not_known, const auto& says) {
      const CheckSpec spec = *find_check(info_, id);
      if (!c.contains(key)) {
        out.push_back(skipped_check(spec, "the run predates this check (" + run.algorithm_id + " " + run.algorithm_version +
                                              "): whether the LiDAR's path turned as the gyro did is not known; run the task again", enabled(spec)));
      } else if (!not_known.empty()) {
        out.push_back(skipped_check(spec, not_known, enabled(spec)));
      } else {
        const double v = c[key].template get<double>();
        auto r = numeric_check(spec, thr, value(v), enabled(spec));
        if (r.status == model::CheckStatus::Failed) r.reason = says(v) + ": one of the two is wrong";
        out.push_back(r);
      }
    };
    const auto as_is = [](double v) { return v; };
    const std::string none = c.value("steps", std::size_t{0}) > 0 ? "" : "the gyro covers no step of the LiDAR's path";
    one("gyro_turning_share", "share", [](double v) { return std::abs(v - 1.0); },
        !none.empty() ? none : c.value("turning_deg", 0.0) < kShareNeeds_deg ? "the rig hardly turned, so a share of the turning says nothing" : "",
        [](double v) { return text("the LiDAR's turning and the gyro's differ by %.1f %% (the LiDAR's path shows %.3f of it)", std::abs(v - 1) * 100, v); });
    one("gyro_largest_step", "largest_step_deg", as_is, none, [&](double v) {
      return text("at %.1f s the LiDAR's turn from one scan to the next and the gyro's differ by %.1f deg", c.value("largest_step_t_s", 0.0), v);
    });
    one("gyro_drift", "drift_deg", as_is, none, [&](double v) {
      return text("over %.0f s the LiDAR's turn and the gyro's come apart by %.1f deg more than a gyro's scale explains", c.value("drift_window_s", kDriftWindow_s), v);
    });
  }
  AlgorithmInfo info_;
};

}  // namespace

void register_builtin(Registry& reg) {
  reg.add(std::make_shared<LidarImuAlgorithm>());
  reg.add(std::make_shared<LidarImuValidator>());
}

}  // namespace mscal::algorithms::lidar_imu
