// camera_imu_rotation: camera-IMU rotation and time offset (initialisation; translation is not
// estimated). Consumes the Active camera intrinsics of the task's camera.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "camera_imu.hpp"
#include "camera_intrinsics/camera_intrinsics.hpp"
#include "mscal/core/fs.hpp"
#include "observations.hpp"
#include "rotation_offset.hpp"

namespace mscal::algorithms::camera_imu {
namespace {

using model::CheckClass;
namespace ci = camera_intrinsics;

void draw_alignment(const fs::path& p, const std::vector<CameraRate>& cam, const GyroSeries& gyro,
                    const RotationEstimate& r, double shift) {
  constexpr int W = 1000, H = 360, L = 60, Rm = 20, T = 30, B = 40;
  cv::Mat img(H, W, CV_8UC3, cv::Scalar(255, 255, 255));
  double tmin = 1e300, tmax = -1e300, vmax = 0.1;
  for (const auto& c : cam) {
    tmin = std::min(tmin, c.t0);
    tmax = std::max(tmax, c.t1);
    vmax = std::max(vmax, cv::norm(c.w));
  }
  auto px = [&](double t, double v) {
    return cv::Point(L + static_cast<int>((t - tmin) / (tmax - tmin) * (W - L - Rm)),
                     H - B - static_cast<int>(std::min(v, vmax) / vmax * (H - T - B)));
  };
  cv::Point pc(-1, -1), pg(-1, -1);
  for (const auto& c : cam) {
    const double tm = 0.5 * (c.t0 + c.t1);
    const cv::Point a = px(tm, cv::norm(c.w));
    if (pc.x >= 0 && a.x - pc.x < 20) cv::line(img, pc, a, {40, 40, 220}, 1, cv::LINE_AA);
    pc = a;
    if (gyro.covers(c.t0 + shift, c.t1 + shift)) {
      const cv::Point b = px(tm, cv::norm(r.R_cam_imu * (gyro.mean(c.t0 + shift, c.t1 + shift) - r.gyro_bias)));
      if (pg.x >= 0 && b.x - pg.x < 20) cv::line(img, pg, b, {200, 120, 20}, 1, cv::LINE_AA);
      pg = b;
    }
  }
  cv::rectangle(img, {L, T}, {W - Rm, H - B}, {150, 150, 150});
  char label[220];
  std::snprintf(label, sizeof(label),
                "|angular velocity| [rad/s] over camera time [s]; red: camera (PnP), blue: gyro rotated, bias-corrected, "
                "shifted %.2f ms", shift * 1e3);
  cv::putText(img, label, {L, 20}, cv::FONT_HERSHEY_SIMPLEX, 0.42, {0, 0, 0}, 1, cv::LINE_AA);
  cv::imwrite(p.string(), img);
}

class RotationAlgorithm final : public Algorithm {
 public:
  RotationAlgorithm() : info_(make_info()) {}
  const AlgorithmInfo& info() const override { return info_; }
  Status check_settings(const Json& j) const override {
    auto s = parse_settings(j, kAlgorithmId);
    if (!s.ok()) return s.error();
    return ok_status();
  }

  RunOutput run(const RunContext& ctx) override {
    RunOutput out;
    auto sr = parse_settings(ctx.run.settings, kAlgorithmId);
    if (!sr.ok()) return fail(out, sr.error().to_string());
    const Settings s = sr.value();
    auto obs_r = observe(ctx, s, false, out.diagnostics);
    if (!obs_r.ok()) {
      if (obs_r.error().code == "run.cancelled") return cancelled(out, obs_r.error().message);
      return fail(out, obs_r.error().message);
    }
    const Observations& obs = obs_r.value();
    const GyroSeries gyro(obs.gyro_t, obs.gyro_w);
    std::vector<double> tc;
    std::vector<cv::Matx33d> Rct;
    for (const auto& p : obs.poses) tc.push_back(p.t), Rct.push_back(p.R_ct);
    const auto rates = camera_rates(tc, Rct, s.max_gap_factor * obs.frame_dt);
    out.diagnostics["camera_rate_pairs"] = rates.size();
    if (rates.size() < 50) {
      return fail(out, "only " + std::to_string(rates.size()) + " consecutive posed frame pairs (need >= 50)" + area_note(out.diagnostics) + no_pose_suffix(obs));
    }

    // Time shift and rotation, then the same on each half (consistency evidence).
    ctx.progress({"align", "estimating time shift and rotation", -1});
    const auto shift = estimate_shift(rates, gyro, s.max_shift_s);
    if (!shift.ok) return fail(out, "camera and gyro do not overlap in time" + loss_suffix(obs.imu_columns) + no_pose_suffix(obs));
    out.diagnostics[kImuSupportKey] = imu_support(obs.imu_columns, rates, gyro, shift.shift_s);
    if (auto st = enough_pairs(out.diagnostics[kImuSupportKey], "consecutive posed frame pairs"); !st.ok()) {
      return fail(out, st.error().message + loss_suffix(obs.imu_columns) + area_note(out.diagnostics) + no_pose_suffix(obs));
    }
    const auto rot = estimate_rotation(rates, gyro, shift.shift_s);
    if (!rot.ok) return fail(out, "not enough overlapping camera/gyro samples for the rotation" + loss_suffix(obs.imu_columns) + area_note(out.diagnostics) + no_pose_suffix(obs));
    const double mid = 0.5 * (rates.front().t0 + rates.back().t1);
    std::vector<CameraRate> h1, h2;
    for (const auto& r : rates) (r.t1 <= mid ? h1 : h2).push_back(r);
    const auto s1 = estimate_shift(h1, gyro, s.max_shift_s), s2 = estimate_shift(h2, gyro, s.max_shift_s);
    const auto r1 = estimate_rotation(h1, gyro, s1.shift_s), r2 = estimate_rotation(h2, gyro, s2.shift_s);

    // ---- result (Kalibr conventions)
    const auto q = quaternion_xyzw(rot.R_cam_imu);
    out.result = {
        {"T_cam_imu", {{"rotation", mat_json(rot.R_cam_imu)}, {"quaternion_xyzw", {q[0], q[1], q[2], q[3]}}, {"translation", nullptr}}},
        {"timeshift_cam_imu_s", shift.shift_s},
        {"gyro_bias_rad_s", {rot.gyro_bias[0], rot.gyro_bias[1], rot.gyro_bias[2]}},
        {"estimated", {"rotation", "timeshift", "gyro_bias"}},
        {"not_estimated", {"translation"}},
        {"conventions", {{"T_cam_imu", "p_cam = T_cam_imu * p_imu (Kalibr camchain T_cam_imu, 'imu0 to cam0')"},
                         {"timeshift_cam_imu_s", "t_imu = t_cam + timeshift_cam_imu_s (Kalibr)"}}}};
    out.diagnostics["correlation_peak"] = shift.peak;
    out.diagnostics["residual_rms_rad_s"] = rot.residual_rms;
    out.diagnostics["pairs"] = rot.pairs;
    out.diagnostics["inliers"] = rot.inliers;
    out.diagnostics["excitation_rad_s"] = {rot.excitation[0], rot.excitation[1], rot.excitation[2]};
    out.diagnostics["segments"] = {
        {"timeshift_s", {s1.shift_s, s2.shift_s}},
        {"timeshift_diff_ms", shift_diff_ms(s1, s2)},
        {"rotation_diff_deg", (r1.ok && r2.ok) ? rotation_angle_deg(r1.R_cam_imu, r2.R_cam_imu) : 180.0}};
    out.diagnostics["max_shift_s"] = s.max_shift_s;
    out.selection = {{"camera_dataset", obs.cam_dataset}, {"camera_stream", obs.cam_stream}, {"imu_dataset", obs.imu_dataset},
                     {"imu_stream", obs.imu_stream}, {"resolved_target", targets::to_json(obs.target)},
                     {"segments", "first half vs second half of the camera time span"}};

    // ---- artifacts
    const fs::path adir = ctx.run_dir / "artifacts";
    std::ostringstream csv;
    csv << "timeshift_s,correlation\n";
    for (const auto& [sh, c] : shift.curve) csv << sh << "," << c << "\n";
    if (auto st = write_file_atomic(adir / "timeshift_correlation.csv", csv.str()); !st.ok()) return fail(out, st.error().to_string());
    out.artifacts.push_back({"artifacts/timeshift_correlation.csv", "", 0, "|w| correlation vs time shift"});
    draw_alignment(adir / "angular_velocity_alignment.png", rates, gyro, rot, shift.shift_s);
    out.artifacts.push_back({"artifacts/angular_velocity_alignment.png", "", 0, "camera vs aligned gyro angular velocity"});
    out.status = model::RunStatus::Succeeded;
    char msg[160];
    std::snprintf(msg, sizeof(msg), "rotation and time shift (%.2f ms) from %zu frame pairs; translation not estimated",
                  shift.shift_s * 1e3, rot.pairs);
    out.message = msg;
    out.message += times_suffix(out.diagnostics) + loss_suffix(obs.imu_columns) + no_pose_suffix(obs);
    return out;
  }

 private:
  static RunOutput& fail(RunOutput& o, std::string m) {
    o.status = model::RunStatus::Failed;
    o.message = std::move(m);
    return o;
  }
  static RunOutput& cancelled(RunOutput& o, std::string m) {
    o.status = model::RunStatus::Cancelled;
    o.message = std::move(m);
    return o;
  }
  AlgorithmInfo info_;
};

class RotationValidator final : public Validator {
 public:
  RotationValidator() : info_(make_info()) {}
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
    auto push = [&](const char* id, double v) {
      const auto c = spec(id);
      out.checks.push_back(numeric_check(c, thr, v, enabled(c)));
    };
    push("rotational_excitation", d["excitation_rad_s"][0].get<double>());
    push("correlation_peak", d.value("correlation_peak", 0.0));
    push("residual_rms", d.value("residual_rms_rad_s", 1e9));
    push("segment_rotation_diff", d["segments"].value("rotation_diff_deg", 180.0));
    push("segment_timeshift_diff", d["segments"].value("timeshift_diff_ms", 1e9));
    push("inlier_fraction", static_cast<double>(d.value("inliers", 0)) / std::max(1.0, d.value("pairs", 1.0)));
    push("timeshift_margin", std::abs(ctx.run.result.value("timeshift_cam_imu_s", 0.0)) / d.value("max_shift_s", 0.1));
    push_imu_support(info_, ctx.run, thr, enabled, out.checks);
    push_area_checks(info_, ctx.run, thr, enabled, out.checks);
    out.data = {{"evaluated", "recorded statistics of the run"}};
    if (d.contains(kAreaKey)) out.data[kAreaKey] = d[kAreaKey];
    out.metrics = {{"timeshift_ms", ctx.run.result.value("timeshift_cam_imu_s", 0.0) * 1e3}};
    return out;
  }

 private:
  AlgorithmInfo info_;
};

}  // namespace

AlgorithmInfo make_info() {
  AlgorithmInfo info;
  info.id = kAlgorithmId;
  info.version = kAlgorithmVersion;
  info.kind = "camera_imu_rotation";
  info.title = "Camera–IMU rotation and time offset (initialisation)";
  info.description =
      "Rotation T_cam_imu and timeshift_cam_imu from camera (target PnP with the Active intrinsics) and gyro angular "
      "velocities, with gyro bias. Translation is not estimated; this is not a full camera-IMU extrinsic calibration.";
  info.sensors = {{model::SensorRole::Camera, "camera"}, {model::SensorRole::Imu, "imu"}};
  info.inputs = {{"intrinsics", "camera_intrinsics", 0, true, "Active intrinsics of the camera"}};
  info.covered_by_kind = "camera_imu";  // the full extrinsic estimates this rotation and time shift too
  info.recording = "The target static and in view; the rig rotated about every axis (camera and IMU recorded together).";
  info.settings = {
      {"target", "object", Json(), {}, false, "Calibration target (checkerboard or aprilgrid)"},
      {"max_shift_s", "number", 0.1, {}, false, "Time-shift search window +/- [s]"},
      {"max_detect_frames", "int", 0, {}, true, "Frames searched for the target (0 = all; consecutive frames are needed)"},
      {"max_view_rms_px", "number", 3.0, {}, true, "Discard poses whose reprojection RMS exceeds this"},
      {"max_gap_factor", "number", 1.6, {}, true, "Skip frame pairs further apart than factor x frame interval"},
      {"threads", "int", 0, {}, true, "Detection threads (0 = automatic)"},
      stream_times_setting_spec(),
      area_setting_spec(),
  };
  info.validator_id = kValidatorId;
  info.checks = {
      {"rotational_excitation", "Smallest rotation-rate excitation (all axes rotated)", CheckClass::Mandatory, 0.2, ">=", "rad/s", true, true},
      {"correlation_peak", "|w| correlation at the estimated time shift", CheckClass::Mandatory, 0.9, ">=", "", true, true},
      {"residual_rms", "Angular-velocity residual after alignment", CheckClass::Required, 0.05, "<=", "rad/s", true, true},
      {"segment_rotation_diff", "Rotation difference between halves", CheckClass::Required, 1.0, "<=", "deg", true, true},
      {"segment_timeshift_diff", "Time-shift difference between halves", CheckClass::Required, 5.0, "<=", "ms", true, true},
      {"inlier_fraction", "Frame pairs kept after outlier rejection", CheckClass::Optional, 0.8, ">=", "fraction", true, true},
      {"timeshift_margin", "|time shift| / search window", CheckClass::Advisory, 0.8, "<=", "ratio", true, true},
  };
  info.checks.push_back(imu_support_spec());
  for (auto& c : area_check_specs()) info.checks.push_back(std::move(c));
  return info;
}

void register_builtin(Registry& reg) {
  reg.add(std::make_shared<RotationAlgorithm>());
  reg.add(std::make_shared<RotationValidator>());
  register_full(reg);
  register_gyro_attitude(reg);
}

}  // namespace mscal::algorithms::camera_imu
