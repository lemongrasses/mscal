// camera_imu: full camera-IMU extrinsic (rotation, translation) and time offset. Rotation, time
// shift and gyro bias from angular velocities (as camera_imu_rotation); translation (lever arm),
// gravity and accelerometer bias from IMU pre-integration between poses (linear least squares). Unweighted: no
// IMU noise model is used (none is taken from defaults). Consumes the Active camera intrinsics.

#include <algorithm>
#include <cmath>
#include <sstream>

#include "camera_imu.hpp"
#include "mscal/core/fs.hpp"
#include "observations.hpp"
#include "vi_refine.hpp"

namespace mscal::algorithms::camera_imu {
namespace {

using model::CheckClass;

constexpr const char* kFullAlgorithmId = "camera_imu.accel_lever_arm";
constexpr const char* kFullAlgorithmVersion = "1.6.0";  // 1.6: AprilGrid corners without the half pixel (KI-18); 1.5: how an AprilGrid is printed is decided by how well its corners fit a flat board (KI-17); 1.4: each stream timed by its own clock where that runs; 1.3.1: a half without a time shift does not count as agreeing; 1.3: the motion across an IMU gap is left out instead of interpolated
constexpr const char* kFullValidatorId = "camera_imu.checks";
constexpr const char* kFullValidatorVersion = "1.5.0";  // 1.5: lever_arm_support (Advisory); 1.4: imu_support
constexpr double kGravity = 9.81;

double max_std(const cv::Matx33d& cov) {
  cv::Mat w;
  cv::eigen(cv::Mat(cov), w);
  return std::sqrt(std::max(w.at<double>(0), 0.0));
}

AlgorithmInfo make_full_info() {
  AlgorithmInfo info;
  info.id = kFullAlgorithmId;
  info.version = kFullAlgorithmVersion;
  info.kind = "camera_imu";
  info.default_for_kind = true;
  info.title = "Camera–IMU extrinsic and time offset";
  info.description =
      "T_cam_imu (rotation and translation), timeshift_cam_imu, gyro and accelerometer bias. Rotation and time shift "
      "from angular velocities; the lever arm, gravity and accelerometer bias from IMU pre-integration between target "
      "poses (PnP with the Active intrinsics) by unweighted linear least squares.";
  info.sensors = {{model::SensorRole::Camera, "camera"}, {model::SensorRole::Imu, "imu"}};
  info.inputs = {{"intrinsics", "camera_intrinsics", 0, true, "Active intrinsics of the camera"}};
  info.recording =
      "The target static and in view; the rig rotated about every axis and moved along every axis for about 60 s "
      "(camera and IMU recorded together); good light and short exposure against motion blur.";
  info.settings = {
      {"target", "object", Json(), {}, false, "Calibration target (checkerboard or aprilgrid)"},
      {"max_shift_s", "number", 0.1, {}, false, "Time-shift search window +/- [s]"},
      {"window_s", "number", 0.5, {}, true, "Pose spacing for IMU pre-integration in the lever-arm fit [s]"},
      {"max_detect_frames", "int", 0, {}, true, "Frames searched for the target (0 = all; consecutive frames are needed)"},
      {"max_view_rms_px", "number", 3.0, {}, true, "Discard poses whose reprojection RMS exceeds this"},
      {"max_gap_factor", "number", 1.6, {}, true, "Split the trajectory where frames are further apart than factor x frame interval"},
      {"threads", "int", 0, {}, true, "Detection threads (0 = automatic)"},
      {"refine", "enum", "none", {"none", "ceres"}, true,
       "none: the linear solution; ceres: nonlinear batch refinement from it (target-corner reprojection and IMU "
       "pre-integration, Ceres), the halves refined as well"},
      stream_times_setting_spec(),
      area_setting_spec(),
  };
  info.validator_id = kFullValidatorId;
  info.checks = {
      {"rotational_excitation", "Smallest rotation-rate excitation (all axes rotated)", CheckClass::Mandatory, 0.2, ">=", "rad/s", true, true},
      {"correlation_peak", "|w| correlation at the estimated time shift", CheckClass::Mandatory, 0.9, ">=", "", true, true},
      {"residual_rms", "Angular-velocity residual after alignment", CheckClass::Required, 0.05, "<=", "rad/s", true, true},
      // Parameter uncertainty is reference only (requirements 4.12.13): advisory, never Passed/Failed.
      // Observability is enforced by rotational_excitation (mandatory).
      {"translation_std", "Translation standard deviation (unweighted fit; from the residual)", CheckClass::Advisory, 0.005, "<=", "m", true, true},
      {"gravity_magnitude", "| |g| - 9.81 | of the estimated gravity", CheckClass::Required, 0.1, "<=", "m/s^2", true, true},
      {"trajectory_scale", "|1 - s| for the camera trajectory vs the accelerometer (target size, focal length)", CheckClass::Required, 0.03, "<=", "", true, true},
      {"segment_rotation_diff", "Rotation difference between halves", CheckClass::Required, 1.0, "<=", "deg", true, true},
      {"segment_timeshift_diff", "Time-shift difference between halves", CheckClass::Required, 5.0, "<=", "ms", true, true},
      {"segment_translation_diff", "Translation difference between halves", CheckClass::Required, 0.02, "<=", "m", true, true},
      {"accel_residual_rms", "Velocity-difference residual per axis (pre-integrated accelerometer vs camera)", CheckClass::Optional, 0.1, "<=", "m/s", true, true},
      {"timeshift_margin", "|time shift| / search window", CheckClass::Advisory, 0.8, "<=", "ratio", true, true},
      // Only for refined runs (refine = ceres): the refined fit's own corner residual.
      {"refined_reprojection_rms", "Corner reprojection RMS of the refined fit (refine = ceres)", CheckClass::Required, 1.0, "<=", "px", true, true},
  };
  info.checks.push_back(imu_support_spec());
  info.checks.push_back(lever_arm_support_spec());
  for (auto& c : area_check_specs()) info.checks.push_back(std::move(c));
  return info;
}

class FullAlgorithm final : public Algorithm {
 public:
  FullAlgorithm() : info_(make_full_info()) {}
  const AlgorithmInfo& info() const override { return info_; }
  Status check_settings(const Json& j) const override {
    auto s = parse_settings(j, kFullAlgorithmId);
    if (!s.ok()) return s.error();
    if (s.value().refine_ceres && !vi_refine_available()) {
      return make_error("settings.invalid", "refine = ceres needs a build with Ceres (MSCAL_WITH_CERES)");
    }
    return ok_status();
  }

  RunOutput run(const RunContext& ctx) override {
    RunOutput out;
    auto sr = parse_settings(ctx.run.settings, kFullAlgorithmId);
    if (!sr.ok()) return fail(out, sr.error().to_string());
    const Settings s = sr.value();
    auto obs_r = observe(ctx, s, true, out.diagnostics);
    if (!obs_r.ok()) {
      out.status = obs_r.error().code == "run.cancelled" ? model::RunStatus::Cancelled : model::RunStatus::Failed;
      out.message = obs_r.error().message;
      return out;
    }
    const Observations& obs = obs_r.value();

    // ---- rotation, time shift, gyro bias (angular velocities)
    const GyroSeries gyro(obs.gyro_t, obs.gyro_w);
    std::vector<double> tc;
    std::vector<cv::Matx33d> Rct;
    for (const auto& p : obs.poses) tc.push_back(p.t), Rct.push_back(p.R_ct);
    const double max_gap = s.max_gap_factor * obs.frame_dt;
    const auto rates = camera_rates(tc, Rct, max_gap);
    out.diagnostics["camera_rate_pairs"] = rates.size();
    if (rates.size() < 50) {
      return fail(out, "only " + std::to_string(rates.size()) + " consecutive posed frame pairs (need >= 50)" + area_note(out.diagnostics));
    }
    ctx.progress({"align", "estimating time shift and rotation", -1});
    const auto shift = estimate_shift(rates, gyro, s.max_shift_s);
    if (!shift.ok) return fail(out, "camera and gyro do not overlap in time" + loss_suffix(obs.imu_columns));
    out.diagnostics[kImuSupportKey] = imu_support(obs.imu_columns, rates, gyro, shift.shift_s);
    if (auto st = enough_pairs(out.diagnostics[kImuSupportKey], "consecutive posed frame pairs"); !st.ok()) {
      return fail(out, st.error().message + loss_suffix(obs.imu_columns) + area_note(out.diagnostics));
    }
    const auto rot = estimate_rotation(rates, gyro, shift.shift_s);
    if (!rot.ok) return fail(out, "not enough overlapping camera/gyro samples for the rotation" + loss_suffix(obs.imu_columns) + area_note(out.diagnostics));
    const double mid = 0.5 * (rates.front().t0 + rates.back().t1);
    std::vector<CameraRate> h1, h2;
    for (const auto& r : rates) (r.t1 <= mid ? h1 : h2).push_back(r);
    const auto s1 = estimate_shift(h1, gyro, s.max_shift_s), s2 = estimate_shift(h2, gyro, s.max_shift_s);
    const auto r1 = estimate_rotation(h1, gyro, s1.shift_s), r2 = estimate_rotation(h2, gyro, s2.shift_s);

    // ---- translation (lever arm) from the accelerometer
    ctx.progress({"translate", "estimating the lever arm from the accelerometer", -1});
    LeverArmParams lp;
    lp.window_s = s.window_s;
    const auto lever = estimate_lever_arm(obs.poses, obs.imu, rot.R_cam_imu, rot.gyro_bias, shift.shift_s, lp);
    if (!lever.ok) return fail(out, lever_arm_failure(lever, s.window_s, "camera poses") + loss_suffix(obs.imu_columns) +
                                    area_note(out.diagnostics));
    LeverArmParams scaled = lp;
    scaled.estimate_scale = true;
    const auto with_scale = estimate_lever_arm(obs.poses, obs.imu, rot.R_cam_imu, rot.gyro_bias, shift.shift_s, scaled);
    LeverArmParams first = lp, second = lp;
    first.t_max = mid, second.t_min = mid;
    const auto l1 = estimate_lever_arm(obs.poses, obs.imu, rot.R_cam_imu, rot.gyro_bias, shift.shift_s, first);
    const auto l2 = estimate_lever_arm(obs.poses, obs.imu, rot.R_cam_imu, rot.gyro_bias, shift.shift_s, second);

    // ---- optional nonlinear refinement (refine = ceres), from the linear solution; halves too
    cv::Matx33d R_out = rot.R_cam_imu;
    cv::Vec3d t_out = lever.t_ci, bg_out = rot.gyro_bias, ba_out = lever.accel_bias, g_out = lever.gravity_t;
    double shift_out = shift.shift_s;
    if (s.refine_ceres) {
      ctx.progress({"refine", "nonlinear refinement (Ceres)", -1});
      ViRefineInput vin;
      vin.cam = obs.cam, vin.poses = obs.poses, vin.views = obs.views, vin.imu = obs.imu;
      vin.R_ci = rot.R_cam_imu, vin.t_ci = lever.t_ci, vin.shift_s = shift.shift_s;
      vin.gyro_bias = rot.gyro_bias, vin.accel_bias = lever.accel_bias, vin.gravity_t = lever.gravity_t;
      ViRefineOptions vopt;
      vopt.max_gap_s = std::max(0.2, 4.0 * obs.frame_dt);
      vopt.threads = s.threads;
      const auto ref = refine_camera_imu(vin, vopt);
      if (!ref.ok) return fail(out, "nonlinear refinement failed: " + ref.message);
      ViRefineInput a = vin, b = vin;
      a.t_max = mid, b.t_min = mid;
      const auto ra = refine_camera_imu(a, vopt), rb = refine_camera_imu(b, vopt);
      R_out = ref.R_ci, t_out = ref.t_ci, shift_out = ref.shift_s, bg_out = ref.gyro_bias, ba_out = ref.accel_bias,
      g_out = ref.gravity_t;
      out.diagnostics["refined"] = {
          {"reprojection_rms_px", ref.reprojection_rms_px}, {"sigma_px", ref.sigma_px},
          {"gyro_noise_factor", ref.gyro_factor}, {"accel_noise_factor", ref.accel_factor},
          {"imu_whitened_rms", ref.imu_whitened_rms}, {"frames", ref.frames}, {"corners", ref.corners},
          {"imu_links", ref.imu_links}, {"solver_iterations", ref.solver_iterations}, {"seconds", ref.seconds},
          {"threads", ref.threads}, {"shift_steps_ms", ref.shift_steps_ms}, {"gravity_norm_m_s2", cv::norm(ref.gravity_t)},
          {"segments",
           {{"timeshift_s", {ra.shift_s, rb.shift_s}},
            {"timeshift_diff_ms", (ra.ok && rb.ok) ? std::abs(ra.shift_s - rb.shift_s) * 1e3 : 1e9},
            {"rotation_diff_deg", (ra.ok && rb.ok) ? rotation_angle_deg(ra.R_ci, rb.R_ci) : 180.0},
            {"translation_diff_m", (ra.ok && rb.ok) ? cv::norm(ra.t_ci - rb.t_ci) : 1e9}}},
          {"change_from_linear", {{"rotation_deg", rotation_angle_deg(ref.R_ci, rot.R_cam_imu)},
                                  {"translation_m", cv::norm(ref.t_ci - lever.t_ci)},
                                  {"timeshift_ms", (ref.shift_s - shift.shift_s) * 1e3}}}};
      const auto ql = quaternion_xyzw(rot.R_cam_imu);
      out.diagnostics["linear"] = {{"T_cam_imu", {{"rotation", mat_json(rot.R_cam_imu)},
                                                  {"translation", {lever.t_ci[0], lever.t_ci[1], lever.t_ci[2]}},
                                                  {"quaternion_xyzw", {ql[0], ql[1], ql[2], ql[3]}}}},
                                   {"timeshift_cam_imu_s", shift.shift_s}};
    }

    // ---- result (Kalibr conventions)
    const auto q = quaternion_xyzw(R_out);
    out.result = {
        {"T_cam_imu", {{"rotation", mat_json(R_out)},
                       {"translation", {t_out[0], t_out[1], t_out[2]}},
                       {"quaternion_xyzw", {q[0], q[1], q[2], q[3]}}}},
        {"timeshift_cam_imu_s", shift_out},
        {"gyro_bias_rad_s", {bg_out[0], bg_out[1], bg_out[2]}},
        {"accel_bias_m_s2", {ba_out[0], ba_out[1], ba_out[2]}},
        {"gravity_target_m_s2", {g_out[0], g_out[1], g_out[2]}},
        {"estimated", {"rotation", "translation", "timeshift", "gyro_bias", "accel_bias"}},
        {"refinement", s.refine_ceres ? "ceres" : "none"},
        {"weighting", s.refine_ceres ? "refined: residuals weighted by noise levels estimated from the residuals "
                                       "(variance components); no IMU noise model assumed"
                                     : "unweighted least squares; no IMU noise model used"},
        {"conventions", {{"T_cam_imu", "p_cam = T_cam_imu * p_imu (Kalibr camchain T_cam_imu, 'imu0 to cam0')"},
                         {"timeshift_cam_imu_s", "t_imu = t_cam + timeshift_cam_imu_s (Kalibr)"}}}};
    out.diagnostics["correlation_peak"] = shift.peak;
    out.diagnostics["residual_rms_rad_s"] = rot.residual_rms;
    out.diagnostics["pairs"] = rot.pairs;
    out.diagnostics["inliers"] = rot.inliers;
    out.diagnostics["excitation_rad_s"] = {rot.excitation[0], rot.excitation[1], rot.excitation[2]};
    out.diagnostics["accel"] = {{"residual_rms_m_s", lever.residual_rms},
                                {"triples", lever.triples},
                                {"inliers", lever.inliers},
                                {"triples_with_gap", lever.gap_triples},
                                {"gravity_norm_m_s2", cv::norm(lever.gravity_t)},
                                {"translation_std_m", max_std(lever.cov_t)}};
    if (with_scale.ok) out.diagnostics["accel"]["trajectory_scale"] = with_scale.scale;  // absent when the fit failed
    out.diagnostics["segments"] = {
        {"timeshift_s", {s1.shift_s, s2.shift_s}},
        {"timeshift_diff_ms", shift_diff_ms(s1, s2)},
        {"rotation_diff_deg", (r1.ok && r2.ok) ? rotation_angle_deg(r1.R_cam_imu, r2.R_cam_imu) : 180.0},
        {"translation_diff_m", (l1.ok && l2.ok) ? cv::norm(l1.t_ci - l2.t_ci) : 1e9}};
    out.diagnostics["max_shift_s"] = s.max_shift_s;
    out.selection = {{"camera_dataset", obs.cam_dataset}, {"camera_stream", obs.cam_stream}, {"imu_dataset", obs.imu_dataset},
                     {"imu_stream", obs.imu_stream}, {"resolved_target", targets::to_json(obs.target)},
                     {"segments", "first half vs second half of the camera time span"}};

    const fs::path adir = ctx.run_dir / "artifacts";
    std::ostringstream csv;
    csv << "timeshift_s,correlation\n";
    for (const auto& [sh, c] : shift.curve) csv << sh << "," << c << "\n";
    if (auto st = write_file_atomic(adir / "timeshift_correlation.csv", csv.str()); !st.ok()) return fail(out, st.error().to_string());
    out.artifacts.push_back({"artifacts/timeshift_correlation.csv", "", 0, "|w| correlation vs time shift"});
    out.status = model::RunStatus::Succeeded;
    char msg[200];
    std::snprintf(msg, sizeof(msg), "T_cam_imu%s, time shift %.2f ms; lever arm %.1f mm (linear std %.1f mm) from %zu pose triples",
                  s.refine_ceres ? " (refined)" : "", shift_out * 1e3, cv::norm(t_out) * 1e3, max_std(lever.cov_t) * 1e3,
                  lever.inliers);
    out.message = msg;
    out.message += times_suffix(out.diagnostics) + loss_suffix(obs.imu_columns);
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

class FullValidator final : public Validator {
 public:
  FullValidator() : info_(make_full_info()) {}
  std::string id() const override { return kFullValidatorId; }
  std::string version() const override { return kFullValidatorVersion; }
  bool compatible_with(const std::string& algorithm_id, const std::string& version, std::string* reason) const override {
    if (algorithm_id == kFullAlgorithmId && version.rfind("1.", 0) == 0) return true;
    if (reason) *reason = "validator handles " + std::string(kFullAlgorithmId) + " 1.x only";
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
    push("correlation_peak", d.value("correlation_peak", 0.0));
    push("residual_rms", d.value("residual_rms_rad_s", 1e9));
    push("translation_std", a.value("translation_std_m", 1e9));
    const bool refined = d.contains("refined") && d["refined"].is_object();
    const Json& seg = refined ? d["refined"]["segments"] : d["segments"];
    push("gravity_magnitude", std::abs((refined ? d["refined"].value("gravity_norm_m_s2", 0.0)
                                                : a.value("gravity_norm_m_s2", 0.0)) - kGravity));
    if (a.contains("trajectory_scale") && a["trajectory_scale"].is_number()) {
      push("trajectory_scale", std::abs(a["trajectory_scale"].get<double>() - 1.0));
    } else {
      const auto c = spec("trajectory_scale");
      out.checks.push_back(skipped_check(c, "trajectory-scale fit failed", enabled(c)));
    }
    push("segment_rotation_diff", seg.value("rotation_diff_deg", 180.0));
    push("segment_timeshift_diff", seg.value("timeshift_diff_ms", 1e9));
    push("segment_translation_diff", seg.value("translation_diff_m", 1e9));
    if (refined) push("refined_reprojection_rms", d["refined"].value("reprojection_rms_px", 1e9));
    push("accel_residual_rms", a.value("residual_rms_m_s", 1e9));
    push("timeshift_margin", std::abs(ctx.run.result.value("timeshift_cam_imu_s", 0.0)) / d.value("max_shift_s", 0.1));
    push_imu_support(info_, ctx.run, thr, enabled, out.checks);
    push_lever_arm_support(info_, ctx.run, thr, enabled, out.checks);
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

void register_full(Registry& reg) {
  reg.add(std::make_shared<FullAlgorithm>());
  reg.add(std::make_shared<FullValidator>());
}

}  // namespace mscal::algorithms::camera_imu
