// camera_imu, second method: the turning of the rig is taken from the gyro and fitted to all pictures at once, and the
// lever arm is weighed by how well each picture is known (gyro_attitude.hpp). Its results are candidates: the limits
// that belong to it are not set yet, so its own measures are shown as information and today's checks decide.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

#include "camera_imu.hpp"
#include "gyro_attitude.hpp"
#include "mscal/core/fs.hpp"
#include "observations.hpp"

namespace mscal::algorithms::camera_imu {
namespace {

using model::CheckClass;

constexpr const char* kGyroAlgorithmId = "camera_imu.gyro_attitude";
constexpr const char* kGyroAlgorithmVersion = "1.2.2";  // 1.2.2: a picture in which a checkerboard cannot be whole is told by a quick look and not searched further (KI-51); 1.2.1: a picture whose corners do not fix a pose, all on one line, is left out and named (KI-41); 1.2: AprilGrid tags at the edge of the picture can be left out, a setting, off by default (KI-35); 1.1: the 6 sigma rule is a setting, off
constexpr const char* kGyroValidatorId = "camera_imu.gyro_attitude.checks";
constexpr const char* kGyroValidatorVersion = "1.0.0";
constexpr double kGravity = 9.81;
constexpr const char* kKey = "gyro_attitude";  // this method's own diagnostics

// When the focal length is shown as a number: only where the motion tells it from the board size, as a number would mislead
// otherwise. The method's author's proposal from the research (camera_imu_methods.md), not an accepted limit; it decides no check.
constexpr double kTellsApartStd = 0.003, kTellsApartCorr = 0.9;

CheckSpec information(const char* id, const char* title, const char* unit) {
  return {id, title, CheckClass::Advisory, Json(), "", unit, false, true};
}

AlgorithmInfo make_gyro_info() {
  AlgorithmInfo info;
  info.id = kGyroAlgorithmId;
  info.version = kGyroAlgorithmVersion;
  info.kind = "camera_imu";
  info.title = "Camera–IMU extrinsic and time offset, turning from the gyro (candidate)";
  info.description =
      "The same results as the standard method. The attitude integrated from the gyro over stretches of 10 s is fitted to the "
      "target in every picture at once; the lever arm is then solved with every picture weighed by how well its corners fix "
      "the camera's place. Not the standard method; which of the two serves which recording is not decided.";
  info.sensors = {{model::SensorRole::Camera, "camera"}, {model::SensorRole::Imu, "imu"}};
  info.inputs = {{"intrinsics", "camera_intrinsics", 0, true, "Active intrinsics of the camera"}};
  info.caution =
      "Accuracy not formally accepted: known answer only on simulated recordings, and compared with published references on "
      "two public recordings. The limits of this method's own checks are not set yet. An error of 1 % in the focal length "
      "moves the camera by about 1 % of its distance to the target without any other check failing.";
  info.recording =
      "The target static and in view; the rig turned about every axis and pushed toward the target and to the side for about "
      "2 min (camera and IMU recorded together); good light and short exposure against motion blur.";
  info.settings = {
      {"target", "object", Json(), {}, false, "Calibration target (checkerboard or aprilgrid)"},
      {"max_shift_s", "number", 0.1, {}, false, "Time-shift search window +/- [s]"},
      {"max_detect_frames", "int", 0, {}, true, "Frames searched for the target (0 = all; consecutive frames are needed)"},
      {"max_view_rms_px", "number", 3.0, {}, true, "Discard poses whose reprojection RMS exceeds this"},
      {"max_gap_factor", "number", 1.6, {}, true, "For the start: split the trajectory where frames are further apart than factor x frame interval"},
      {"leave_out_beyond_6_sigma", "bool", false, {}, true,
       "Leave out pictures whose turning is more than 6 sigma from the gyro's, as version 1.0.0 did (false = only weigh them down)"},
      {"threads", "int", 0, {}, true, "Detection threads (0 = automatic)"},
      stream_times_setting_spec(),
      area_setting_spec(),
  };
  info.validator_id = kGyroValidatorId;
  info.checks = {
      // Measured as by the standard method, with its limits.
      {"rotational_excitation", "Smallest rotation-rate excitation (all axes rotated)", CheckClass::Mandatory, 0.2, ">=", "rad/s", true, true},
      {"gravity_magnitude", "| |g| - 9.81 | of the estimated gravity", CheckClass::Required, 0.1, "<=", "m/s^2", true, true},
      {"trajectory_scale", "|1 - s| for the camera trajectory vs the accelerometer (target size, focal length)", CheckClass::Required, 0.03, "<=", "", true, true},
      {"segment_rotation_diff", "Rotation difference between halves", CheckClass::Required, 1.0, "<=", "deg", true, true},
      {"segment_timeshift_diff", "Time-shift difference between halves", CheckClass::Required, 5.0, "<=", "ms", true, true},
      {"segment_translation_diff", "Translation difference between halves", CheckClass::Required, 0.02, "<=", "m", true, true},
      {"accel_residual_rms", "Velocity-difference residual per axis (pre-integrated accelerometer vs camera)", CheckClass::Optional, 0.1, "<=", "m/s", true, true},
      // Kept from the standard method on purpose, class and limit: they say whether camera and IMU show the same motion at
      // all, which no other check does. They measure the start (turning speeds from picture to picture); making them
      // advisory waits for a limit of picture_gyro_difference, after the owner's new recordings.
      {"correlation_peak", "|w| correlation at the estimated time shift", CheckClass::Mandatory, 0.9, ">=", "", true, true},
      {"residual_rms", "Angular-velocity residual after alignment", CheckClass::Required, 0.05, "<=", "rad/s", true, true},
      {"timeshift_margin", "|time shift| / search window", CheckClass::Advisory, 0.8, "<=", "ratio", true, true},
      // This method's own measures. No limit is set for them.
      information("gyro_turning", "Turning about the weakest axis, by the gyro (no limit set)", "rad/s"),
      information("picture_gyro_difference", "Middle difference between the pictures' turning and the gyro's (no limit set)", "deg"),
      information("pictures_with_imu", "Share of the posed pictures that take part (no limit set)", "fraction"),
      information("stretches_held", "Share of the time inside unbroken stretches (no limit set)", "fraction"),
      information("stated_translation_std", "Stated translation standard deviation (2 to 3 times too small; no limit set)", "m"),
      information("focal_and_board", "Focal length in use, compared with the IMU (a hint; nothing is corrected; no limit set)", "%"),
  };
  info.checks.push_back(imu_support_spec());
  info.checks.push_back(lever_arm_support_spec());
  for (auto& c : area_check_specs()) info.checks.push_back(std::move(c));
  return info;
}

class GyroAttitudeAlgorithm final : public Algorithm {
 public:
  GyroAttitudeAlgorithm() : info_(make_gyro_info()) {}
  const AlgorithmInfo& info() const override { return info_; }
  Status check_settings(const Json& j) const override {
    auto s = parse_settings(j, kGyroAlgorithmId);
    if (!s.ok()) return s.error();
    for (const char* key : {"refine", "window_s"}) {  // of the standard method: refused rather than ignored
      if (j.contains(key)) return make_error("settings.invalid", std::string(kGyroAlgorithmId) + " has no setting " + key);
    }
    return ok_status();
  }

  RunOutput run(const RunContext& ctx) override {
    RunOutput out;
    auto sr = parse_settings(ctx.run.settings, kGyroAlgorithmId);
    if (!sr.ok()) return fail(out, sr.error().to_string());
    const Settings s = sr.value();
    auto obs_r = observe(ctx, s, true, out.diagnostics);
    if (!obs_r.ok()) {
      out.status = obs_r.error().code == "run.cancelled" ? model::RunStatus::Cancelled : model::RunStatus::Failed;
      out.message = obs_r.error().message;
      return out;
    }
    const Observations& obs = obs_r.value();
    const auto start_r = start_from_rates(ctx, s, obs, out.diagnostics);
    if (!start_r.ok()) return fail(out, start_r.error().message);
    const RateStart& start = start_r.value();
    const std::string notes = loss_suffix(obs.imu_columns) + area_note(out.diagnostics) + no_pose_suffix(obs);

    GyroAttitudeInput in;
    in.cam = obs.cam, in.poses = obs.poses, in.views = obs.views, in.imu = obs.imu;
    in.R_ci = start.rotation.R_cam_imu, in.gyro_bias = start.rotation.gyro_bias, in.shift_s = start.shift.shift_s;
    GyroAttitudeParams whole;
    whole.leave_out_beyond_6_sigma = s.leave_out_beyond_6_sigma;
    ctx.progress({"turning", "fitting the gyro's attitude to all pictures", -1});
    const auto turning = fit_turning(in, whole);
    if (!turning.ok) return fail(out, turning.message + notes);
    ctx.progress({"translate", "estimating the lever arm from the accelerometer", -1});
    const auto places = camera_places(in, turning);
    const auto lever = fit_lever_arm(in, turning, places, whole);
    if (!lever.ok) {
      LeverArmEstimate why;
      why.triples = lever.triples, why.gap_triples = lever.gap_triples;
      return fail(out, lever_arm_failure(why, whole.window_s, "camera poses") + notes);
    }
    // Each half by itself; only the start is shared.
    ctx.progress({"halves", "the same for each half of the recording", -1});
    const double mid = 0.5 * (start.rates.front().t0 + start.rates.back().t1);
    GyroAttitudeParams first = whole, second = whole;
    first.t_max = mid, second.t_min = mid;
    const auto t1 = fit_turning(in, first), t2 = fit_turning(in, second);
    const auto l1 = fit_lever_arm(in, t1, camera_places(in, t1), first), l2 = fit_lever_arm(in, t2, camera_places(in, t2), second);

    const cv::Matx33d& R = turning.R_ci;
    const auto q = quaternion_xyzw(R);
    const auto vec = [](const cv::Vec3d& v) { return Json{v[0], v[1], v[2]}; };
    out.result = {
        {"T_cam_imu", {{"rotation", mat_json(R)}, {"translation", vec(lever.t_ci)}, {"quaternion_xyzw", {q[0], q[1], q[2], q[3]}}}},
        {"timeshift_cam_imu_s", turning.shift_s},
        {"gyro_bias_rad_s", vec(turning.gyro_bias)},
        {"accel_bias_m_s2", vec(lever.accel_bias)},
        {"gravity_target_m_s2", vec(lever.gravity_t)},
        {"estimated", {"rotation", "translation", "timeshift", "gyro_bias", "accel_bias"}},
        {"refinement", "none"},
        {"weighting", "pictures by the covariance of their corners, with a least error for the integrated gyro (0.02 deg) and "
                      "for a velocity difference (2 mm/s); no IMU noise model used"},
        {"conventions", {{"T_cam_imu", "p_cam = T_cam_imu * p_imu (Kalibr camchain T_cam_imu, 'imu0 to cam0')"},
                         {"timeshift_cam_imu_s", "t_imu = t_cam + timeshift_cam_imu_s (Kalibr)"}}}};
    const auto& rot = start.rotation;
    out.diagnostics["correlation_peak"] = start.shift.peak;
    out.diagnostics["residual_rms_rad_s"] = rot.residual_rms;
    out.diagnostics["pairs"] = rot.pairs;
    out.diagnostics["inliers"] = rot.inliers;
    out.diagnostics["excitation_rad_s"] = vec(rot.excitation);
    out.diagnostics["accel"] = {{"residual_rms_m_s", lever.residual_rms},
                                {"triples", lever.triples},
                                {"inliers", lever.inliers},
                                {"triples_with_gap", lever.gap_triples},
                                {"gravity_norm_m_s2", cv::norm(lever.gravity_t)}};
    if (lever.scale_ok) out.diagnostics["accel"]["trajectory_scale"] = lever.scale;  // absent when the fit failed
    const bool turned = t1.ok && t2.ok, moved = l1.ok && l2.ok;
    out.diagnostics["segments"] = {{"timeshift_s", {t1.shift_s, t2.shift_s}},
                                   {"timeshift_diff_ms", turned ? std::abs(t1.shift_s - t2.shift_s) * 1e3 : 1e9},
                                   {"rotation_diff_deg", turned ? rotation_angle_deg(t1.R_ci, t2.R_ci) : 180.0},
                                   {"translation_diff_m", moved ? cv::norm(l1.t_ci - l2.t_ci) : 1e9}};
    out.diagnostics["max_shift_s"] = s.max_shift_s;
    Json own = {{"stretches", turning.stretches},
                {"pictures", turning.pictures},
                {"pictures_inliers", turning.inliers},
                {"pictures_left_out", turning.pictures_out},
                {"leave_out_beyond_6_sigma", whole.leave_out_beyond_6_sigma},
                {"held_s", turning.held_s},
                {"span_s", turning.span_s},
                {"sigma_px", turning.sigma},
                {"median_difference_deg", turning.median_error_deg},
                {"excitation_rad_s", vec(turning.excitation)},
                {"stated_rotation_std_deg", vec(turning.rotation_std_rad * (180.0 / CV_PI))},
                {"stated_timeshift_std_s", turning.shift_std_s},
                {"stated_translation_std_m", vec(lever.t_std)},
                {"stated_uncertainty", "2 to 3 times too small on simulated recordings"},
                {"start", {{"rotation", mat_json(in.R_ci)}, {"timeshift_s", in.shift_s}, {"gyro_bias_rad_s", vec(in.gyro_bias)}}}};
    if (lever.size_ok) {
      own["focal_and_board"] = {{"focal_error", lever.focal_error}, {"focal_stated_std", lever.focal_std}, {"board_error", lever.board_error},
                                {"board_stated_std", lever.board_std}, {"correlation", lever.focal_board_corr}, {"applied", false}};
    }
    out.diagnostics[kKey] = std::move(own);
    out.selection = {{"camera_dataset", obs.cam_dataset}, {"camera_stream", obs.cam_stream}, {"imu_dataset", obs.imu_dataset},
                     {"imu_stream", obs.imu_stream}, {"resolved_target", targets::to_json(obs.target)},
                     {"segments", "first half vs second half of the camera time span"}};

    std::ostringstream csv;
    csv << "timeshift_s,correlation\n";
    for (const auto& [sh, c] : start.shift.curve) csv << sh << "," << c << "\n";
    if (auto st = write_file_atomic(ctx.run_dir / "artifacts" / "timeshift_correlation.csv", csv.str()); !st.ok()) return fail(out, st.error().to_string());
    out.artifacts.push_back({"artifacts/timeshift_correlation.csv", "", 0, "|w| correlation vs time shift (the start)"});
    out.status = model::RunStatus::Succeeded;
    char msg[220];
    std::snprintf(msg, sizeof(msg), "T_cam_imu (turning from the gyro), time shift %.2f ms; lever arm %.1f mm from %zu pose triples in %zu stretches",
                  turning.shift_s * 1e3, cv::norm(lever.t_ci) * 1e3, lever.triples, turning.stretches);
    out.message = msg + left_out_note(turning, whole) + times_suffix(out.diagnostics) + loss_suffix(obs.imu_columns) + no_pose_suffix(obs);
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

class GyroAttitudeValidator final : public Validator {
 public:
  GyroAttitudeValidator() : info_(make_gyro_info()) {}
  std::string id() const override { return kGyroValidatorId; }
  std::string version() const override { return kGyroValidatorVersion; }
  bool compatible_with(const std::string& algorithm_id, const std::string& version, std::string* reason) const override {
    if (algorithm_id == kGyroAlgorithmId && version.rfind("1.", 0) == 0) return true;
    if (reason) *reason = "validator handles " + std::string(kGyroAlgorithmId) + " 1.x only";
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
    const Json &a = d.at("accel"), &seg = d.at("segments"), &own = d.at(kKey);
    auto push = [&](const char* id, double v) {
      const auto c = spec(id);
      out.checks.push_back(numeric_check(c, thr, v, enabled(c)));
    };
    push("rotational_excitation", d.at("excitation_rad_s").at(0).get<double>());
    push("gravity_magnitude", std::abs(a.value("gravity_norm_m_s2", 0.0) - kGravity));
    if (a.contains("trajectory_scale") && a["trajectory_scale"].is_number()) {
      push("trajectory_scale", std::abs(a["trajectory_scale"].get<double>() - 1.0));
    } else {
      const auto c = spec("trajectory_scale");
      out.checks.push_back(skipped_check(c, "trajectory-scale fit failed", enabled(c)));
    }
    push("segment_rotation_diff", seg.value("rotation_diff_deg", 180.0));
    push("segment_timeshift_diff", seg.value("timeshift_diff_ms", 1e9));
    push("segment_translation_diff", seg.value("translation_diff_m", 1e9));
    push("accel_residual_rms", a.value("residual_rms_m_s", 1e9));
    push("correlation_peak", d.value("correlation_peak", 0.0));
    push("residual_rms", d.value("residual_rms_rad_s", 1e9));
    push("timeshift_margin", std::abs(ctx.run.result.value("timeshift_cam_imu_s", 0.0)) / d.value("max_shift_s", 0.1));

    // Information: a value without a limit (model::is_information). It decides nothing.
    auto say = [&](const char* id, const Json& value, const std::string& why) {
      auto r = skipped_check(spec(id), why, true);
      r.status = model::CheckStatus::NotEvaluated;
      r.value = value;
      out.checks.push_back(r);
    };
    const double span = own.value("span_s", 0.0), used = own.value("pictures", 0.0), left = own.value("pictures_left_out", 0.0);
    const double stretches = own.value("stretches", 0.0);
    char b[320];
    say("gyro_turning", own.at("excitation_rad_s").at(0), "over the stretches; a picture lost inside one does not lower it. No limit is set");
    std::snprintf(b, sizeof(b), "as corners with an error of %.2f px. No limit is set", own.value("sigma_px", 0.0));
    say("picture_gyro_difference", own.value("median_difference_deg", 0.0), b);
    std::snprintf(b, sizeof(b), "%.0f of %.0f; the others lie beside an IMU gap or in a stretch with too few. No limit is set", used, used + left);
    say("pictures_with_imu", used + left > 0 ? used / (used + left) : 0.0, b);
    std::snprintf(b, sizeof(b), "%.0f stretches of at most 10 s, together %.0f of %.0f s. No limit is set", stretches, own.value("held_s", 0.0), span);
    say("stretches_held", span > 0 ? own.value("held_s", 0.0) / span : 0.0, b);
    double largest = 0;
    for (const auto& v : own.at("stated_translation_std_m")) largest = std::max(largest, v.get<double>());
    say("stated_translation_std", largest, "2 to 3 times too small on simulated recordings: not the accuracy of the result");
    say_sizes(own, say);
    push_imu_support(info_, ctx.run, thr, enabled, out.checks);
    push_lever_arm_support(info_, ctx.run, thr, enabled, out.checks);
    push_area_checks(info_, ctx.run, thr, enabled, out.checks);
    out.data = {{"evaluated", "recorded statistics of the run"}};
    if (d.contains(kAreaKey)) out.data[kAreaKey] = d[kAreaKey];
    out.metrics = {{"timeshift_ms", ctx.run.result.value("timeshift_cam_imu_s", 0.0) * 1e3}};
    return out;
  }

 private:
  // Focal length, accelerometer scale and board size look alike; never a correction, and a number only where the motion
  // tells the focal length from the size.
  template <typename Say>
  static void say_sizes(const Json& own, const Say& say) {
    const Json s = own.value("focal_and_board", Json::object());
    const double fs = s.value("focal_stated_std", 1.0), bs = s.value("board_stated_std", 1.0), corr = s.value("correlation", 1.0);
    if (!(fs < kTellsApartStd && bs < kTellsApartStd && std::abs(corr) < kTellsApartCorr)) {
      say("focal_and_board", Json(), "this motion does not tell a wrong focal length from a wrong board size: push the rig toward the target and to the side");
      return;
    }
    const double f = 100 * s.value("focal_error", 0.0), z = 100 * s.value("board_error", 0.0);
    char b[420];
    std::snprintf(b, sizeof(b), "a hint from the IMU, not a measured focal length: the one in use looks %.1f %% too %s and the board %.1f %% %s than stated (stated +-%.1f and +-%.1f %%, which is too "
                                "small). An accelerometer scale error looks the same. Nothing was corrected",
                  std::abs(f), f >= 0 ? "long" : "short", std::abs(z), z >= 0 ? "smaller" : "larger", 100 * fs, 100 * bs);
    say("focal_and_board", f, b);
  }

  AlgorithmInfo info_;
};

}  // namespace

void register_gyro_attitude(Registry& reg) {
  reg.add(std::make_shared<GyroAttitudeAlgorithm>());
  reg.add(std::make_shared<GyroAttitudeValidator>());
}

}  // namespace mscal::algorithms::camera_imu
