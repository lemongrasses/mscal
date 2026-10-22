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
#include "rotation_offset.hpp"

namespace mscal::algorithms::camera_imu {
namespace {

using model::CheckClass;
namespace ci = camera_intrinsics;

struct Settings {
  targets::TargetConfig target;
  double max_shift_s = 0.1;
  int max_detect_frames = 0;
  int threads = 0;
  double max_gap_factor = 1.6;
  double max_view_rms_px = 3.0;
};

Result<Settings> parse(const Json& j) {
  Settings s;
  try {
    if (!j.contains("target") || j["target"].is_null()) return make_error("settings.invalid", "setting 'target' is required");
    auto t = targets::from_json(j["target"]);
    if (!t.ok()) return t.error();
    // Poses need one rigid target frame per image; a set has an independent frame per board.
    if (std::holds_alternative<targets::CheckerboardSet>(t.value())) {
      return make_error("settings.invalid", "camera_imu_rotation needs a single-board target, not checkerboard_set");
    }
    s.target = t.value();
    s.max_shift_s = j.value("max_shift_s", 0.1);
    s.max_detect_frames = j.value("max_detect_frames", 0);
    s.threads = j.value("threads", 0);
    s.max_gap_factor = j.value("max_gap_factor", 1.6);
    s.max_view_rms_px = j.value("max_view_rms_px", 3.0);
  } catch (const std::exception& e) {
    return make_error("settings.invalid", e.what());
  }
  if (!(s.max_shift_s > 0 && s.max_shift_s <= 1.0)) return make_error("settings.invalid", "max_shift_s must be in (0, 1]");
  return s;
}

Json mat_json(const cv::Matx33d& R) {
  return Json::array({Json::array({R(0, 0), R(0, 1), R(0, 2)}), Json::array({R(1, 0), R(1, 1), R(1, 2)}),
                      Json::array({R(2, 0), R(2, 1), R(2, 2)})});
}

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
    auto s = parse(j);
    if (!s.ok()) return s.error();
    return ok_status();
  }

  RunOutput run(const RunContext& ctx) override {
    RunOutput out;
    auto sr = parse(ctx.run.settings);
    if (!sr.ok()) return fail(out, sr.error().to_string());
    const Settings s = sr.value();
    if (ctx.run.sensors.size() != 2) return fail(out, "task needs a camera and an IMU sensor");

    // Intrinsics: only from the bound Active input (never defaults).
    const model::InputBinding* in = nullptr;
    for (const auto& b : ctx.run.inputs) {
      if (b.name == "intrinsics") in = &b;
    }
    if (!in) return fail(out, "no camera intrinsics input bound");
    auto cam_r = ci::CameraModel::from_json(in->values);
    if (!cam_r.ok()) return fail(out, cam_r.error().to_string());
    const ci::CameraModel cam = cam_r.value();

    // Streams bound to the two sensors (searched over the task datasets).
    const ResolvedDataset* cam_ds = nullptr;
    const ResolvedDataset* imu_ds = nullptr;
    std::string cam_stream, imu_stream;
    for (const auto& d : ctx.datasets) {
      for (const auto& b : d.record.streams) {
        if (!cam_ds && b.sensor_id == ctx.run.sensors[0] && b.kind == "images") {
          cam_ds = &d;
          cam_stream = b.stream;
        }
        if (!imu_ds && b.sensor_id == ctx.run.sensors[1] && b.kind == "imu") {
          imu_ds = &d;
          imu_stream = b.stream;
        }
      }
    }
    if (!cam_ds || !imu_ds) return fail(out, "dataset streams must be bound to both the camera and the IMU");
    auto cam_reader = data::open_reader(cam_ds->record.reader, cam_ds->path);
    if (!cam_reader.ok()) return fail(out, cam_reader.error().to_string());
    auto frames_r = cam_reader.value()->image_frames(cam_stream);
    if (!frames_r.ok()) return fail(out, frames_r.error().to_string());
    const auto& frames = frames_r.value();
    if (frames.size() < 20 || frames.front().timestamp_ns == 0) {
      return fail(out, "camera stream needs >= 20 frames with absolute timestamps");
    }

    // Gyro on the IMU clock: axis -1 requests the time column.
    ctx.progress({"read", "reading gyroscope", -1});
    auto imu_reader = data::open_reader(imu_ds->record.reader, imu_ds->path);
    if (!imu_reader.ok()) return fail(out, imu_reader.error().to_string());
    auto g = imu_reader.value()->read_imu(imu_stream, {-1, 0, 1, 2});
    if (!g.ok()) return fail(out, g.error().to_string());
    const auto& gc = g.value();
    if (gc.origin_ns == 0) return fail(out, "IMU stream has no absolute timestamps; cannot align it with the camera");
    if (gc.count < 100 || gc.non_increasing > 0) return fail(out, "IMU stream too short or timestamps not increasing");
    std::vector<cv::Vec3d> wg(gc.count);
    for (std::size_t i = 0; i < gc.count; ++i) wg[i] = {gc.columns[1][i], gc.columns[2][i], gc.columns[3][i]};
    const GyroSeries gyro(gc.columns[0], wg);

    // Target poses with the Active intrinsics.
    Json probe;
    auto resolved = ci::resolve_target(s.target, frames, ctx.cancel, ctx.progress, &probe);
    if (!resolved.ok()) {
      if (ctx.cancel.requested()) return cancelled(out, "cancelled while probing the target");
      return fail(out, resolved.error().to_string());
    }
    if (!probe.is_null()) out.diagnostics["aprilgrid_border_probe"] = probe;
    const auto picked = ci::spread(frames.size(), static_cast<std::size_t>(std::max(0, s.max_detect_frames)));
    auto batch = ci::detect_frames(frames, picked, resolved.value(), s.threads, ctx.cancel, ctx.progress);
    if (!batch.ok()) return fail(out, batch.error().to_string());
    if (ctx.cancel.requested()) return cancelled(out, "cancelled during target detection");
    if (batch.value().image_size != cv::Size(cam.width, cam.height)) {
      return fail(out, "image size differs from the Active intrinsics resolution");
    }
    ctx.progress({"poses", "solving target poses", -1});
    std::vector<double> tc;
    std::vector<cv::Matx33d> Rct;
    std::size_t rejected_poses = 0;
    for (std::size_t k = 0; k < picked.size(); ++k) {
      const auto& d = batch.value().detections[k];
      if (d.ids.size() < 12) continue;
      ci::View v;
      v.ids = d.ids;
      for (std::size_t i = 0; i < d.ids.size(); ++i) {
        v.image_points.emplace_back(static_cast<float>(d.image_points[i][0]), static_cast<float>(d.image_points[i][1]));
        const auto o = targets::object_point(resolved.value(), d.ids[i]);
        v.object_points.emplace_back(static_cast<float>(o[0]), static_cast<float>(o[1]), static_cast<float>(o[2]));
      }
      if (!ci::solve_pose(cam, v)) continue;
      if (ci::rms_error(cam, {v}, nullptr) > s.max_view_rms_px) {
        ++rejected_poses;
        continue;
      }
      cv::Matx33d R;
      cv::Rodrigues(v.rvec, R);
      tc.push_back(static_cast<double>(frames[picked[k]].timestamp_ns - gc.origin_ns) * 1e-9);
      Rct.push_back(R);
    }
    std::vector<double> gaps;
    for (std::size_t i = 1; i < frames.size(); ++i) gaps.push_back(static_cast<double>(frames[i].timestamp_ns - frames[i - 1].timestamp_ns) * 1e-9);
    std::nth_element(gaps.begin(), gaps.begin() + static_cast<std::ptrdiff_t>(gaps.size() / 2), gaps.end());
    const double frame_dt = gaps[gaps.size() / 2];
    const auto rates = camera_rates(tc, Rct, s.max_gap_factor * frame_dt);
    out.diagnostics["frames"] = frames.size();
    out.diagnostics["frames_posed"] = tc.size();
    out.diagnostics["poses_rejected_reprojection"] = rejected_poses;
    out.diagnostics["camera_rate_pairs"] = rates.size();
    if (rates.size() < 50) return fail(out, "only " + std::to_string(rates.size()) + " consecutive posed frame pairs (need >= 50)");

    // Time shift and rotation, then the same on each half (consistency evidence).
    ctx.progress({"align", "estimating time shift and rotation", -1});
    const auto shift = estimate_shift(rates, gyro, s.max_shift_s);
    if (!shift.ok) return fail(out, "camera and gyro do not overlap in time");
    const auto rot = estimate_rotation(rates, gyro, shift.shift_s);
    if (!rot.ok) return fail(out, "not enough overlapping camera/gyro samples for the rotation");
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
        {"timeshift_diff_ms", std::abs(s1.shift_s - s2.shift_s) * 1e3},
        {"rotation_diff_deg", (r1.ok && r2.ok) ? rotation_angle_deg(r1.R_cam_imu, r2.R_cam_imu) : 180.0}};
    out.diagnostics["max_shift_s"] = s.max_shift_s;
    out.selection = {{"camera_dataset", cam_ds->record.id}, {"camera_stream", cam_stream}, {"imu_dataset", imu_ds->record.id},
                     {"imu_stream", imu_stream}, {"resolved_target", targets::to_json(resolved.value())},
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
    out.data = {{"evaluated", "recorded statistics of the run"}};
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
  info.settings = {
      {"target", "object", Json(), {}, false, "Calibration target (checkerboard or aprilgrid)"},
      {"max_shift_s", "number", 0.1, {}, false, "Time-shift search window +/- [s]"},
      {"max_detect_frames", "int", 0, {}, true, "Frames searched for the target (0 = all; consecutive frames are needed)"},
      {"max_view_rms_px", "number", 3.0, {}, true, "Discard poses whose reprojection RMS exceeds this"},
      {"max_gap_factor", "number", 1.6, {}, true, "Skip frame pairs further apart than factor x frame interval"},
      {"threads", "int", 0, {}, true, "Detection threads (0 = automatic)"},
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
  return info;
}

void register_builtin(Registry& reg) {
  reg.add(std::make_shared<RotationAlgorithm>());
  reg.add(std::make_shared<RotationValidator>());
}

}  // namespace mscal::algorithms::camera_imu
