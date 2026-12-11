#include "observations.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <opencv2/calib3d.hpp>

namespace mscal::algorithms::camera_imu {

namespace ci = camera_intrinsics;

Result<Settings> parse_settings(const Json& j, const std::string& algorithm) {
  Settings s;
  try {
    if (!j.contains("target") || j["target"].is_null()) return make_error("settings.invalid", "setting 'target' is required");
    auto t = targets::from_json(j["target"]);
    if (!t.ok()) return t.error();
    // Poses need one rigid target frame per image; a set has an independent frame per board.
    if (std::holds_alternative<targets::CheckerboardSet>(t.value())) {
      return make_error("settings.invalid", algorithm + " needs a single-board target, not checkerboard_set");
    }
    s.target = t.value();
    s.max_shift_s = j.value("max_shift_s", 0.1);
    s.max_detect_frames = j.value("max_detect_frames", 0);
    s.threads = j.value("threads", 0);
    s.max_gap_factor = j.value("max_gap_factor", 1.6);
    s.max_view_rms_px = j.value("max_view_rms_px", 3.0);
    s.window_s = j.value("window_s", 0.5);
    s.intrinsics_area_px = j.value("intrinsics_area_px", 0.0);
    const std::string refine = j.value("refine", std::string("none"));
    if (refine != "none" && refine != "ceres") return make_error("settings.invalid", "refine must be none or ceres");
    s.refine_ceres = refine == "ceres";
  } catch (const std::exception& e) {
    return make_error("settings.invalid", e.what());
  }
  if (!(s.max_shift_s > 0 && s.max_shift_s <= 1.0)) return make_error("settings.invalid", "max_shift_s must be in (0, 1]");
  if (!(s.window_s >= 0.1 && s.window_s <= 5.0)) return make_error("settings.invalid", "window_s must be in [0.1, 5]");
  if (!(s.intrinsics_area_px >= 0)) return make_error("settings.invalid", "intrinsics_area_px must be >= 0");
  return s;
}

Json mat_json(const cv::Matx33d& R) {
  return Json::array({Json::array({R(0, 0), R(0, 1), R(0, 2)}), Json::array({R(1, 0), R(1, 1), R(1, 2)}),
                      Json::array({R(2, 0), R(2, 1), R(2, 2)})});
}

AreaOfUse area_of_use(const model::InputBinding& in, const ci::CameraModel& cam, const Settings& s) {
  AreaOfUse a;
  a.cx = cam.cx, a.cy = cam.cy;
  const Json& v = in.area_of_use;
  const double validated = v.is_object() ? v.value("radius_px", 0.0) : 0.0;
  if (validated > 0) {
    a.source = "validated";
    a.radius_px = validated;
    if (v.contains("principal_point") && v["principal_point"].is_array() && v["principal_point"].size() == 2) {
      a.cx = v["principal_point"][0].get<double>(), a.cy = v["principal_point"][1].get<double>();
    }
  }
  if (s.intrinsics_area_px > 0) {
    if (validated <= 0) a.source = "declared", a.radius_px = s.intrinsics_area_px;
    else if (s.intrinsics_area_px < validated) a.source = "validated, narrowed by the task", a.radius_px = s.intrinsics_area_px;
  }
  return a;
}

std::string area_note(const Json& d) {
  if (!d.contains(kAreaKey)) return "";
  const Json& a = d[kAreaKey];
  const auto without = a.value("views_posed_without_area", 0), with = a.value("views_posed", 0);
  if (a.value("source", std::string("none")) == "none" || without <= with) return "";
  char b[200];
  std::snprintf(b, sizeof(b), " (the intrinsics' area of use, r <= %.0f px, left out %d of %d posed views)",
                a.value("radius_px", 0.0), without - with, without);
  return b;
}

std::vector<CheckSpec> area_check_specs() {
  return {
      {"intrinsics_area_of_use", "Corners used lie within the validated area of use of the intrinsics", model::CheckClass::Required,
       Json(), "<=", "px", false, true},
      {"area_views_retained", "Posed views kept within the intrinsics' area of use / posed views without it",
       model::CheckClass::Advisory, 0.8, ">=", "fraction", true, true},
  };
}

SettingSpec area_setting_spec() {
  return {"intrinsics_area_px", "number", 0.0, {}, true,
          "Declared area of use of the intrinsics [px from the principal point]: corners farther out are left out. 0 = "
          "the validated area of the Active intrinsics only. A declared area is never a validated one: with external "
          "intrinsics the validation stays Inconclusive"};
}

void push_area_checks(const AlgorithmInfo& info, const model::Run& run, const Json& thr,
                      const std::function<bool(const CheckSpec&)>& enabled, std::vector<model::CheckResult>& out) {
  const CheckSpec area = *find_check(info, "intrinsics_area_of_use");
  const CheckSpec kept = *find_check(info, "area_views_retained");
  const Json& d = run.diagnostics;
  if (!d.contains(kAreaKey)) {
    const std::string why = "the run predates the intrinsics' area of use (" + run.algorithm_id + " " + run.algorithm_version +
                            "): its corners are not known to lie within a validated area; run the task again";
    out.push_back(skipped_check(area, why, enabled(area)));
    out.push_back(skipped_check(kept, why, enabled(kept)));
    return;
  }
  const Json& a = d[kAreaKey];
  const std::string source = a.value("source", std::string("none"));
  const double radius = a.value("radius_px", 0.0), used = a.value("max_corner_radius_used_px", 0.0);
  const auto corners_used = a.value("corners_used", 0), corners_excluded = a.value("corners_excluded", 0);
  model::CheckResult r;
  r.id = area.id;
  r.title = area.title;
  r.check_class = area.check_class;
  r.enabled = enabled(area);
  r.comparator = area.comparator;
  r.unit = area.unit;
  r.value = used;
  char b[520];
  if (source == "validated" || source == "validated, narrowed by the task") {
    r.threshold = radius;
    const bool ok = used <= radius + 1e-6;
    r.status = ok ? model::CheckStatus::Passed : model::CheckStatus::Failed;
    std::snprintf(b, sizeof(b), "%d corners used, out to %.0f px from the principal point; area of use r <= %.0f px (%s)%s; %d corners "
                  "beyond it left out",
                  corners_used, used, radius, source.c_str(), ok ? "" : ": corners beyond it were used", corners_excluded);
  } else if (source == "declared") {
    r.threshold = radius;
    r.status = model::CheckStatus::Skipped;
    std::snprintf(b, sizeof(b), "the area r <= %.0f px is declared by the task, not validated by mscal (external intrinsics, or "
                  "intrinsics validated before validator 1.2): the %d corners used are not within a validated area of use. "
                  "Calibrate, validate and adopt the intrinsics with mscal for a formal result", radius, corners_used);
  } else {
    r.status = model::CheckStatus::Skipped;
    std::snprintf(b, sizeof(b), "the intrinsics carry no validated area of use (external intrinsics, or validated before validator 1.2): "
                  "%d corners out to %.0f px were used where the distortion is not known to be validated. Calibrate, "
                  "validate and adopt the intrinsics with mscal for a formal result", corners_used, used);
  }
  r.reason = b;
  out.push_back(r);
  const auto without = a.value("views_posed_without_area", 0);
  if (without <= 0) out.push_back(skipped_check(kept, "no posed views", enabled(kept)));
  else out.push_back(numeric_check(kept, thr, static_cast<double>(a.value("views_posed", 0)) / without, enabled(kept)));
}

Result<Observations> observe(const RunContext& ctx, const Settings& s, bool with_accel, Json& diagnostics) {
  Observations o;
  if (ctx.run.sensors.size() != 2) return make_error("run.input", "task needs a camera and an IMU sensor");
  // Intrinsics: only from the bound Active input (never defaults).
  const model::InputBinding* in = nullptr;
  for (const auto& b : ctx.run.inputs) {
    if (b.name == "intrinsics") in = &b;
  }
  if (!in) return make_error("run.input", "no camera intrinsics input bound");
  auto cam_r = ci::CameraModel::from_json(in->values);
  if (!cam_r.ok()) return cam_r.error();
  o.cam = cam_r.value();
  const AreaOfUse area = area_of_use(*in, o.cam, s);

  // Streams bound to the two sensors (searched over the task datasets).
  const ResolvedDataset* cam_ds = nullptr;
  const ResolvedDataset* imu_ds = nullptr;
  for (const auto& d : ctx.datasets) {
    for (const auto& b : d.record.streams) {
      if (!cam_ds && b.sensor_id == ctx.run.sensors[0] && b.kind == "images") cam_ds = &d, o.cam_stream = b.stream;
      if (!imu_ds && b.sensor_id == ctx.run.sensors[1] && b.kind == "imu") imu_ds = &d, o.imu_stream = b.stream;
    }
  }
  if (!cam_ds || !imu_ds) return make_error("run.input", "dataset streams must be bound to both the camera and the IMU");
  o.cam_dataset = cam_ds->record.id;
  o.imu_dataset = imu_ds->record.id;
  auto cam_reader = data::open_reader(cam_ds->record.reader, cam_ds->path);
  if (!cam_reader.ok()) return cam_reader.error();
  auto frames_r = cam_reader.value()->image_frames(o.cam_stream);
  if (!frames_r.ok()) return frames_r.error();
  const auto& frames = frames_r.value();
  if (frames.size() < 20 || frames.front().timestamp_ns == 0) {
    return make_error("run.input", "camera stream needs >= 20 frames with absolute timestamps");
  }

  // IMU on its own clock: axis -1 requests the time column.
  ctx.progress({"read", with_accel ? "reading gyroscope and accelerometer" : "reading gyroscope", -1});
  auto imu_reader = data::open_reader(imu_ds->record.reader, imu_ds->path);
  if (!imu_reader.ok()) return imu_reader.error();
  const std::vector<int> axes = with_accel ? std::vector<int>{-1, 0, 1, 2, 3, 4, 5} : std::vector<int>{-1, 0, 1, 2};
  auto g = imu_reader.value()->read_imu(o.imu_stream, axes);
  if (!g.ok()) return g.error();
  const auto& gc = g.value();
  if (gc.origin_ns == 0) return make_error("run.input", "IMU stream has no absolute timestamps; cannot align it with the camera");
  if (gc.count < 100 || gc.non_increasing > 0) return make_error("run.input", "IMU stream too short or timestamps not increasing");
  for (std::size_t i = 0; i < gc.count; ++i) {
    ImuSample smp;
    smp.t = gc.columns[0][i];
    smp.gyro = {gc.columns[1][i], gc.columns[2][i], gc.columns[3][i]};
    if (with_accel) smp.accel = {gc.columns[4][i], gc.columns[5][i], gc.columns[6][i]};
    o.imu.push_back(smp);
    o.gyro_t.push_back(smp.t);
    o.gyro_w.push_back(smp.gyro);
  }

  // Target poses with the Active intrinsics.
  auto resolved = ci::resolve_target(s.target, frames, ctx.cancel, ctx.progress, &o.probe);
  if (!resolved.ok()) {
    if (ctx.cancel.requested()) return make_error("run.cancelled", "cancelled while probing the target");
    return resolved.error();
  }
  o.target = resolved.value();
  const auto picked = ci::spread(frames.size(), static_cast<std::size_t>(std::max(0, s.max_detect_frames)));
  auto batch = ci::detect_frames(frames, picked, o.target, s.threads, ctx.cancel, ctx.progress);
  if (!batch.ok()) return batch.error();
  if (ctx.cancel.requested()) return make_error("run.cancelled", "cancelled during target detection");
  if (batch.value().image_size != cv::Size(o.cam.width, o.cam.height)) {
    return make_error("run.input", "image size differs from the Active intrinsics resolution");
  }
  ctx.progress({"poses", "solving target poses", -1});
  // Area of use (addendum 3): corners beyond it are left out before the pose is solved; the pose without the
  // area is solved too, only to count what the area removed.
  const bool restrict = area.source != "none";
  std::size_t corners_detected = 0, corners_used = 0, corners_outside = 0, views_detected = 0, views_excluded = 0, posed_without = 0;
  double max_used = 0;
  auto good_pose = [&](ci::View& v) { return ci::solve_pose(o.cam, v) && ci::rms_error(o.cam, {v}, nullptr) <= s.max_view_rms_px; };
  for (std::size_t k = 0; k < picked.size(); ++k) {
    const auto& d = batch.value().detections[k];
    if (d.ids.size() < 12) continue;
    ++views_detected;
    corners_detected += d.ids.size();
    ci::View full, v;
    for (std::size_t i = 0; i < d.ids.size(); ++i) {
      const cv::Point2f ip(static_cast<float>(d.image_points[i][0]), static_cast<float>(d.image_points[i][1]));
      const auto obj = targets::object_point(o.target, d.ids[i]);
      const cv::Point3f op(static_cast<float>(obj[0]), static_cast<float>(obj[1]), static_cast<float>(obj[2]));
      full.ids.push_back(d.ids[i]), full.image_points.push_back(ip), full.object_points.push_back(op);
      if (restrict && std::hypot(ip.x - area.cx, ip.y - area.cy) > area.radius_px) {
        ++corners_outside;
        continue;
      }
      v.ids.push_back(d.ids[i]), v.image_points.push_back(ip), v.object_points.push_back(op);
    }
    if (restrict) posed_without += good_pose(full) ? 1 : 0;
    if (v.ids.size() < 12) {
      ++views_excluded;
      continue;
    }
    if (!ci::solve_pose(o.cam, v)) continue;
    if (ci::rms_error(o.cam, {v}, nullptr) > s.max_view_rms_px) {
      ++o.rejected_poses;
      continue;
    }
    corners_used += v.ids.size();
    for (const auto& p : v.image_points) max_used = std::max(max_used, static_cast<double>(std::hypot(p.x - area.cx, p.y - area.cy)));
    cv::Matx33d R;
    cv::Rodrigues(v.rvec, R);
    PoseSample p;
    p.t = static_cast<double>(frames[picked[k]].timestamp_ns - gc.origin_ns) * 1e-9;
    p.R_ct = R;
    p.p_tc = -(R.t() * v.tvec);
    o.poses.push_back(p);
    o.views.push_back(std::move(v));
  }
  if (!restrict) posed_without = o.poses.size();
  diagnostics[kAreaKey] = {
      {"source", area.source},
      {"radius_px", area.radius_px},
      {"principal_point", {area.cx, area.cy}},
      {"declared_px", s.intrinsics_area_px},
      {"validated_px", in->area_of_use.is_object() ? in->area_of_use.value("radius_px", 0.0) : 0.0},
      {"corners_detected", corners_detected},
      {"corners_used", corners_used},
      {"corners_excluded", corners_outside},  // beyond the area (views with fewer than 12 left drop the rest too)
      {"max_corner_radius_used_px", max_used},
      {"views_detected", views_detected},
      {"views_excluded", views_excluded},
      {"views_posed", o.poses.size()},
      {"views_posed_without_area", posed_without}};
  std::vector<double> gaps;
  for (std::size_t i = 1; i < frames.size(); ++i) gaps.push_back(static_cast<double>(frames[i].timestamp_ns - frames[i - 1].timestamp_ns) * 1e-9);
  std::nth_element(gaps.begin(), gaps.begin() + static_cast<std::ptrdiff_t>(gaps.size() / 2), gaps.end());
  o.frame_dt = gaps[gaps.size() / 2];
  o.frames = frames.size();
  diagnostics["frames"] = frames.size();
  diagnostics["frames_posed"] = o.poses.size();
  diagnostics["poses_rejected_reprojection"] = o.rejected_poses;
  if (!o.probe.is_null()) diagnostics["aprilgrid_border_probe"] = o.probe;
  return o;
}

}  // namespace mscal::algorithms::camera_imu
