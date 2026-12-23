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
    s.leave_out_beyond_6_sigma = j.value("leave_out_beyond_6_sigma", false);
    s.intrinsics_area_px = j.value("intrinsics_area_px", 0.0);
    const std::string times = j.value("stream_times", std::string("auto"));
    if (times != "auto" && times != "arrival") return make_error("settings.invalid", "stream_times must be auto or arrival");
    s.own_times = times == "auto";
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

SettingSpec stream_times_setting_spec() {
  return {"stream_times", "enum", "auto", {"auto", "arrival"}, true,
          "Which clock times the camera and the IMU of an mscal recording. auto: each by its own, where that clock runs; "
          "arrival: when the samples reached the computer"};
}

Result<RateStart> start_from_rates(const RunContext& ctx, const Settings& s, const Observations& obs, Json& diagnostics) {
  RateStart r{GyroSeries(obs.gyro_t, obs.gyro_w), {}, {}, {}};
  std::vector<double> tc;
  std::vector<cv::Matx33d> Rct;
  for (const auto& p : obs.poses) tc.push_back(p.t), Rct.push_back(p.R_ct);
  const auto failed = [&](const std::string& m) { return make_error("run.input", m + no_pose_suffix(obs)); };
  const double max_gap = s.max_gap_factor * obs.frame_dt;
  r.rates = camera_rates(tc, Rct, max_gap);
  diagnostics["camera_rate_pairs"] = r.rates.size();
  if (r.rates.size() < 50) {
    return failed("only " + std::to_string(r.rates.size()) + " consecutive posed frame pairs (need >= 50)" + area_note(diagnostics));
  }
  ctx.progress({"align", "estimating time shift and rotation", -1});
  r.shift = estimate_shift(r.rates, r.gyro, s.max_shift_s);
  if (!r.shift.ok) return failed("camera and gyro do not overlap in time" + loss_suffix(obs.imu_columns));
  diagnostics[kImuSupportKey] = imu_support(obs.imu_columns, r.rates, r.gyro, r.shift.shift_s);
  if (auto st = enough_pairs(diagnostics[kImuSupportKey], "consecutive posed frame pairs"); !st.ok()) {
    return failed(st.error().message + loss_suffix(obs.imu_columns) + area_note(diagnostics));
  }
  r.rotation = estimate_rotation(r.rates, r.gyro, r.shift.shift_s);
  if (!r.rotation.ok) return failed("not enough overlapping camera/gyro samples for the rotation" + loss_suffix(obs.imu_columns) + area_note(diagnostics));
  return r;
}

std::string no_pose_suffix(const Observations& obs) { return ci::no_pose_note(obs.no_pose, "picture", "pictures"); }

std::string times_suffix(const Json& diagnostics) {
  std::string n = data::stream_times_note(diagnostics);
  if (!n.empty()) n[0] = 't';
  return n.empty() ? n : "; " + n;
}

Json mat_json(const cv::Matx33d& R) {
  return Json::array({Json::array({R(0, 0), R(0, 1), R(0, 2)}), Json::array({R(1, 0), R(1, 1), R(1, 2)}),
                      Json::array({R(2, 0), R(2, 1), R(2, 2)})});
}

AreaOfUse area_of_use(const model::InputBinding& in, const ci::CameraModel& cam, const Settings& s) {
  return area::area_of_use(in, cam.cx, cam.cy, s.intrinsics_area_px);
}

TargetPose target_pose(const ci::CameraModel& cam, const targets::TargetConfig& target, const std::vector<int>& ids,
                       const std::vector<std::array<double, 2>>& image_points, const AreaOfUse& area, double max_rms_px) {
  TargetPose out;
  for (std::size_t i = 0; i < ids.size(); ++i) {
    const cv::Point2f ip(static_cast<float>(image_points[i][0]), static_cast<float>(image_points[i][1]));
    if (area.source != "none" && std::hypot(ip.x - area.cx, ip.y - area.cy) > area.radius_px) {
      ++out.corners_beyond;
      continue;
    }
    const auto obj = targets::object_point(target, ids[i]);
    out.view.ids.push_back(ids[i]), out.view.image_points.push_back(ip);
    out.view.object_points.emplace_back(static_cast<float>(obj[0]), static_cast<float>(obj[1]), static_cast<float>(obj[2]));
  }
  if (out.view.ids.size() < 12) return out;
  out.outcome = TargetPose::Outcome::Unsolved;
  if (!ci::solve_pose(cam, out.view)) return out;
  out.outcome = TargetPose::Outcome::BadFit;
  if (!(ci::rms_error(cam, {out.view}, nullptr) <= max_rms_px)) return out;  // so that an error that is no number is refused
  out.outcome = TargetPose::Outcome::Posed;
  cv::Rodrigues(out.view.rvec, out.pose.R_ct);
  out.pose.p_tc = -(out.pose.R_ct.t() * out.view.tvec);
  return out;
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
  auto frames = std::move(frames_r).value();
  if (frames.size() < 20 || frames.front().timestamp_ns == 0) {
    return make_error("run.input", "camera stream needs >= 20 frames with absolute timestamps");
  }

  const auto timed = [&](const data::DatasetReader& reader, const std::string& dataset, const std::string& stream, const char* sensor) {
    data::StreamTimes t;
    if (s.own_times) t = reader.stream_times(stream);
    else data::time_by_arrival(t.clock, data::ByArrival::AsTheSettingAsks);
    Json j = data::to_json(t.clock);
    j.update({{"dataset_id", dataset}, {"stream", stream}, {"sensor", sensor}});
    diagnostics[kStreamTimesKey].push_back(std::move(j));
    return t;
  };
  timed(*cam_reader.value(), o.cam_dataset, o.cam_stream, "camera").apply(frames);

  // IMU times: axis -1 requests the time column.
  ctx.progress({"read", with_accel ? "reading gyroscope and accelerometer" : "reading gyroscope", -1});
  auto imu_reader = data::open_reader(imu_ds->record.reader, imu_ds->path);
  if (!imu_reader.ok()) return imu_reader.error();
  const std::vector<int> axes = with_accel ? std::vector<int>{-1, 0, 1, 2, 3, 4, 5} : std::vector<int>{-1, 0, 1, 2};
  auto g = imu_reader.value()->read_imu(o.imu_stream, axes);
  if (!g.ok()) return g.error();
  timed(*imu_reader.value(), o.imu_dataset, o.imu_stream, "IMU").apply(g.value());
  const auto& gc = g.value();
  MSCAL_TRY(check_imu(gc, "the camera"));
  for (std::size_t i = 0; i < gc.count; ++i) {
    ImuSample smp;
    smp.t = gc.columns[0][i];
    smp.gyro = {gc.columns[1][i], gc.columns[2][i], gc.columns[3][i]};
    if (with_accel) smp.accel = {gc.columns[4][i], gc.columns[5][i], gc.columns[6][i]};
    o.imu.push_back(smp);
    o.gyro_t.push_back(smp.t);
    o.gyro_w.push_back(smp.gyro);
  }
  o.imu_columns = gc;
  o.imu_columns.columns.clear();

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
  for (std::size_t k = 0; k < picked.size(); ++k) {
    const auto& d = batch.value().detections[k];
    if (d.ids.size() < 12) continue;
    ++views_detected;
    corners_detected += d.ids.size();
    auto found = target_pose(o.cam, o.target, d.ids, d.image_points, area, s.max_view_rms_px);
    corners_outside += found.corners_beyond;
    if (restrict) posed_without += target_pose(o.cam, o.target, d.ids, d.image_points, {}, s.max_view_rms_px).outcome == TargetPose::Outcome::Posed ? 1 : 0;
    views_excluded += found.outcome == TargetPose::Outcome::FewCorners ? 1 : 0;
    o.rejected_poses += found.outcome == TargetPose::Outcome::BadFit ? 1 : 0;
    o.no_pose += found.outcome == TargetPose::Outcome::Unsolved ? 1 : 0;
    if (found.outcome != TargetPose::Outcome::Posed) continue;
    ci::View& v = found.view;
    corners_used += v.ids.size();
    for (const auto& p : v.image_points) max_used = std::max(max_used, static_cast<double>(std::hypot(p.x - area.cx, p.y - area.cy)));
    PoseSample p = found.pose;
    p.t = static_cast<double>(frames[picked[k]].timestamp_ns - gc.origin_ns) * 1e-9;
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
      {"unit", "views"},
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
  if (const Json print = targets::print_record(o.target); !print.is_null()) diagnostics[targets::kPrintKey] = print;
  return o;
}

}  // namespace mscal::algorithms::camera_imu
