#include "observations.hpp"

#include <algorithm>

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
    const std::string refine = j.value("refine", std::string("none"));
    if (refine != "none" && refine != "ceres") return make_error("settings.invalid", "refine must be none or ceres");
    s.refine_ceres = refine == "ceres";
  } catch (const std::exception& e) {
    return make_error("settings.invalid", e.what());
  }
  if (!(s.max_shift_s > 0 && s.max_shift_s <= 1.0)) return make_error("settings.invalid", "max_shift_s must be in (0, 1]");
  if (!(s.window_s >= 0.1 && s.window_s <= 5.0)) return make_error("settings.invalid", "window_s must be in [0.1, 5]");
  return s;
}

Json mat_json(const cv::Matx33d& R) {
  return Json::array({Json::array({R(0, 0), R(0, 1), R(0, 2)}), Json::array({R(1, 0), R(1, 1), R(1, 2)}),
                      Json::array({R(2, 0), R(2, 1), R(2, 2)})});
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
  for (std::size_t k = 0; k < picked.size(); ++k) {
    const auto& d = batch.value().detections[k];
    if (d.ids.size() < 12) continue;
    ci::View v;
    v.ids = d.ids;
    for (std::size_t i = 0; i < d.ids.size(); ++i) {
      v.image_points.emplace_back(static_cast<float>(d.image_points[i][0]), static_cast<float>(d.image_points[i][1]));
      const auto obj = targets::object_point(o.target, d.ids[i]);
      v.object_points.emplace_back(static_cast<float>(obj[0]), static_cast<float>(obj[1]), static_cast<float>(obj[2]));
    }
    if (!ci::solve_pose(o.cam, v)) continue;
    if (ci::rms_error(o.cam, {v}, nullptr) > s.max_view_rms_px) {
      ++o.rejected_poses;
      continue;
    }
    cv::Matx33d R;
    cv::Rodrigues(v.rvec, R);
    PoseSample p;
    p.t = static_cast<double>(frames[picked[k]].timestamp_ns - gc.origin_ns) * 1e-9;
    p.R_ct = R;
    p.p_tc = -(R.t() * v.tvec);
    o.poses.push_back(p);
    o.views.push_back(std::move(v));
  }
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
