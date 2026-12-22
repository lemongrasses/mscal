// Research only (docs/evidence/camera_imu_methods.md): not part of mscal, not built by default, reads recordings only.
//   camimu_tool dump <dataset> <intrinsics.json> <target.json> <out.json> [threads]
//       the pose stage of camera_imu (observe) once; corners, poses, IMU samples and picture times to a file
//   camimu_tool solve <dump.json> <options.json>
//       camera_imu's own estimators on such a file, with variations; one JSON line on stdout
#include <cstdio>
#include <fstream>
#include <iostream>

#include <opencv2/calib3d.hpp>

#include "camera_imu/observations.hpp"
#include "camera_imu/vi_refine.hpp"

using namespace mscal;
using namespace mscal::algorithms;
using namespace mscal::algorithms::camera_imu;
namespace ci = mscal::algorithms::camera_intrinsics;

namespace {
Json load(const std::string& p) {
  std::ifstream f(p);
  if (!f) throw std::runtime_error("cannot read " + p);
  return Json::parse(f);
}
Json vec(const cv::Vec3d& v) { return {v[0], v[1], v[2]}; }
cv::Vec3d vec(const Json& j) { return {j[0].get<double>(), j[1].get<double>(), j[2].get<double>()}; }
Json mat(const cv::Matx33d& R) { return mat_json(R); }
cv::Matx33d mat(const Json& j) {
  cv::Matx33d R;
  for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) R(r, c) = j[r][c].get<double>();
  return R;
}

int dump(int argc, char** argv) {
  const fs::path ds = argv[2];
  model::Run run;
  run.sensors = {"cam", "imu"};
  model::InputBinding in;
  in.name = "intrinsics", in.source = "external";
  const Json intr = load(argv[3]);
  in.values = intr.contains("values") ? intr["values"] : intr;
  if (intr.contains("area_of_use")) in.area_of_use = intr["area_of_use"];
  run.inputs.push_back(in);
  run.settings = {{"target", load(argv[4])}, {"threads", argc > 6 ? std::atoi(argv[6]) : 8}};
  auto s = parse_settings(run.settings, "camimu_tool");
  if (!s.ok()) throw std::runtime_error(s.error().to_string());
  ResolvedDataset rd;
  rd.record.id = "ds", rd.record.reader = "euroc_asl", rd.path = ds;
  rd.record.streams = {{"cam0", "cam", "images"}, {"imu0", "imu", "imu"}};
  CancelToken cancel;
  RunContext ctx{run, {rd}, {}, [](const Progress&) {}, cancel};
  Json diag = Json::object();
  auto o = observe(ctx, s.value(), true, diag);
  if (!o.ok()) throw std::runtime_error(o.error().to_string());
  const auto& ob = o.value();
  Json j = {{"camera", ob.cam.to_json()}, {"frame_dt", ob.frame_dt}, {"diagnostics", diag}, {"poses", Json::array()}, {"imu", Json::array()}};
  // Times of all pictures on the same base, to know which were lost.
  auto reader = data::open_reader("euroc_asl", ds);
  auto frames = reader.value()->image_frames("cam0").value();
  auto g = reader.value()->read_imu("imu0", {-1});
  reader.value()->stream_times("cam0").apply(frames);
  auto gc = g.value();
  reader.value()->stream_times("imu0").apply(gc);
  for (const auto& f : frames) j["frame_t"].push_back(static_cast<double>(f.timestamp_ns - gc.origin_ns) * 1e-9);
  for (std::size_t k = 0; k < ob.poses.size(); ++k) {
    Json p = {{"t", ob.poses[k].t}, {"R_ct", mat(ob.poses[k].R_ct)}, {"p_tc", vec(ob.poses[k].p_tc)}, {"ids", ob.views[k].ids}};
    Json px = Json::array(), X = Json::array();
    for (const auto& q : ob.views[k].image_points) px.push_back({q.x, q.y});
    for (const auto& q : ob.views[k].object_points) X.push_back({q.x, q.y, q.z});
    p["px"] = px, p["X"] = X;
    j["poses"].push_back(std::move(p));
  }
  for (const auto& m : ob.imu) j["imu"].push_back({m.t, m.gyro[0], m.gyro[1], m.gyro[2], m.accel[0], m.accel[1], m.accel[2]});
  std::ofstream(argv[5]) << j.dump();
  std::printf("%zu pictures, %zu poses, %zu IMU samples -> %s\n", frames.size(), ob.poses.size(), ob.imu.size(), argv[5]);
  return 0;
}

int solve(char** argv) {
  const Json d = load(argv[2]), opt = load(argv[3]);
  auto cam_r = ci::CameraModel::from_json(d["camera"]);
  ci::CameraModel cam = cam_r.value();
  if (opt.contains("camera_scale_f")) cam.fx *= opt["camera_scale_f"].get<double>(), cam.fy *= opt["camera_scale_f"].get<double>();
  cam.cx += opt.value("camera_dcx", 0.0), cam.cy += opt.value("camera_dcy", 0.0);
  const bool repose = opt.contains("camera_scale_f") || opt.contains("camera_dcx") || opt.contains("camera_dcy");
  const std::size_t min_corners = opt.value("min_corners", 12);
  const double t_lo = opt.value("t_min", -1e300), t_hi = opt.value("t_max", 1e300);
  std::vector<PoseSample> poses;
  std::vector<ci::View> views;
  std::vector<double> tc;
  std::vector<cv::Matx33d> Rct;
  for (const auto& p : d["poses"]) {
    if (p["ids"].size() < min_corners || p["t"].get<double>() < t_lo || p["t"].get<double>() > t_hi) continue;
    PoseSample s;
    s.t = p["t"], s.R_ct = mat(p["R_ct"]), s.p_tc = vec(p["p_tc"]);
    ci::View v;
    for (std::size_t i = 0; i < p["ids"].size(); ++i) {
      v.ids.push_back(p["ids"][i]);
      v.image_points.emplace_back(p["px"][i][0].get<float>(), p["px"][i][1].get<float>());
      v.object_points.emplace_back(p["X"][i][0].get<float>(), p["X"][i][1].get<float>(), p["X"][i][2].get<float>());
    }
    if (repose) {
      if (!ci::solve_pose(cam, v)) continue;
      cv::Rodrigues(v.rvec, s.R_ct);
      s.p_tc = -(s.R_ct.t() * v.tvec);
    }
    poses.push_back(s), views.push_back(std::move(v)), tc.push_back(s.t), Rct.push_back(s.R_ct);
  }
  std::vector<ImuSample> imu;
  std::vector<double> gt;
  std::vector<cv::Vec3d> gw;
  for (const auto& m : d["imu"]) {
    imu.push_back({m[0].get<double>(), {m[1].get<double>(), m[2].get<double>(), m[3].get<double>()}, {m[4].get<double>(), m[5].get<double>(), m[6].get<double>()}});
    gt.push_back(imu.back().t), gw.push_back(imu.back().gyro);
  }
  Json out = {{"poses", poses.size()}};
  const GyroSeries gyro(gt, gw);
  const auto rates = camera_rates(tc, Rct, opt.value("max_gap_factor", 1.6) * d["frame_dt"].get<double>());
  const auto shift = estimate_shift(rates, gyro, 0.1);
  const auto rot = estimate_rotation(rates, gyro, shift.shift_s);
  if (!shift.ok || !rot.ok) {
    out["error"] = "no rotation";
    std::cout << out.dump() << "\n";
    return 0;
  }
  LeverArmParams lp, ls;
  lp.window_s = ls.window_s = opt.value("window_s", 0.5);
  ls.estimate_scale = true;
  const auto lever = estimate_lever_arm(poses, imu, rot.R_cam_imu, rot.gyro_bias, shift.shift_s, lp);
  const auto sc = estimate_lever_arm(poses, imu, rot.R_cam_imu, rot.gyro_bias, shift.shift_s, ls);
  out["linear"] = {{"R_ci", mat(rot.R_cam_imu)}, {"t_ci", vec(lever.t_ci)}, {"shift_s", shift.shift_s}, {"correlation", shift.peak},
                   {"pairs", rot.pairs}, {"inliers", rot.inliers}, {"residual_rad_s", rot.residual_rms}, {"excitation", vec(rot.excitation)},
                   {"gyro_bias", vec(rot.gyro_bias)}, {"accel_bias", vec(lever.accel_bias)}, {"gravity", cv::norm(lever.gravity_t)},
                   {"scale", sc.scale}, {"triples", lever.triples}, {"ok", lever.ok}};
  if (opt.contains("turns_deg")) {  // the lever arm with R_ci turned a little (camera axes), all else kept
    for (const auto& v : opt["turns_deg"]) {
      cv::Matx33d R;
      cv::Rodrigues(vec(v) * (CV_PI / 180), R);
      const auto l = estimate_lever_arm(poses, imu, R * rot.R_cam_imu, rot.gyro_bias, shift.shift_s, lp);
      out["turned"].push_back({{"t_ci", vec(l.t_ci)}, {"inliers", l.inliers}, {"ok", l.ok}});
    }
    out["linear"]["triples_kept"] = lever.inliers;
  }
  if (opt.value("refine", false) && lever.ok) {
    ViRefineInput in;
    in.cam = cam, in.poses = poses, in.views = views, in.imu = imu;
    in.R_ci = rot.R_cam_imu, in.t_ci = lever.t_ci, in.shift_s = shift.shift_s;
    in.gyro_bias = rot.gyro_bias, in.accel_bias = lever.accel_bias, in.gravity_t = lever.gravity_t;
    if (opt.contains("start")) {  // a start of the caller's choice
      const Json& st = opt["start"];
      if (st.contains("R_ci")) in.R_ci = mat(st["R_ci"]);
      if (st.contains("t_ci")) in.t_ci = vec(st["t_ci"]);
      if (st.contains("shift_s")) in.shift_s = st["shift_s"];
      if (st.contains("accel_bias")) in.accel_bias = vec(st["accel_bias"]);
    }
    ViRefineOptions vo;
    vo.max_gap_s = opt.value("max_gap_s", std::max(0.2, 4.0 * d["frame_dt"].get<double>()));
    vo.outer_iterations = opt.value("outer", 4);
    vo.huber_px = opt.value("huber_px", 1.0);
    vo.threads = opt.value("threads", 6);
    const auto r = refine_camera_imu(in, vo);
    out["refined"] = {{"ok", r.ok}, {"message", r.message}, {"R_ci", mat(r.R_ci)}, {"t_ci", vec(r.t_ci)}, {"shift_s", r.shift_s},
                      {"gyro_bias", vec(r.gyro_bias)}, {"accel_bias", vec(r.accel_bias)}, {"gravity", cv::norm(r.gravity_t)},
                      {"rms_px", r.reprojection_rms_px}, {"sigma_px", r.sigma_px}, {"gyro_factor", r.gyro_factor},
                      {"accel_factor", r.accel_factor}, {"links", r.imu_links}, {"shift_steps_ms", r.shift_steps_ms}, {"seconds", r.seconds}};
  }
  std::cout << out.dump() << "\n";
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    const std::string c = argc > 1 ? argv[1] : "";
    if (c == "dump" && argc >= 6) return dump(argc, argv);
    if (c == "solve" && argc == 4) return solve(argv);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
  std::fprintf(stderr, "usage: see the head of camimu_tool.cpp\n");
  return 2;
}
