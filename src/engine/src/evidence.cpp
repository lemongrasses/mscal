#include "mscal/engine/evidence.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <map>
#include <sstream>

#include <opencv2/calib3d.hpp>

#include "camera_intrinsics/board_shape.hpp"
#include "camera_intrinsics/camera_intrinsics.hpp"  // camera model, views, projection (private)
#include "mscal/core/fs.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/engine/capture.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/workflow.hpp"
#include "mscal/targets/target.hpp"

namespace mscal::engine {
namespace {

using model::Json;
using Level = QualityHint::Level;

std::string fmt(double v, int prec = 3) {
  char b[64];
  std::snprintf(b, sizeof(b), "%.*f", prec, v);
  return b;
}

std::string fmt_g(double v) {
  char b[64];
  std::snprintf(b, sizeof(b), "%.3g", v);
  return b;
}

double num(const Json& j, const char* key, double fallback = std::nan("")) {
  return j.is_object() && j.contains(key) && j[key].is_number() ? j[key].get<double>() : fallback;
}

// Columns of a numeric CSV with a header line (non-numeric cells read as NaN).
std::map<std::string, std::vector<double>> read_csv(const fs::path& p) {
  std::map<std::string, std::vector<double>> cols;
  auto text = read_file(p);
  if (!text.ok()) return cols;
  std::istringstream in(text.value());
  std::string line;
  std::vector<std::string> names;
  if (!std::getline(in, line)) return cols;
  std::istringstream h(line);
  for (std::string c; std::getline(h, c, ',');) names.push_back(c);
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    std::istringstream r(line);
    std::size_t i = 0;
    for (std::string c; std::getline(r, c, ',') && i < names.size(); ++i) {
      char* end = nullptr;
      const double v = std::strtod(c.c_str(), &end);
      cols[names[i]].push_back(end == c.c_str() ? std::nan("") : v);
    }
  }
  return cols;
}

// Roll, pitch, yaw [deg] of a rotation matrix given as 3x3 JSON (Z-Y-X convention).
std::array<double, 3> rpy_deg(const Json& R) {
  const double r20 = R[2][0].get<double>(), r21 = R[2][1].get<double>(), r22 = R[2][2].get<double>();
  const double r10 = R[1][0].get<double>(), r00 = R[0][0].get<double>();
  constexpr double kDeg = 180.0 / M_PI;
  return {std::atan2(r21, r22) * kDeg, std::asin(std::clamp(-r20, -1.0, 1.0)) * kDeg, std::atan2(r10, r00) * kDeg};
}

std::string vec_mm(const Json& t) {
  if (!t.is_array() || t.size() != 3) return "not estimated";  // a rotation-only result holds null
  return fmt(t[0].get<double>() * 1e3, 1) + ", " + fmt(t[1].get<double>() * 1e3, 1) + ", " + fmt(t[2].get<double>() * 1e3, 1) +
         " mm  (|t| " + fmt(std::sqrt(std::pow(t[0].get<double>(), 2) + std::pow(t[1].get<double>(), 2) +
                                        std::pow(t[2].get<double>(), 2)) * 1e3, 1) + " mm)";
}

std::string rpy_text(const Json& R) {
  const auto a = rpy_deg(R);
  return "roll " + fmt(a[0], 2) + "°, pitch " + fmt(a[1], 2) + "°, yaw " + fmt(a[2], 2) + "°";
}

// Advice per check id when that check did not pass, for each kind (what to change in the recording).
const std::map<std::string, std::map<std::string, std::string>>& advice() {
  static const std::map<std::string, std::map<std::string, std::string>> a = {
      {"camera_intrinsics",
       {{"result_valid", "The solution is not a camera (values that are not finite, or a principal point outside the image): check the "
                         "target's type and size, and record more varied views."},
        {"min_views", "Too few usable views: record more frames with the whole target visible and sharp."},
        {"independent_frames", "Too few distinct images: several boards in one image count as one frame. Record the target "
                               "(or move the camera) over many frames."},
        {"pose_diversity", "The target was hardly tilted: tilt it (or the camera) by 20-40 degrees in different directions."},
        {"radial_coverage", "The target did not reach the outer part of the image in two separate holds, so the distortion there is a guess (it can be "
                            "off by tens of pixels). Record views with the target near the image edges and corners (tilted for a "
                            "fisheye), or, if only the central part of the image is used, declare that radius as the task's "
                            "radial_coverage threshold (the result is then validated only within it)."},
        {"distortion_monotonic", "The distortion model folds back inside the area of use: pixels there cannot be mapped to rays. "
                                 "Record views with the target near the edges and corners, or use the other camera model / "
                                 "without k3."},
        {"extrapolation_ratio", "The distortion is used far beyond the observed corners: record the target closer to the image "
                                "corners."},
        {"rms_px", "The reprojection error is high: check focus and motion blur, the target dimensions, or try another camera model."},
        {"holdout_rms_px", "Held-out frames do not fit: the result does not generalise. Cover the image more evenly and drop blurred frames."},
        {"coverage_fraction", "The corners do not reach large parts of the image: move the target into the corners and along the edges."},
        {"max_view_rms_px", "A single view fits badly: look at the worst views (blur, partly detected target)."},
        {"focal_std_ratio", "The focal length is poorly determined: add strongly tilted views and near and far views."},
        {"aspect_ratio_deviation", "fx and fy differ by more than expected: check the target size settings."}}},
      {"imu_noise",
       {{"duration_s", "The recording is too short for the Allan fits: record 2 h or more with the IMU at rest."},
        {"rate_jitter", "IMU timestamps are irregular (dropped or bunched samples): check the driver and the recording."},
        {"white_noise_fit", "No white-noise slope was found: make sure the IMU was static and the recording long enough."},
        {"split_consistency", "The two halves of the recording disagree: temperature drift or a disturbance during the recording."},
        {"static_gravity_deviation", "The accelerometer magnitude is far from g: the IMU moved, or units/scale are wrong."}}},
      {"camera_imu",
       {{"rotational_excitation", "Too little rotation: rotate the rig about every axis (roll, pitch and yaw)."},
        {"correlation_peak", "Camera and gyro rates correlate weakly: check timestamps, target detection, and that the rig rotates."},
        {"residual_rms", "Rate residuals are high: motion blur or timestamp jitter; use a shorter exposure."},
        {"translation_std", "The lever arm is poorly determined: add translations along every axis with quick direction changes."},
        {"gravity_magnitude", "The estimated gravity is off: too little motion variety, or IMU scale/units wrong."},
        {"trajectory_scale", "The camera trajectory scale disagrees with the IMU: check the target size."},
        {"segment_rotation_diff", "The two halves of the recording give different rotations: excite every axis in both halves."},
        {"segment_timeshift_diff", "The two halves give different time shifts: unstable timestamps or too little motion in one half."},
        {"segment_translation_diff", "The two halves give different lever arms: more translation in both halves."},
        {"accel_residual_rms", "Accelerometer residuals are high: vibration or motion blur."},
        {"timeshift_margin", "The time shift is close to the search limit: widen max_shift_s."},
        {"imu_support", "The IMU data has gaps over more than half of the motion: check the IMU's connection and driver and what else "
                        "keeps the computer busy, then record again."},
        {"lever_arm_support", "IMU gaps come so often that little unbroken motion is left for the lever arm: remove their cause (connection, "
                              "driver, a busy computer) and record again, or record longer."},
        {"inlier_fraction", "Many frame pairs were left out as outliers: motion blur, wrong detections or uneven timestamps; use a "
                            "shorter exposure."},
        {"refined_reprojection_rms", "The refined reprojection error is high: blurred frames or wrong intrinsics."}}},
      {"lidar_camera",
       {{"board_planes", "Fewer than 3 boards were found by both sensors: place more boards, fully visible to camera and LiDAR."},
        {"normal_diversity", "The boards face the same way: turn them to different orientations."},
        {"residual_rms", "LiDAR points lie far from the board planes: check board association, motion during the recording, the prior."},
        {"leave_one_board_out", "The result depends on single boards: add boards or check the one that stands out."},
        {"distance_scale", "Camera and LiDAR distances disagree in scale: check the board square size and the LiDAR range scale."},
        {"normal_agreement", "Board normals from camera and LiDAR disagree: check the intrinsics and the board detection."},
        {"board_coverage", "The boards cover little of the image: spread them over the field of view."},
        {"translation_std", "The translation is poorly determined: add boards at different distances, including near ones."},
        {"board_outline", "The LiDAR extent of the boards does not match their corners: possible in-plane offset."}}},
      {"lidar_imu",
       {{"rotational_excitation", "Too little rotation: rotate the rig about every axis."},
        {"angular_acceleration_excitation", "Too little change in rotation rate: vary the rotation speed (start, stop, reverse)."},
        {"correlation_peak", "LiDAR and gyro rates correlate weakly: check timestamps and the LiDAR odometry."},
        {"residual_rms", "Rate residuals are high: LiDAR odometry noise or timestamp jitter."},
        {"odometry_failed_pairs", "LiDAR odometry failed on many scan pairs: move slower, or record in a more structured place."},
        {"gyro_turning_share", "The LiDAR's turning and the gyro's differ: one of the two is wrong, most often the LiDAR's path. Compare with another recording, turned more slowly."},
        {"gyro_largest_step", "From one scan to the next the LiDAR's turn and the gyro's differ: the LiDAR's path lost its way there, or the LiDAR moved in its mount."},
        {"gyro_drift", "The LiDAR's path slowly turns away from what the gyro says, as in a wide open place: record nearer to walls."},
        {"gravity_magnitude", "The estimated gravity is off: more varied motion, or IMU scale/units wrong."},
        {"trajectory_scale", "The LiDAR trajectory scale disagrees with the IMU (known issue KI-4 on real data)."},
        {"segment_rotation_diff", "The two halves give different rotations: excite every axis in both halves."},
        {"segment_timeshift_diff", "The two halves give different time shifts."},
        {"segment_translation_diff", "The two halves give different lever arms: more translation in both halves."},
        {"translation_std", "The lever arm is poorly determined: add translations along every axis."},
        {"imu_support", "The IMU data has gaps over more than half of the motion: check the IMU's connection and driver and what else "
                        "keeps the computer busy, then record again."},
        {"lever_arm_support", "IMU gaps come so often that little unbroken motion is left for the lever arm: remove their cause (connection, "
                              "driver, a busy computer) and record again, or record longer."},
        {"accel_residual_rms", "Accelerometer residuals are high: vibration, or errors of the LiDAR odometry."},
        {"timeshift_margin", "The time shift is close to the search limit: widen max_shift_s."}}},
  };
  return a;
}

// The same in one plain sentence, for the simple page. A check with "/too_short" or "/far_too_low" behind it: what is said when that is so
// (AdviceFacts).
const std::map<std::string, std::map<std::string, std::string>>& brief_advice() {
  static const std::map<std::string, std::map<std::string, std::string>> a = {
      {"camera_intrinsics",
       {{"result_valid", "No usable camera came out: check the board's type and size in Settings and collect again."},
        {"min_views", "Collect more pictures of the board."},
        {"independent_frames", "Collect more pictures of the board in different places."},
        {"pose_diversity", "Tilt the board more, in every direction: the pictures show it too flat to the camera."},
        {"radial_coverage", "Bring the board right into the corners and edges of the picture."},
        {"coverage_fraction", "Move the board over more of the picture."},
        {"distortion_monotonic", "Bring the board right into the corners of the picture."},
        {"rms_px", "The corners do not fit well: check the board size in Settings, keep the board flat and hold it still."},
        {"holdout_rms_px", "Some pictures do not fit the rest: hold the board still and keep it flat."},
        {"max_view_rms_px", "One picture fits badly: hold the board still and keep it flat."}}},
      {"camera_imu",
       {{"rotational_excitation", "Turn the rig more, about every axis."},
        {"correlation_peak", "Camera and IMU do not show the same motion well enough. Keep the whole board in the picture all the time: turn less far, or step back."},
        {"correlation_peak/far_too_low", "Camera and IMU do not show the same motion well enough. Keep the whole board in the picture all the time: turn less far, or step back. Far too low: check that both are on the same rig."},
        {"residual_rms", "Camera and IMU motion do not match well: check the IMU's timestamps and use a fixed, short exposure."},
        {"gravity_magnitude", "The IMU's acceleration does not fit: check its timestamps and move the rig smoothly."},
        {"trajectory_scale", "Move the rig more along every axis as well as turning it."},
        {"segment_rotation_diff", "The two halves of the recording disagree: check the IMU's timestamps."},
        {"segment_rotation_diff/too_short", "The two halves of the recording disagree: check the IMU's timestamps and record longer."},
        {"segment_timeshift_diff", "The time offset changed during the recording: check the IMU's timestamps."},
        {"segment_translation_diff", "Move the rig more along every axis as well as turning it."},
        {"segment_translation_diff/too_short", "Move the rig more along every axis as well as turning it, and record longer."},
        {"translation_std", "Move the rig more along every axis as well as turning it."},
        {"accel_residual_rms", "The IMU's acceleration does not fit the camera's motion: move smoothly and check the IMU's timestamps."},
        {"imu_support", "The IMU's data broke off again and again: check its cable and driver, close other programs and collect again."},
        {"lever_arm_support", "The IMU's data broke off often: check its cable and driver, then collect again."},
        {"inlier_fraction", "Many pictures do not fit: keep the board sharp and in view, and turn more smoothly."},
        {"refined_reprojection_rms", "The pictures do not fit the camera's calibration: keep the board sharp, or calibrate the camera again."},
        {"timeshift_margin", "The camera and IMU clocks are too far apart: check the IMU's timestamps."}}},
  };
  return a;
}

struct Ctx {
  Engine& engine;
  const model::Run& run;
  fs::path run_dir;
  const model::Validation* validation = nullptr;
  ResultEvidence& ev;

  const model::CheckResult* check(const std::string& id) const {
    if (!validation) return nullptr;
    for (const auto& c : validation->checks) {
      if (c.id == id) return &c;
    }
    return nullptr;
  }
  double threshold(const std::string& id, double fallback) const {
    const auto* c = check(id);
    return c && c->threshold.is_number() ? c->threshold.get<double>() : fallback;
  }
  fs::path artifact(const std::string& name) const { return run_dir / "artifacts" / name; }
  bool has(const std::string& name) {
    if (fs::exists(artifact(name))) return true;
    ev.missing.push_back(name + " (not written by this run)");
    return false;
  }
  fs::path dataset_root(std::size_t i = 0) const {
    if (i >= run.datasets.size()) return {};
    auto d = engine.store().dataset(run.datasets[i].dataset_id);
    if (!d.ok()) return {};
    const fs::path p(d.value().path);
    return p.is_absolute() ? p : engine.store().root() / p;
  }
  void hint(Level l, std::string text) { ev.hints.push_back({l, std::move(text)}); }
};

// ---------------------------------------------------------------- camera intrinsics

void camera_intrinsics(Ctx& c) {
  const Json& r = c.run.result;
  const Json& d = c.run.diagnostics;
  auto cam_r = algorithms::camera_intrinsics::CameraModel::from_json(r);
  if (!cam_r.ok()) return;
  const auto& cam = cam_r.value();
  c.ev.summary = {{"Model", cam.model + "  " + std::to_string(cam.width) + "×" + std::to_string(cam.height)},
                  {"fx, fy", fmt(cam.fx, 2) + ", " + fmt(cam.fy, 2) + " px"},
                  {"cx, cy", fmt(cam.cx, 2) + ", " + fmt(cam.cy, 2) + " px"},
                  {"Distortion", [&] {
                     std::string s = r["distortion"].value("model", "") + " [";
                     for (std::size_t i = 0; i < cam.dist.size(); ++i) s += (i ? ", " : "") + fmt_g(cam.dist[i]);
                     return s + "]";
                   }()},
                  {"Reprojection RMS", fmt(num(r, "rms_reprojection_px"), 3) + " px"},
                  {"Views", fmt(num(d, "views_calibration", 0), 0) + " calibration, " + fmt(num(d, "views_holdout", 0), 0) +
                                " held out, " + fmt(num(d, "views_rejected", 0), 0) + " rejected"}};
  if (const auto by_hand = chosen_by_hand(c.run.settings); !by_hand.empty()) c.ev.summary.push_back({"Pictures chosen by hand", by_hand});

  std::vector<algorithms::camera_intrinsics::View> calib, holdout;
  if (c.has("calibration_views.json")) {
    auto j = read_file(c.artifact("calibration_views.json"));
    if (j.ok()) {
      auto v = algorithms::camera_intrinsics::views_from_json(Json::parse(j.value(), nullptr, false));
      if (v.ok()) calib = v.value();
    }
  }
  if (fs::exists(c.artifact("holdout_views.json"))) {
    auto j = read_file(c.artifact("holdout_views.json"));
    if (j.ok()) {
      auto v = algorithms::camera_intrinsics::views_from_json(Json::parse(j.value(), nullptr, false));
      if (v.ok()) holdout = v.value();
    }
  }
  const fs::path root = c.dataset_root();
  PlotSeries res{PlotSeries::Style::Points, "calibration corners", {}, {}, "#1a73e8"};
  PlotSeries cov_c{PlotSeries::Style::Points, "calibration views", {}, {}, "#1a73e8"};
  PlotSeries cov_h{PlotSeries::Style::Points, "held-out views", {}, {}, "#e8710a"};
  PlotSeries radial{PlotSeries::Style::Points, "corner error", {}, {}, "#9aa0a6"};
  PlotSeries bars_c{PlotSeries::Style::Bars, "calibration views", {}, {}, "#1a73e8"};
  PlotSeries bars_h{PlotSeries::Style::Bars, "held-out views", {}, {}, "#e8710a"};
  std::vector<double> rms_c;
  double max_tilt = 0;
  auto add_view = [&](algorithms::camera_intrinsics::View v, bool is_holdout) {
    if (is_holdout && !algorithms::camera_intrinsics::solve_pose(cam, v)) return;
    if (!v.has_pose) return;
    const auto proj = algorithms::camera_intrinsics::project(cam, v.object_points, v.rvec, v.tvec);
    ViewOverlay o;
    o.name = v.image;
    o.image_path = (root / v.image).string();
    o.holdout = is_holdout;
    double ss = 0;
    for (std::size_t i = 0; i < proj.size() && i < v.image_points.size(); ++i) {
      const double dx = proj[i].x - v.image_points[i].x, dy = proj[i].y - v.image_points[i].y;
      ss += dx * dx + dy * dy;
      o.detected.push_back({v.image_points[i].x, v.image_points[i].y});
      o.reprojected.push_back({proj[i].x, proj[i].y});
      (is_holdout ? cov_h : cov_c).x.push_back(v.image_points[i].x);
      (is_holdout ? cov_h : cov_c).y.push_back(v.image_points[i].y);
      if (!is_holdout) {
        res.x.push_back(dx);
        res.y.push_back(dy);
        radial.x.push_back(std::hypot(v.image_points[i].x - cam.cx, v.image_points[i].y - cam.cy));
        radial.y.push_back(std::hypot(dx, dy));
      }
    }
    o.rms_px = proj.empty() ? 0 : std::sqrt(ss / static_cast<double>(proj.size()));
    auto& bars = is_holdout ? bars_h : bars_c;
    bars.x.push_back(static_cast<double>(bars_c.x.size() + bars_h.x.size() + 1));
    bars.y.push_back(o.rms_px);
    if (!is_holdout) {
      rms_c.push_back(o.rms_px);
      cv::Matx33d R;
      cv::Rodrigues(v.rvec, R);
      max_tilt = std::max(max_tilt, std::acos(std::min(1.0, std::abs(R(2, 2)))) * 180.0 / M_PI);
    }
    c.ev.views.push_back(std::move(o));
  };
  for (const auto& v : calib) add_view(v, false);
  for (const auto& v : holdout) add_view(v, true);
  std::sort(c.ev.views.begin(), c.ev.views.end(), [](const ViewOverlay& a, const ViewOverlay& b) { return a.rms_px > b.rms_px; });

  const double rms = num(r, "rms_reprojection_px");
  if (!res.x.empty()) {
    Plot p;
    p.title = "Reprojection residuals (calibration views)";
    p.x_label = "dx [px]";
    p.y_label = "dy [px]";
    p.equal_aspect = true;
    p.series = {res};
    p.lines = {{false, 0, ""}, {true, 0, ""}};
    p.caption = "Each dot is one corner: reprojected minus detected. A round, centred cloud is good; a shape or offset "
                "points to a model or detection problem.";
    c.ev.plots.push_back(p);
  }
  if (!bars_c.x.empty()) {
    Plot p;
    p.title = "Error per view";
    p.x_label = "view";
    p.y_label = "RMS [px]";
    p.series = {bars_c, bars_h};
    p.lines = {{false, c.threshold("max_view_rms_px", 2.0), "single-view limit"}};
    p.caption = "Views far above the others are usually blurred or partly detected; inspect them in Views.";
    c.ev.plots.push_back(p);
  }
  if (!cov_c.x.empty()) {
    Plot p;
    p.title = "Where the corners are in the image";
    p.x_label = "x [px]";
    p.y_label = "y [px]";
    p.equal_aspect = true;
    p.y_down = true;
    p.has_frame = true;
    p.frame = {0, 0, static_cast<double>(cam.width), static_cast<double>(cam.height)};
    p.series = {cov_c, cov_h};
    p.caption = "Empty regions (often corners and edges) are where distortion is extrapolated, not measured.";
    c.ev.plots.push_back(p);
  }
  // Error against distance from the principal point, with the mean per distance bin.
  double inner = 0, outer = 0;
  if (radial.x.size() > 20) {
    const double rmax = *std::max_element(radial.x.begin(), radial.x.end());
    constexpr int kBins = 10;
    std::vector<double> sum(kBins, 0), cnt(kBins, 0);
    double in_s = 0, in_n = 0, out_s = 0, out_n = 0;
    for (std::size_t i = 0; i < radial.x.size(); ++i) {
      const int b = std::min(kBins - 1, static_cast<int>(radial.x[i] / rmax * kBins));
      sum[static_cast<std::size_t>(b)] += radial.y[i];
      cnt[static_cast<std::size_t>(b)] += 1;
      if (radial.x[i] < 0.5 * rmax) in_s += radial.y[i], in_n += 1;
      if (radial.x[i] > 0.8 * rmax) out_s += radial.y[i], out_n += 1;
    }
    PlotSeries mean{PlotSeries::Style::Line, "mean per distance", {}, {}, "#d93025"};
    for (int b = 0; b < kBins; ++b) {
      if (cnt[static_cast<std::size_t>(b)] < 3) continue;
      mean.x.push_back((b + 0.5) * rmax / kBins);
      mean.y.push_back(sum[static_cast<std::size_t>(b)] / cnt[static_cast<std::size_t>(b)]);
    }
    inner = in_n > 0 ? in_s / in_n : 0;
    outer = out_n > 0 ? out_s / out_n : 0;
    Plot p;
    p.title = "Corner error against distance from the image centre";
    p.x_label = "distance from (cx, cy) [px]";
    p.y_label = "|residual| [px]";
    p.series = {radial, mean};
    p.caption = "A mean that rises towards the edges means the distortion model does not fit the lens there.";
    c.ev.plots.push_back(p);
  }

  // Quality hints specific to intrinsics.
  if (std::isfinite(rms)) {
    if (rms <= 0.5) c.hint(Level::Good, "Reprojection RMS " + fmt(rms, 2) + " px: good.");
    else if (rms <= c.threshold("rms_px", 1.0)) c.hint(Level::Info, "Reprojection RMS " + fmt(rms, 2) + " px: acceptable.");
    else c.hint(Level::Problem, "Reprojection RMS " + fmt(rms, 2) + " px is above the limit.");
  }
  const double coverage = num(d, "coverage_fraction");
  if (std::isfinite(coverage)) {
    if (coverage < 0.6) {
      c.hint(Level::Warning, "The corners reach " + fmt(coverage * 100, 0) +
                                 " % of the image (8×6 grid): add frames with the target in the empty corners and edges.");
    } else {
      c.hint(Level::Good, "The corners reach " + fmt(coverage * 100, 0) + " % of the image.");
    }
  }
  if (outer > 0 && inner > 0 && outer > 1.5 * inner && outer > 0.3) {
    c.hint(Level::Warning, "Errors grow towards the image edges (" + fmt(outer, 2) + " px vs " + fmt(inner, 2) +
                               " px near the centre): the distortion is not fully modelled there. Try estimate_k3, or "
                               "pinhole-equi for a wide-angle lens, and cover the edges.");
  }
  if (!rms_c.empty()) {
    if (max_tilt < 25.0) {
      c.hint(Level::Warning, "The target is never tilted more than " + fmt(max_tilt, 0) +
                                 "° from facing the camera: tilt it more (about 30-45°) so focal length and distortion separate.");
    }
    std::vector<double> sorted = rms_c;
    std::sort(sorted.begin(), sorted.end());
    const double med = sorted[sorted.size() / 2];
    if (!c.ev.views.empty() && !c.ev.views.front().holdout && c.ev.views.front().rms_px > std::max(1.0, 3.0 * med)) {
      c.hint(Level::Info, "View " + c.ev.views.front().name + " fits much worse than the others (" +
                              fmt(c.ev.views.front().rms_px, 2) + " px vs median " + fmt(med, 2) +
                              " px): likely blurred or a wrong detection; see Views.");
    }
    if (rms_c.size() < 20) c.hint(Level::Warning, std::to_string(rms_c.size()) + " views used: 20 or more give a steadier result.");
  }
  if (const auto* h = c.check("holdout_rms_px"); h && h->value.is_number() && std::isfinite(rms) &&
                                                 h->value.get<double>() > 1.5 * rms && h->value.get<double>() > 0.3) {
    c.hint(Level::Warning, "Held-out frames fit worse than the calibration frames (" + fmt(h->value.get<double>(), 2) +
                               " px vs " + fmt(rms, 2) + " px): the result may be tuned to its own frames; add more varied views.");
  }
  for (const char* img : {"worst_view.png", "coverage.png", "residuals.png"}) {
    if (fs::exists(c.artifact(img))) c.ev.images.emplace_back(img, c.artifact(img).string());
  }
}

// ---------------------------------------------------------------- IMU noise

void imu_noise(Ctx& c) {
  const Json& r = c.run.result;
  const Json& data = r.value("data", Json::object());
  const double duration = num(data, "duration_s");
  c.ev.summary = {{"Recording", fmt(duration / 60.0, 1) + " min at " + fmt(num(data, "sample_rate_hz"), 1) + " Hz"}};
  if (r.contains("kalibr")) {
    const Json& k = r["kalibr"];
    c.ev.summary.push_back({"Gyro noise density / random walk", fmt_g(num(k, "gyroscope_noise_density")) + " rad/s/√Hz, " +
                                                                    fmt_g(num(k, "gyroscope_random_walk")) + " rad/s²/√Hz"});
    c.ev.summary.push_back({"Accel noise density / random walk", fmt_g(num(k, "accelerometer_noise_density")) + " m/s²/√Hz, " +
                                                                     fmt_g(num(k, "accelerometer_random_walk")) + " m/s³/√Hz"});
    c.ev.summary.push_back({"Kalibr values", "maximum over axes, not inflated"});
  }
  // Separate quality of white noise and random walk (validator 1.1): random walk is only shown as
  // reliable with positive evidence on every axis.
  if (c.validation && c.validation->data.contains("quality")) {
    const Json& q = c.validation->data["quality"];
    auto line = [](const Json& part, const char* yes, const char* no) {
      std::string s = part.value("reliable", false) ? yes : no;
      const auto reasons = part.value("reasons", Json::array());
      for (std::size_t i = 0; i < reasons.size(); ++i) s += (i ? "; " : " — ") + reasons[i].get<std::string>();
      return s;
    };
    c.ev.summary.push_back({"White noise (N)", line(q.value("white_noise", Json::object()), "reliable", "not reliable")});
    c.ev.summary.push_back({"Random walk (K)", line(q.value("random_walk", Json::object()), "reliable",
                                                   "NOT ESTABLISHED: do not use K as a measured value")});
  } else {
    c.ev.summary.push_back({"Random walk (K)", "not assessed (no validation by validator 1.1 or later)"});
  }
  EvidenceTable t{"Allan fits per axis", {"Axis", "N (white noise)", "K (rate random walk)", "B (bias instability)", "τ_B [s]"}, {}};
  for (const char* sensor : {"gyro", "accel"}) {
    if (!r.contains(sensor)) continue;
    for (const char* a : {"x", "y", "z"}) {
      const Json& ax = r[sensor]["axes"].value(a, Json::object());
      auto cell = [&](const char* key) { return std::isfinite(num(ax, key)) ? fmt_g(num(ax, key)) : std::string("—"); };
      t.rows.push_back({std::string(sensor) + " " + a, cell("N"), cell("K"), cell("B"), cell("tau_B_s")});
    }
  }
  c.ev.tables.push_back(t);
  if (c.has("allan_curves.csv")) {
    const auto cols = read_csv(c.artifact("allan_curves.csv"));
    const auto tau = cols.count("tau_s") ? cols.at("tau_s") : std::vector<double>{};
    const char* colors[3] = {"#d93025", "#188038", "#1a73e8"};
    for (const char* sensor : {"gyro", "accel"}) {
      Plot p;
      p.title = std::string(sensor == std::string("gyro") ? "Gyroscope" : "Accelerometer") + " Allan deviation";
      p.x_label = "τ [s]";
      p.y_label = sensor == std::string("gyro") ? "σ(τ) [rad/s]" : "σ(τ) [m/s²]";
      p.log_x = p.log_y = true;
      for (int a = 0; a < 3; ++a) {
        const std::string axis = std::string("xyz").substr(static_cast<std::size_t>(a), 1);
        const std::string col = std::string(sensor) + "_" + axis + "_adev";
        if (!cols.count(col)) continue;
        p.series.push_back({PlotSeries::Style::Line, axis, tau, cols.at(col), colors[a]});
        // Fitted white-noise asymptote: sigma = N / sqrt(tau).
        const double n = r.contains(sensor) ? num(r[sensor]["axes"].value(axis, Json::object()), "N") : std::nan("");
        if (std::isfinite(n) && !tau.empty()) {
          PlotSeries fit{PlotSeries::Style::Line, axis + " N fit", {}, {}, colors[a], true};
          for (double x : {tau.front(), tau.back()}) {
            fit.x.push_back(x);
            fit.y.push_back(n / std::sqrt(x));
          }
          p.series.push_back(fit);
        }
      }
      p.caption = "Solid: measured; dashed: white noise N/√τ. The curve should fall with slope −½ at short τ, flatten "
                  "(bias instability) and may rise again (rate random walk).";
      if (!p.series.empty()) c.ev.plots.push_back(p);
    }
  }
  if (std::isfinite(duration)) {
    const double need = c.threshold("duration_s", 7200);
    if (duration < need) {
      if (!c.validation)  // a failed duration check brings its own advice
        c.hint(Level::Problem, "The recording is " + fmt(duration / 60, 0) + " min; the Allan fits need " + fmt(need / 60, 0) +
                                 " min or more at rest. Rate random walk and bias instability are not reliable.");
    } else {
      c.hint(Level::Good, "Recording length " + fmt(duration / 3600, 1) + " h.");
    }
  }
  if (const auto* g = c.check("static_gravity_deviation"); g && g->status == model::CheckStatus::Failed) {
    c.hint(Level::Problem, "The accelerometer magnitude is not constant g: the IMU was not at rest. Allan variance needs a "
                           "static recording.");
  }
  if (c.run.diagnostics.contains("fits_found")) {
    std::vector<std::string> no_k;
    for (auto it = c.run.diagnostics["fits_found"].begin(); it != c.run.diagnostics["fits_found"].end(); ++it) {
      if (!it.value().value("K", true)) no_k.push_back(it.key());
    }
    if (!no_k.empty()) {
      std::string axes;
      for (const auto& a : no_k) axes += (axes.empty() ? "" : ", ") + a;
      c.hint(Level::Info, "No rate-random-walk slope for " + axes + ": a longer recording shows it.");
    }
  }
  if (fs::exists(c.artifact("allan_plot.png"))) c.ev.images.emplace_back("allan_plot.png", c.artifact("allan_plot.png").string());
}

// ---------------------------------------------------------------- motion-based extrinsics (camera-IMU, LiDAR-IMU)

void motion_common(Ctx& c, const char* T_key, const char* shift_key, const char* other) {
  const Json& r = c.run.result;
  const Json& d = c.run.diagnostics;
  if (r.contains(T_key)) {
    c.ev.summary.push_back({std::string("Rotation (") + T_key + ")", rpy_text(r[T_key]["rotation"])});
    c.ev.summary.push_back({"Translation", vec_mm(r[T_key]["translation"])});
  }
  c.ev.summary.push_back({"Time shift", fmt(num(r, shift_key) * 1e3, 2) + " ms (t_imu = t_" + other + " + shift)"});
  auto vec_g = [](const Json& v) {
    std::string s;
    for (const auto& x : v) s += (s.empty() ? "" : ", ") + (x.is_number() ? fmt_g(x.get<double>()) : x.dump());
    return s;
  };
  if (const std::string t = data::stream_times_note(d); !t.empty()) {
    c.ev.summary.push_back({"Timed", t.substr(t.find(' ') + 1)});
  }
  if (r.contains("gyro_bias_rad_s")) c.ev.summary.push_back({"Gyro bias", vec_g(r["gyro_bias_rad_s"]) + " rad/s"});
  if (r.contains("accel_bias_m_s2")) c.ev.summary.push_back({"Accel bias", vec_g(r["accel_bias_m_s2"]) + " m/s²"});
  if (r.contains("refinement")) c.ev.summary.push_back({"Refinement", r["refinement"].get<std::string>()});

  if (c.has("timeshift_correlation.csv")) {
    const auto cols = read_csv(c.artifact("timeshift_correlation.csv"));
    if (cols.count("timeshift_s") && cols.count("correlation")) {
      Plot p;
      p.title = "Rate correlation against time shift";
      p.x_label = "time shift [ms]";
      p.y_label = "correlation of |ω|";
      PlotSeries s{PlotSeries::Style::Line, "correlation", {}, cols.at("correlation"), "#1a73e8"};
      for (double x : cols.at("timeshift_s")) s.x.push_back(x * 1e3);
      p.series = {s};
      p.lines = {{true, num(r, shift_key) * 1e3, "result"}, {false, c.threshold("correlation_peak", 0.9), "min. peak"}};
      p.caption = "One clear peak well inside the search window is good; a flat or double-peaked curve means the time shift is "
                  "not well determined.";
      c.ev.plots.push_back(p);
    }
  }
  // Rotation about each axis against the threshold: tells which axis to rotate more about.
  if (d.contains("excitation_rad_s") && d["excitation_rad_s"].size() == 3) {
    const double need = c.threshold("rotational_excitation", 0.2);
    Plot p;
    p.title = "Rotation rate per axis";
    p.x_label = "axis (1 = x, 2 = y, 3 = z)";
    p.y_label = "RMS rate [rad/s]";
    PlotSeries s{PlotSeries::Style::Bars, "rotation rate", {1, 2, 3}, {}, "#1a73e8"};
    const char* names[3] = {"x", "y", "z"};
    for (int a = 0; a < 3; ++a) {
      const double v = d["excitation_rad_s"][static_cast<std::size_t>(a)].get<double>();
      s.y.push_back(v);
      if (v < need) {
        c.hint(Level::Problem, std::string("Rotation about the ") + names[a] + " axis is only " + fmt(v, 2) +
                                   " rad/s (needs " + fmt(need, 2) + "): rotate the rig more about " + names[a] + ".");
      }
    }
    p.series = {s};
    p.lines = {{false, need, "minimum"}};
    c.ev.plots.push_back(p);
    if (*std::min_element(s.y.begin(), s.y.end()) >= need) c.hint(Level::Good, "Rotation about every axis is sufficient.");
  }
  if (d.contains("segments")) {
    const Json& sg = d["segments"];
    EvidenceTable t{"First half against second half of the recording", {"Quantity", "Difference", "Limit"}, {}};
    auto limit = [&](const char* id, double scale, int prec, const char* unit) {  // from the validation, if any
      const double v = c.threshold(id, std::nan(""));
      return std::isfinite(v) ? fmt(v * scale, prec) + unit : std::string("—");
    };
    t.rows.push_back({"rotation", fmt(num(sg, "rotation_diff_deg"), 3) + "°", limit("segment_rotation_diff", 1, 2, "°")});
    t.rows.push_back({"time shift", fmt(num(sg, "timeshift_diff_ms"), 2) + " ms", limit("segment_timeshift_diff", 1, 1, " ms")});
    if (std::isfinite(num(sg, "translation_diff_m"))) {
      t.rows.push_back({"translation", fmt(num(sg, "translation_diff_m") * 1e3, 1) + " mm",
                        limit("segment_translation_diff", 1e3, 0, " mm")});
    }
    c.ev.tables.push_back(t);
  }
  if (d.contains("accel")) {
    const double std_m = num(d["accel"], "translation_std_m");
    const double g = num(d["accel"], "gravity_norm_m_s2");
    if (std::isfinite(std_m)) {
      if (std_m > c.threshold("translation_std", 0.005)) {
        c.hint(Level::Warning, "The lever arm is uncertain (std " + fmt(std_m * 1e3, 1) +
                                   " mm): add translation along every axis with quick direction changes.");
      } else {
        c.hint(Level::Good, "Lever arm std " + fmt(std_m * 1e3, 1) + " mm.");
      }
    }
    if (std::isfinite(g) && std::abs(g - 9.81) > 0.1) {
      c.hint(Level::Warning, "Estimated gravity " + fmt(g, 2) + " m/s² differs from 9.81: the accelerometer fit is weak.");
    }
  }
}

// Area of use of the intrinsics (benchmark_plan.md addenda 3 and 5): which corners a camera-IMU or LiDAR-camera run used.
void area_of_use(Ctx& c) {
  if (c.run.diagnostics.contains("intrinsics_area_of_use")) {
    const Json& a = c.run.diagnostics["intrinsics_area_of_use"];
    const std::string src = a.value("source", std::string("none"));
    const int excluded_views = a.value("views_posed_without_area", 0) - a.value("views_posed", 0);
    if (src == "none") {
      c.ev.summary.push_back({"Intrinsics area of use", "none validated: " + fmt(a.value("corners_used", 0), 0) + " corners used out to " +
                                                            fmt(num(a, "max_corner_radius_used_px"), 0) + " px"});
      c.hint(Level::Warning, "The intrinsics carry no validated area of use (external, or validated before validator 1.2): the "
                             "corners used are not within a validated area, so this result cannot be formally validated. "
                             "Calibrate, validate and adopt the intrinsics with mscal.");
    } else {
      c.ev.summary.push_back({"Intrinsics area of use", "r <= " + fmt(num(a, "radius_px"), 0) + " px (" + src +
                                                            (src == "declared" ? ", not validated" : "") + "); " +
                                                            fmt(a.value("corners_excluded", 0), 0) + " corners beyond it left out, " +
                                                            fmt(a.value("views_posed", 0), 0) + " of " +
                                                            fmt(a.value("views_posed_without_area", 0), 0) + " posed " + a.value("unit", std::string("views")) + " kept"});
      if (src == "declared") {
        c.hint(Level::Warning, "The area of use is declared by the task, not validated by mscal: this result cannot be formally "
                               "validated. Calibrate, validate and adopt the intrinsics with mscal.");
      }
      if (excluded_views > 0 && a.value("views_posed_without_area", 0) > 0 &&
          a.value("views_posed", 0) < 0.8 * a.value("views_posed_without_area", 0)) {
        c.hint(Level::Info, "The intrinsics' area of use removed " + fmt(excluded_views, 0) +
                                " posed " + a.value("unit", std::string("views")) + ": keep the target nearer the image centre, or "
                                "validate the intrinsics over a larger area (views nearer the image edges).");
      }
    }
  }
}

void camera_imu(Ctx& c) {
  motion_common(c, "T_cam_imu", "timeshift_cam_imu_s", "camera");
  area_of_use(c);
  if (fs::exists(c.artifact("angular_velocity_alignment.png"))) {
    c.ev.images.emplace_back("angular_velocity_alignment.png", c.artifact("angular_velocity_alignment.png").string());
  }
}

void lidar_imu(Ctx& c) {
  motion_common(c, "T_lidar_imu", "timeshift_lidar_imu_s", "LiDAR");
  if (c.has("lidar_trajectory.csv")) {
    const auto cols = read_csv(c.artifact("lidar_trajectory.csv"));
    if (cols.count("x") && cols.count("y") && cols.count("z")) {
      Plot top;
      top.title = "LiDAR trajectory (top view)";
      top.x_label = "x [m]";
      top.y_label = "y [m]";
      top.equal_aspect = true;
      top.series = {{PlotSeries::Style::Line, "trajectory", cols.at("x"), cols.at("y"), "#1a73e8"}};
      top.caption = "From the LiDAR odometry (independent of the IMU), world = first scan.";
      c.ev.plots.push_back(top);
      if (cols.count("pair_ok")) {
        std::size_t failed = 0;
        for (double ok : cols.at("pair_ok")) failed += ok < 0.5 ? 1 : 0;
        const double frac = cols.at("pair_ok").empty() ? 0 : static_cast<double>(failed) / static_cast<double>(cols.at("pair_ok").size());
        if (frac > 0.05) {
          c.hint(Level::Warning, "LiDAR odometry failed on " + fmt(frac * 100, 0) +
                                     " % of scan pairs: move slower or record in a more structured place.");
        }
      }
    }
  }
}

// ---------------------------------------------------------------- LiDAR-camera

void lidar_camera(Ctx& c) {
  area_of_use(c);
  const Json& r = c.run.result;
  const Json& d = c.run.diagnostics;
  if (r.contains("T_cam_lidar")) {
    c.ev.summary.push_back({"Rotation (T_cam_lidar)", rpy_text(r["T_cam_lidar"]["rotation"])});
    c.ev.summary.push_back({"Translation", vec_mm(r["T_cam_lidar"]["translation"])});
  }
  c.ev.summary.push_back({"Distance scale", fmt(num(r, "distance_scale_applied", 1.0), 4) + " (" + r.value("scale_model", "") + ")"});
  c.ev.summary.push_back({"Point-to-plane RMS", fmt(num(d, "residual_rms_m") * 1e3, 1) + " mm over " +
                                                    fmt(num(d, "residual_points", 0), 0) + " points"});
  EvidenceTable t{"Boards", {"Board", "LiDAR points", "Plane RMS [mm]", "Distance [m]", "PnP RMS [px]"}, {}};
  PlotSeries dist{PlotSeries::Style::Bars, "distance", {}, {}, "#1a73e8"};
  double nearest = 1e9;
  if (d.contains("boards")) {
    for (const auto& b : d["boards"]) {
      const double dm = num(b, "distance_m");
      t.rows.push_back({std::to_string(b.value("board", 0)), fmt(num(b, "lidar_points", 0), 0), fmt(num(b, "rms_m") * 1e3, 1),
                        fmt(dm, 2), fmt(num(b, "pnp_rms_px"), 2)});
      dist.x.push_back(static_cast<double>(dist.x.size() + 1));
      dist.y.push_back(dm);
      nearest = std::min(nearest, dm);
    }
  }
  c.ev.tables.push_back(t);
  if (!dist.x.empty()) {
    Plot p;
    p.title = "Board distances";
    p.x_label = "board";
    p.y_label = "distance from the camera [m]";
    p.series = {dist};
    p.caption = "Boards at different distances, including near ones, separate rotation from translation.";
    c.ev.plots.push_back(p);
    if (nearest > 4.0) {
      c.hint(Level::Warning, "The nearest board is " + fmt(nearest, 1) +
                                 " m away: with only distant boards the rotation/translation trade-off is weakly observable "
                                 "(KI-2/KI-3). Add boards at 1-3 m.");
    }
  }
  const double div = num(d, "normal_diversity");
  if (std::isfinite(div) && div < 2 * c.threshold("normal_diversity", 0.1)) {
    c.hint(Level::Warning, "The boards face similar directions (normal diversity " + fmt(div, 2) + "): turn them more.");
  }
  if (fs::exists(c.artifact("lidar_on_camera.png"))) {
    c.ev.images.emplace_back("LiDAR points on the camera image", c.artifact("lidar_on_camera.png").string());
  } else {
    c.has("lidar_on_camera.png");
  }
}

}  // namespace

CheckAdvice check_advice(const std::string& kind, const std::string& check_id, const AdviceFacts& facts) {
  const auto find = [&](const std::map<std::string, std::map<std::string, std::string>>& table, const std::string& id) {
    const auto k = table.find(kind == "camera_imu_rotation" ? "camera_imu" : kind);
    if (k == table.end()) return std::string();
    const auto c = k->second.find(id);
    return c == k->second.end() ? std::string() : c->second;
  };
  CheckAdvice a{find(advice(), check_id), find(brief_advice(), check_id)};
  for (const auto& [so, form] : {std::pair(facts.too_short, "/too_short"), std::pair(facts.far_too_low, "/far_too_low")}) {
    if (const std::string s = so ? find(brief_advice(), check_id + form) : ""; !s.empty()) a.brief = s;
  }
  return a;
}

Result<ResultEvidence> result_evidence(Engine& engine, const std::string& run_id) {
  auto run_r = engine.store().run(run_id);
  if (!run_r.ok()) return run_r.error();
  const model::Run& run = run_r.value();
  ResultEvidence ev;
  ev.run_id = run.id;
  ev.kind = run.kind;
  ev.status = model::to_string(run.status);
  ev.message = run.message;
  auto algo = engine.registry().algorithm(run.algorithm_id);
  ev.title = algo ? algo->info().title : run.kind;

  const auto all = engine.store().validations();
  const auto* val = judgement_of(all, run);
  if (!val) val = judgement_of(all, run, model::ValidationMode::Exploratory);
  if (val) {
    ev.validation_id = val->id;
    ev.validation_outcome = model::to_string(val->outcome);
    ev.validation_outcome_text = outcome_text(engine, *val);
  }
  ev.caution = result_standing(engine, run, val).caution;
  {
    const auto label = describe_run(engine, run);
    ev.state = label.label;
    ev.phase = static_cast<int>(label.phase);
  }
  if (run.status != model::RunStatus::Succeeded) {
    // Why the run failed: its message, what it recorded, and what to check for this kind (no message parsing).
    ev.hints.push_back({Level::Problem, "The run did not succeed: " + run.message});
    ev.run_failure.push_back(run.message.empty() ? "The run ended " + model::to_string(run.status) + "." : run.message);
    std::string recorded;
    for (auto it = run.diagnostics.begin(); it != run.diagnostics.end(); ++it) {
      if (it.value().is_number() || it.value().is_string() || it.value().is_boolean()) {
        recorded += (recorded.empty() ? "" : ", ") + it.key() + " " +
                    (it.value().is_number_float() ? fmt_g(it.value().get<double>()) : it.value().dump());
      }
    }
    if (!recorded.empty()) ev.run_failure.push_back("The run recorded: " + recorded + ".");
    static const std::map<std::string, std::string> checklist = {
        {"camera_intrinsics", "Check the target: type, inner corners (rows x columns) and square size must match the "
                              "printed board; the whole board must be visible and sharp in enough frames; the stream "
                              "bound to the camera must be the right one."},
        {"imu_noise", "Check the IMU stream binding and that the selected start/end range contains data."},
        {"camera_imu", "Check the target settings, that the camera's intrinsics are adopted (or bound to external "
                       "parameters), that camera and IMU were recorded together, and that the rig moves."},
        {"camera_imu_rotation", "Check the target settings, the adopted intrinsics, and that the rig rotates."},
        {"lidar_camera", "Check the board settings (checkerboard set and square size), that the boards are seen by "
                         "both sensors, and the initial guess of T_cam_lidar (within about 10 deg / 0.3 m)."},
        {"lidar_imu", "Check that LiDAR and IMU overlap in time, that the rig rotates about every axis, and that the "
                      "LiDAR scans carry per-point times."},
    };
    if (const auto it = checklist.find(run.kind); it != checklist.end()) ev.run_failure.push_back(it->second);
    return ev;
  }
  ev.pose = sensor_pose(engine, run, val);
  Ctx c{engine, run, engine.store().run_dir(run.id), val, ev};
  if (run.kind == "camera_intrinsics") camera_intrinsics(c);
  else if (run.kind == "imu_noise") imu_noise(c);
  else if (run.kind == "camera_imu" || run.kind == "camera_imu_rotation") camera_imu(c);
  else if (run.kind == "lidar_imu") lidar_imu(c);
  else if (run.kind == "lidar_camera") lidar_camera(c);
  if (const std::string print = targets::print_note(run.diagnostics); !print.empty()) ev.summary.push_back({"Board search", print.substr(print.find(':') + 2)});
  const std::string shape = board_shape_text(val);
  for (const auto& n : corner_notes(engine.store(), run, val)) {
    if (shape.find(n) == std::string::npos) ev.summary.push_back({"Note", n});  // the bend is said below, with its numbers
  }
  if (!shape.empty()) ev.summary.push_back({"Board shape", shape});

  // Checks that did not pass, with advice for this kind.
  if (val) {
    for (const auto& ck : val->checks) {
      if (!ck.enabled || ck.status == model::CheckStatus::Passed) continue;
      const std::string advised = check_advice(run.kind, ck.id).full;
      // The advice is for a check that was measured and failed; one that was skipped has only its reason.
      const bool skipped = ck.status == model::CheckStatus::Skipped && !ck.reason.empty();
      const std::string advice_text = !advised.empty() && !skipped ? advised : ck.reason;
      const std::string unit = ck.unit.empty() ? "" : " " + ck.unit;
      if (ck.check_class == model::CheckClass::Advisory) {  // never decides: a warning, not a failed check
        // A reported figure states no condition, so it is information, not a warning.
        const Level level = model::is_information(ck) ? Level::Info : Level::Warning;
        ev.hints.push_back({level, ck.title + " " + model::status_text(ck) +
                                                (ck.value.is_number() ? " (" + fmt_g(ck.value.get<double>()) + unit + ")" : "") +
                                                (advice_text.empty() ? "" : ": " + advice_text)});
        continue;
      }
      FailedCheck f;
      f.title = ck.title;
      f.check_class = model::to_string(ck.check_class);
      f.status = model::to_string(ck.status);
      f.value = ck.value.is_number() ? fmt_g(ck.value.get<double>()) + unit : "";
      f.limit = ck.threshold.is_number() ? ck.comparator + " " + fmt_g(ck.threshold.get<double>()) + unit : "";
      f.advice = advice_text;
      ev.failed_checks.push_back(f);
    }
  } else {
    ev.hints.push_back({Level::Info, "Not validated yet: validate the run to check it against the acceptance thresholds."});
  }
  // Problems first, then warnings, information, good news.
  std::stable_sort(ev.hints.begin(), ev.hints.end(),
                   [](const QualityHint& a, const QualityHint& b) { return static_cast<int>(a.level) > static_cast<int>(b.level); });
  return ev;
}

std::string board_shape_text(const model::Validation* validation) {
  if (!validation || validation->validator_id != algorithms::camera_intrinsics::kValidatorId) return {};
  for (const auto& c : validation->checks) if (c.id == algorithms::camera_intrinsics::kBoardShapeCheck) return c.reason;
  return {};
}

namespace {

// "4.5 mm (± 0.5)" stays on one line. A record without what is needed for it: the whole sentence, so that the warning is never lost.
std::string short_bend(const Json& shape, const std::string& whole) {
  const bool rows = whole.find("along its rows ") != std::string::npos, columns = whole.find("along its columns ") != std::string::npos;
  if (rows == columns) return whole;
  const std::string name = rows ? "rows" : "columns";
  const Json value = shape.value(name + "_mm", Json()), u = shape.value(name + "_u_mm", Json()), limit = shape.value("limit_mm", Json());
  if (!value.is_number() || !u.is_number() || !limit.is_number()) return whole;
  return "The board seems bent: " + fmt(std::abs(value.get<double>()), 1) + "\u00a0mm (±\u00a0" + fmt(u.get<double>(), 1) + ") along its " + name + ", more than " +
         fmt_g(limit.get<double>()) + "\u00a0mm. The focal length may be wrong.";
}

}  // namespace

std::vector<std::string> corner_notes(const store::WorkspaceStore& store, const model::Run& run, const model::Validation* validation) {
  std::vector<std::string> out;
  for (auto& n : result_notes(store, run, validation)) out.push_back(std::move(n.full));
  return out;
}

std::vector<ResultNote> result_notes(const store::WorkspaceStore& store, const model::Run& run, const model::Validation* validation) {
  namespace ci = algorithms::camera_intrinsics;
  std::vector<ResultNote> out;
  // The first versions with the corners where they are.
  const std::map<std::string, int> corrected = {{"camera_imu_rotation.gyro_alignment", 5}, {"camera_imu.accel_lever_arm", 6}, {"camera_imu.gyro_attitude", 0},
                                                {"lidar_camera.target_planes", 7}};
  if (const auto it = corrected.find(run.algorithm_id); it != corrected.end() && !run.algorithm_version.empty() && !ci::before(run.algorithm_version, 1, it->second)) {
    for (const auto& in : run.inputs) {
      if (in.source != "active") continue;
      const auto up = store.run(in.run_id);
      if (up.ok() && ci::from_shifted_corners(up.value())) {
        out.push_back({"The camera calibration used has AprilGrid corners up to half a pixel off. Calibrate the camera again, then this.",
                       "The camera calibration used was calculated with AprilGrid corners up to half a pixel off (KI-18). Calibrate the camera again, then this."});
      }
    }
  }
  if (validation && ci::from_shifted_corners(run) && validation->validator_id == ci::kValidatorId && !ci::before(validation->validator_version, 1, 4) &&
      validation->data.is_object() && validation->data.value("validation_data", Json::object()).value("mode", std::string()) == "dataset") {
    out.push_back({"Calculated with AprilGrid corners up to half a pixel off. Calibrate the camera again.",
                   "This result was calculated with AprilGrid corners up to half a pixel off (KI-18); the recording it is checked with is searched "
                  "without that error. Calibrate the camera again."});
  }
  if (validation && validation->validator_id == ci::kValidatorId && validation->data.is_object()) {
    const Json shape = validation->data.value(ci::kBoardShapeCheck, Json::object());
    if (shape.is_object() && shape.value("state", std::string()) == "bent") {
      const std::string whole = shape.value("sentence", std::string());
      out.push_back({short_bend(shape, whole), whole});
    }
  }
  if (run.algorithm_id == "camera_imu.accel_lever_arm" && run.result.is_object() && run.result.value("refinement", std::string()) == "ceres") {
    std::array<int, 3> v{};
    if (std::sscanf(run.algorithm_version.c_str(), "%d.%d.%d", &v[0], &v[1], &v[2]) == 3 && v < std::array<int, 3>{1, 7, 2}) {
      out.push_back({"Refined by a version with a known error, small in the recordings tried. Calculate it again.",
                     "This result was refined by a version with a known error (KI-57). In the real recordings tried, removing it moved the result by up to "
                     "2 mm, 0.04° and 0.3 ms. Calculate it again to be rid of it."});
    }
  }
  return out;
}

}  // namespace mscal::engine
