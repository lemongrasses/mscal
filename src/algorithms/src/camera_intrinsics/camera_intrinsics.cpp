#include "camera_intrinsics.hpp"
#include "board_shape.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <map>
#include <mutex>
#include <numeric>
#include <optional>
#include <set>
#include <stdexcept>
#include <thread>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "mscal/core/fs.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/data/pixel_format.hpp"

namespace mscal::algorithms::camera_intrinsics {
namespace {

using model::CheckClass;

struct Settings {
  std::string camera_model;
  targets::TargetConfig target;
  std::string stream;
  int max_detect_frames = 300;
  int max_views = 50;
  int min_points_per_view = 12;
  double outlier_factor = kOutlierFactor;
  int threads = 0;
  bool estimate_k3 = false;
  std::vector<std::string> frames;  // explicit frame selection (image paths relative to the dataset root)
};

Result<Settings> parse_settings(const Json& j) {
  Settings s;
  try {
    s.camera_model = j.value("camera_model", std::string("pinhole-radtan"));
    if (s.camera_model != "pinhole-radtan" && s.camera_model != "pinhole-equi") {
      return make_error("settings.invalid", "camera_model must be pinhole-radtan or pinhole-equi");
    }
    if (!j.contains("target") || j["target"].is_null()) {
      return make_error("settings.invalid", "setting 'target' is required (checkerboard, aprilgrid or checkerboard_set)");
    }
    auto t = targets::from_json(j["target"]);
    if (!t.ok()) return t.error();
    s.target = t.value();
    s.stream = j.value("stream", std::string());
    s.max_detect_frames = j.value("max_detect_frames", 300);
    s.max_views = j.value("max_views", 50);
    s.min_points_per_view = j.value("min_points_per_view", 12);
    s.outlier_factor = j.value("outlier_factor", kOutlierFactor);
    s.threads = j.value("threads", 0);
    s.estimate_k3 = j.value("estimate_k3", false);
    if (j.contains("frames") && !j["frames"].is_null()) {
      if (!j["frames"].is_array()) return make_error("settings.invalid", "frames must be a list of image paths");
      for (const auto& f : j["frames"]) s.frames.push_back(f.get<std::string>());
    }
  } catch (const std::exception& e) {
    return make_error("settings.invalid", e.what());
  }
  if (s.max_views < 6) return make_error("settings.invalid", "max_views must be >= 6");
  return s;
}

Status write_json(const fs::path& p, const Json& j) { return write_file_atomic(p, j.dump() + "\n"); }

// ---------------------------------------------------------------- evidence images

void draw_coverage(const fs::path& p, cv::Size size, const std::vector<View>& calib,
                   const std::vector<View>& holdout) {
  cv::Mat img(size, CV_8UC3, cv::Scalar(30, 30, 30));
  for (int c = 1; c < 8; ++c) cv::line(img, {c * size.width / 8, 0}, {c * size.width / 8, size.height}, {70, 70, 70});
  for (int r = 1; r < 6; ++r) cv::line(img, {0, r * size.height / 6}, {size.width, r * size.height / 6}, {70, 70, 70});
  for (const auto& v : holdout) {
    for (const auto& q : v.image_points) cv::circle(img, q, 2, {0, 140, 255}, -1);  // BGR orange
  }
  for (const auto& v : calib) {
    for (const auto& q : v.image_points) cv::circle(img, q, 2, {80, 220, 80}, -1);
  }
  cv::putText(img, "green: calibration corners   orange: held-out corners", {10, 22},
              cv::FONT_HERSHEY_SIMPLEX, 0.5, {230, 230, 230}, 1);
  cv::imwrite(p.string(), img);
}

void draw_residuals(const fs::path& p, const CameraModel& cam, const std::vector<View>& views) {
  constexpr int kSize = 500;
  std::vector<cv::Point2f> res;
  float max_abs = 0.5f;
  for (const auto& v : views) {
    if (!v.has_pose) continue;
    const auto proj = project(cam, v.object_points, v.rvec, v.tvec);
    for (std::size_t i = 0; i < proj.size(); ++i) {
      res.emplace_back(v.image_points[i] - proj[i]);
      max_abs = std::max({max_abs, std::abs(res.back().x), std::abs(res.back().y)});
    }
  }
  const float scale = (kSize / 2 - 20) / max_abs;
  cv::Mat img(kSize, kSize, CV_8UC3, cv::Scalar(255, 255, 255));
  cv::line(img, {kSize / 2, 0}, {kSize / 2, kSize}, {200, 200, 200});
  cv::line(img, {0, kSize / 2}, {kSize, kSize / 2}, {200, 200, 200});
  for (const auto& r : res) {
    cv::circle(img, {static_cast<int>(kSize / 2 + r.x * scale), static_cast<int>(kSize / 2 + r.y * scale)}, 1,
               {180, 90, 30}, -1);
  }
  char label[96];
  std::snprintf(label, sizeof(label), "reprojection residuals (px), axis +/- %.2f", max_abs);
  cv::putText(img, label, {10, 20}, cv::FONT_HERSHEY_SIMPLEX, 0.5, {0, 0, 0}, 1);
  cv::imwrite(p.string(), img);
}

void draw_sample(const fs::path& p, const fs::path& image, const CameraModel& cam, const View& v) {
  cv::Mat gray = data::read_gray(image);
  if (gray.empty()) return;
  cv::Mat img;
  cv::cvtColor(gray, img, cv::COLOR_GRAY2BGR);
  const auto proj = project(cam, v.object_points, v.rvec, v.tvec);
  for (std::size_t i = 0; i < proj.size(); ++i) {
    cv::circle(img, v.image_points[i], 3, {0, 200, 0}, 1);
    cv::drawMarker(img, proj[i], {0, 0, 255}, cv::MARKER_CROSS, 6, 1);
  }
  cv::putText(img, "green: detected   red: reprojected", {10, 20}, cv::FONT_HERSHEY_SIMPLEX, 0.5,
              {0, 255, 255}, 1);
  cv::imwrite(p.string(), img);
}

// ---------------------------------------------------------------- algorithm

class CameraIntrinsicsAlgorithm final : public Algorithm {
 public:
  CameraIntrinsicsAlgorithm() : info_(make_info()) {}
  const AlgorithmInfo& info() const override { return info_; }

  Status check_settings(const Json& settings) const override {
    auto s = parse_settings(settings);
    if (!s.ok()) return s.error();
    return ok_status();
  }

  RunOutput run(const RunContext& ctx) override {
    RunOutput out;
    const auto t0 = std::chrono::steady_clock::now();
    auto settings = parse_settings(ctx.run.settings);
    if (!settings.ok()) return fail(out, settings.error().to_string());
    const Settings& s = settings.value();
    if (ctx.datasets.empty()) return fail(out, "the task has no dataset");
    const auto& ds = ctx.datasets.front();

    ctx.progress({"open", "opening dataset " + ds.record.name, -1});
    auto reader = data::open_reader(ds.record.reader, ds.path);
    if (!reader.ok()) return fail(out, reader.error().to_string());
    std::string stream = s.stream;
    if (stream.empty()) {
      for (const auto& b : ds.record.streams) {
        if (!ctx.run.sensors.empty() && b.sensor_id == ctx.run.sensors.front() && b.kind == "images") {
          stream = b.stream;
        }
      }
    }
    if (stream.empty()) {
      for (const auto& si : reader.value()->streams()) {
        if (si.kind == "images") {
          stream = si.name;
          break;
        }
      }
    }
    auto frames_r = reader.value()->image_frames(stream);
    if (!frames_r.ok()) return fail(out, frames_r.error().to_string());
    const auto& frames = frames_r.value();
    if (frames.empty()) return fail(out, "stream '" + stream + "' has no images");

    // ---- AprilGrid tag border: decided once per run (a physical board has one border width)
    Json probe;
    auto resolved = resolve_target(s.target, frames, ctx.cancel, ctx.progress, &probe);
    if (!resolved.ok()) {
      if (ctx.cancel.requested()) return cancelled(out, "cancelled while probing the target");
      return fail(out, resolved.error().to_string());
    }
    const targets::TargetConfig target = resolved.value();
    if (!probe.is_null()) out.diagnostics["aprilgrid_border_probe"] = probe;
    if (const Json print = targets::print_record(target); !print.is_null()) out.diagnostics[targets::kPrintKey] = print;

    // ---- frames: the task's explicit selection (e.g. accepted in the capture window), else evenly spread
    std::vector<std::size_t> picked;
    if (!s.frames.empty()) {
      std::map<std::string, std::size_t> by_path;
      for (std::size_t i = 0; i < frames.size(); ++i) by_path[fs::relative(frames[i].path, ds.path).generic_string()] = i;
      std::size_t missing = 0;
      for (const auto& f : s.frames) {
        const auto it = by_path.find(f);
        if (it == by_path.end()) ++missing;
        else picked.push_back(it->second);
      }
      if (missing > 0) {
        return fail(out, std::to_string(missing) + " of the task's " + std::to_string(s.frames.size()) +
                             " selected frames are not in stream '" + stream + "'");
      }
      std::sort(picked.begin(), picked.end());
      picked.erase(std::unique(picked.begin(), picked.end()), picked.end());
      out.diagnostics["frames_selected"] = picked.size();
    } else {
      picked = spread(frames.size(), static_cast<std::size_t>(std::max(0, s.max_detect_frames)));
    }
    // ---- detection (parallel, cancellable)
    auto batch = detect_frames(frames, picked, target, s.threads, ctx.cancel, ctx.progress);
    if (!batch.ok()) return fail(out, batch.error().to_string());
    if (ctx.cancel.requested()) return cancelled(out, "cancelled during target detection");
    const auto& det = batch.value().detections;
    const cv::Size image_size = batch.value().image_size;
    const auto t_detect = std::chrono::steady_clock::now();

    // ---- views: one per frame, or one per board for a checkerboard set
    const bool board_set = std::holds_alternative<targets::CheckerboardSet>(target);
    std::vector<View> all;
    std::vector<std::vector<cv::Point2d>> accepted_centres;  // per accepted frame (board sets)
    std::size_t frames_with_target = 0, duplicate_frames = 0;
    for (std::size_t k = 0; k < picked.size(); ++k) {
      std::map<int, std::vector<std::size_t>> by_board;
      for (std::size_t i = 0; i < det[k].ids.size(); ++i) by_board[targets::board_of(target, det[k].ids[i])].push_back(i);
      std::vector<View> views;
      std::vector<cv::Point2d> centres;
      for (const auto& [board, idx] : by_board) {
        if (static_cast<int>(idx.size()) < s.min_points_per_view) continue;
        View v;
        v.frame_index = static_cast<int>(picked[k]);
        v.timestamp_ns = frames[picked[k]].timestamp_ns;
        v.image = fs::relative(frames[picked[k]].path, ds.path).generic_string();
        cv::Point2d centre(0, 0);
        for (std::size_t i : idx) {
          v.ids.push_back(det[k].ids[i]);
          v.image_points.emplace_back(static_cast<float>(det[k].image_points[i][0]),
                                      static_cast<float>(det[k].image_points[i][1]));
          const auto o = targets::object_point(target, det[k].ids[i]);
          v.object_points.emplace_back(static_cast<float>(o[0]), static_cast<float>(o[1]),
                                       static_cast<float>(o[2]));
          centre += cv::Point2d(det[k].image_points[i][0], det[k].image_points[i][1]) / static_cast<double>(idx.size());
        }
        centres.push_back(centre);
        views.push_back(std::move(v));
      }
      if (views.empty()) continue;
      // A static multi-board scene repeats the same views in every frame; keep one copy so the
      // view count and the held-out boards are not inflated by duplicates.
      if (board_set) {
        const auto same_scene = [&](const std::vector<cv::Point2d>& prev) {  // >= 80% of boards unmoved
          const auto unmoved = std::count_if(centres.begin(), centres.end(), [&](const cv::Point2d& c) {
            return std::any_of(prev.begin(), prev.end(), [&](const cv::Point2d& p) { return cv::norm(c - p) < 2.0; });
          });
          return static_cast<double>(unmoved) >= 0.8 * static_cast<double>(centres.size());
        };
        if (std::any_of(accepted_centres.begin(), accepted_centres.end(), same_scene)) {
          ++duplicate_frames;
          continue;
        }
        accepted_centres.push_back(centres);
      }
      ++frames_with_target;
      for (auto& v : views) all.push_back(std::move(v));
    }
    out.diagnostics["frames_in_stream"] = frames.size();
    out.diagnostics["frames_searched"] = picked.size();
    out.diagnostics["frames_with_target"] = frames_with_target;
    if (board_set) {
      out.diagnostics["views_detected"] = all.size();
      out.diagnostics["frames_duplicate"] = duplicate_frames;
    }
    out.diagnostics["image_size"] = {image_size.width, image_size.height};
    if (all.size() < 8) {
      targets::SeenBoards boards(target);
      for (const auto& d : det) boards.add(d);
      const auto other = boards.other();
      return fail(out, "target found in only " + std::to_string(all.size()) + " views in " +
                           std::to_string(picked.size()) + " searched frames (need >= 8)" +
                           (other ? "; they show a checkerboard with " + std::to_string(other->rows) + " x " + std::to_string(other->cols) + " inner corners" : ""));
    }

    // ---- split: time-interleaved holdout (recorded; not an independent recording)
    std::vector<View> holdout, candidates;
    const auto& vd = ctx.run.validation_data;
    if (vd.mode == "holdout" && vd.holdout_fraction > 0.0) {
      const auto every = static_cast<std::size_t>(std::max(2.0, std::round(1.0 / vd.holdout_fraction)));
      for (std::size_t i = 0; i < all.size(); ++i) ((i % every) == every / 2 ? holdout : candidates).push_back(all[i]);
    } else {
      candidates = all;
    }
    std::vector<View> calib;
    for (std::size_t i : spread(candidates.size(), static_cast<std::size_t>(s.max_views))) calib.push_back(candidates[i]);
    std::vector<View> hold_sel;
    for (std::size_t i : spread(holdout.size(), static_cast<std::size_t>(s.max_views))) hold_sel.push_back(holdout[i]);
    holdout = std::move(hold_sel);

    // ---- solve, reject outlier views, re-solve
    ctx.progress({"solve", "solving " + s.camera_model + " with " + std::to_string(calib.size()) + " views", -1});
    if (ctx.cancel.requested()) return cancelled(out, "cancelled before solving");
    SolveResult sr = solve(s.camera_model, image_size, calib, s.estimate_k3);
    if (!sr.ok) {
      out.status = model::RunStatus::NotConverged;
      out.message = sr.message;
      return out;
    }
    std::vector<int> rejected_frames;
    for (int i : sr.dropped_views) rejected_frames.push_back(calib[static_cast<std::size_t>(i)].frame_index);
    std::vector<std::size_t> outliers;
    std::vector<View> kept = without_outliers(calib, sr.per_view_rms, s.outlier_factor, &outliers);
    for (const std::size_t i : outliers) rejected_frames.push_back(calib[i].frame_index);
    if (kept.size() != calib.size()) {
      if (ctx.cancel.requested()) return cancelled(out, "cancelled before re-solving");
      ctx.progress({"solve", "re-solving without " + std::to_string(calib.size() - kept.size()) + " outlier views", -1});
      calib = std::move(kept);
      sr = solve(s.camera_model, image_size, calib, s.estimate_k3);
      if (!sr.ok) {
        out.status = model::RunStatus::NotConverged;
        out.message = sr.message;
        return out;
      }
    }
    // Views the solver could not pose (fisheye ill-conditioning) are not calibration views.
    for (const auto& v : calib) {
      if (!v.has_pose) rejected_frames.push_back(v.frame_index);
    }
    calib.erase(std::remove_if(calib.begin(), calib.end(), [](const View& v) { return !v.has_pose; }),
                calib.end());
    if (calib.size() < 6) return fail(out, "fewer than 6 usable views after outlier rejection");
    sr.rms = rms_error(sr.camera, calib, &sr.per_view_rms);
    const auto t_solve = std::chrono::steady_clock::now();

    // ---- artifacts
    ctx.progress({"artifacts", "writing artifacts", -1});
    const fs::path adir = ctx.run_dir / "artifacts";
    auto add = [&](const std::string& name, const std::string& what) {
      out.artifacts.push_back({"artifacts/" + name, "", 0, what});
    };
    if (auto st = write_json(adir / "calibration_views.json", views_to_json(calib)); !st.ok()) return fail(out, st.error().to_string());
    add("calibration_views.json", "corners and solver poses of calibration views");
    if (auto st = write_json(adir / "holdout_views.json", views_to_json(holdout)); !st.ok()) return fail(out, st.error().to_string());
    add("holdout_views.json", "corners of held-out views (not used by the solver)");
    draw_coverage(adir / "coverage.png", image_size, calib, holdout);
    add("coverage.png", "image coverage of detected corners");
    draw_residuals(adir / "residuals.png", sr.camera, calib);
    add("residuals.png", "reprojection residual scatter (calibration views)");
    std::size_t worst = 0;
    for (std::size_t i = 0; i < sr.per_view_rms.size(); ++i) {
      if (sr.per_view_rms[i] > sr.per_view_rms[worst]) worst = i;
    }
    draw_sample(adir / "worst_view.png", ds.path / calib[worst].image, sr.camera, calib[worst]);
    if (fs::exists(adir / "worst_view.png")) add("worst_view.png", "calibration view with the largest error");

    // ---- result
    out.status = model::RunStatus::Succeeded;
    out.message = "solved " + s.camera_model + " from " + std::to_string(calib.size()) + " views";
    out.result = sr.camera.to_json();
    out.result["rms_reprojection_px"] = sr.rms;
    out.diagnostics["views_calibration"] = calib.size();
    out.diagnostics["views_holdout"] = holdout.size();
    out.diagnostics["views_rejected"] = rejected_frames.size();
    out.diagnostics["rms_px"] = sr.rms;
    out.diagnostics["per_view_rms_median_px"] = median(sr.per_view_rms);
    out.diagnostics["per_view_rms_max_px"] = *std::max_element(sr.per_view_rms.begin(), sr.per_view_rms.end());
    out.diagnostics["coverage_fraction"] = coverage_fraction(calib, image_size);
    if (!sr.std_devs.is_null()) out.diagnostics["std_devs"] = sr.std_devs;
    const auto ms = [](auto a, auto b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
    out.diagnostics["timing_ms"] = {{"detect", ms(t0, t_detect)}, {"solve", ms(t_detect, t_solve)}};

    Json cal_idx = Json::array(), hold_idx = Json::array();
    for (const auto& v : calib) cal_idx.push_back(v.frame_index);
    for (const auto& v : holdout) hold_idx.push_back(v.frame_index);
    out.selection = {
        {"dataset_id", ds.record.id},
        {"resolved_target", targets::to_json(target)},
        {"stream", stream},
        {"frames_searched", picked.size()},
        {"calibration_frames", cal_idx},
        {"holdout_frames", hold_idx},
        {"rejected_frames", rejected_frames},
        {"split", {{"mode", vd.mode},
                   {"holdout_fraction", vd.holdout_fraction},
                   {"note", "held-out views are interleaved in time from the same recording; "
                            "not equivalent to an independent recording"}}}};
    return out;
  }

 private:
  static RunOutput& fail(RunOutput& o, std::string msg) {
    o.status = model::RunStatus::Failed;
    o.message = std::move(msg);
    return o;
  }
  static RunOutput& cancelled(RunOutput& o, std::string msg) {
    o.status = model::RunStatus::Cancelled;
    o.message = std::move(msg);
    return o;
  }
  AlgorithmInfo info_;
};

// ---------------------------------------------------------------- validator

class ReprojectionValidator final : public Validator {
 public:
  ReprojectionValidator() : info_(make_info()) {}
  std::string id() const override { return kValidatorId; }
  std::string version() const override { return kValidatorVersion; }

  bool compatible_with(const std::string& algorithm_id, const std::string& version,
                       std::string* reason) const override {
    if (algorithm_id != kAlgorithmId) {
      if (reason) *reason = "validator handles " + std::string(kAlgorithmId) + " only";
      return false;
    }
    if (version.rfind("1.", 0) != 0) {
      if (reason) *reason = "result format of version " + version + " is unknown to this validator";
      return false;
    }
    return true;
  }

  ValidationOutput validate(const ValidationContext& ctx) override {
    ValidationOutput out;
    const Json& thr = ctx.task.acceptance.thresholds;
    const auto& enabled_opt = ctx.task.acceptance.enabled_optional_checks;
    auto spec = [&](const char* id) { return *find_check(info_, id); };
    auto enabled = [&](const CheckSpec& c) {
      if (c.check_class != CheckClass::Optional) return true;
      if (enabled_opt.empty()) return c.enabled_by_default;
      return std::find(enabled_opt.begin(), enabled_opt.end(), c.id) != enabled_opt.end();
    };
    auto push_numeric = [&](const char* id, double value) {
      const CheckSpec c = spec(id);
      out.checks.push_back(numeric_check(c, thr, value, enabled(c)));
    };
    auto push_skip = [&](const char* id, const std::string& why) {
      const CheckSpec c = spec(id);
      out.checks.push_back(skipped_check(c, why, enabled(c)));
    };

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

    // result_valid (mandatory)
    auto cam_r = CameraModel::from_json(ctx.run.result);
    {
      model::CheckResult r;
      const CheckSpec c = spec("result_valid");
      r.id = c.id;
      r.title = c.title;
      r.check_class = c.check_class;
      if (!cam_r.ok()) {
        r.status = model::CheckStatus::Failed;
        r.reason = cam_r.error().message;
      } else {
        const auto& cam = cam_r.value();
        const bool pp_inside = cam.cx > 0 && cam.cx < cam.width && cam.cy > 0 && cam.cy < cam.height;
        r.status = (cam.fx > 0 && cam.fy > 0 && pp_inside) ? model::CheckStatus::Passed : model::CheckStatus::Failed;
        if (!pp_inside) r.reason = "principal point outside the image";
      }
      out.checks.push_back(r);
    }
    if (!cam_r.ok()) return out;
    const CameraModel& cam = cam_r.value();

    auto calib_j = read_file(ctx.run_dir / "artifacts" / "calibration_views.json");
    auto hold_j = read_file(ctx.run_dir / "artifacts" / "holdout_views.json");
    std::vector<View> calib, hold;
    if (calib_j.ok()) {
      auto v = views_from_json(Json::parse(calib_j.value(), nullptr, false));
      if (v.ok()) calib = std::move(v).value();
    }
    if (hold_j.ok()) {
      auto v = views_from_json(Json::parse(hold_j.value(), nullptr, false));
      if (v.ok()) hold = std::move(v).value();
    }

    push_numeric("min_views", static_cast<double>(calib.size()));
    push_numeric("independent_frames", static_cast<double>(distinct_frames(calib)));  // KI-5: views of one image are one frame

    std::vector<double> per_view;
    const double rms = rms_error(cam, calib, &per_view);
    if (calib.empty()) push_skip("rms_px", "no calibration views artifact");
    else push_numeric("rms_px", rms);

    // Held-out data: same-recording holdout or an independent dataset.
    std::vector<View> eval;
    std::string eval_source;
    if (ctx.task.validation_data.mode == "dataset") {
      eval_source = "independent dataset";
      eval = detect_independent(ctx, cam, &reason);
    } else {
      eval_source = "held-out views of the same recording";
      eval = hold;
    }
    std::size_t posed = 0;
    for (auto& v : eval) posed += solve_pose(cam, v) ? 1 : 0;
    if (posed == 0) {
      push_skip("holdout_rms_px", eval.empty() ? "no held-out data (" + eval_source + ")"
                                               : "pose could not be solved for any held-out view");
    } else {
      push_numeric("holdout_rms_px", rms_error(cam, eval, nullptr));
    }

    const cv::Size size(cam.width, cam.height);
    // Coverage of the valid image area (cells beyond the lit radius, e.g. dark fisheye corners, left out).
    const double valid_px = valid_image_radius(lit_maximum(calibration_images(ctx, calib)), cam.cx, cam.cy, size);
    push_numeric("coverage_fraction", coverage_fraction_within(calib, size, cam.cx, cam.cy, valid_px));
    if (per_view.empty()) push_skip("max_view_rms_px", "no calibration views");
    else push_numeric("max_view_rms_px", *std::max_element(per_view.begin(), per_view.end()));

    // Advisory checks
    if (ctx.run.diagnostics.contains("std_devs")) {
      push_numeric("focal_std_ratio", ctx.run.diagnostics["std_devs"].value("fx", 0.0) / cam.fx);
    } else {
      push_skip("focal_std_ratio", "solver did not provide parameter uncertainty");
    }
    push_numeric("aspect_ratio_deviation", std::abs(cam.fx / cam.fy - 1.0));

    // Validator 1.1: conditioning of the data and behaviour of the model over the whole image.
    if (calib.empty()) push_skip("pose_diversity", "no calibration views");
    else push_numeric("pose_diversity", tilt_spread_deg(calib));
    // Validator 1.2 (KI-7, benchmark_plan.md addendum 2): the model must be supported by the data and
    // invertible over the area where it is used. Area of use: the valid (lit) image radius, or the radius
    // the task declares through the radial_coverage threshold.
    const DistortionRange dr = distortion_range(cam);
    const double corner_px = corner_radius_px(cam.cx, cam.cy, size);
    const bool declared = thr.contains("radial_coverage") && thr["radial_coverage"].is_number() && thr["radial_coverage"].get<double>() > 0;
    const double use_px = declared ? std::min(thr["radial_coverage"].get<double>(), corner_px) : valid_px;
    const double cell_px = grid_cell_px(size);
    // Validator 1.3: by pictures from two separate holds of the board.
    const Reach reach = reach_of(cam.cx, cam.cy, calib, size);
    const double supported_px = reach.two_holds_px;
    {
      const CheckSpec c = spec("radial_coverage");
      model::CheckResult r;
      r.id = c.id;
      r.title = c.title;
      r.check_class = c.check_class;
      r.comparator = c.comparator;
      r.unit = c.unit;
      r.threshold = use_px;
      char b[480];
      if (distinct_frames(calib) < 2) {
        r.status = model::CheckStatus::Skipped;
        r.reason = "fewer than two calibration frames";
      } else {
        r.value = supported_px + cell_px;
        const bool ok = supported_px + cell_px >= use_px;
        r.status = ok ? model::CheckStatus::Passed : model::CheckStatus::Failed;
        std::snprintf(b, sizeof(b),
                      "corners from separate holds of the board reach %.0f px from the principal point (+ one grid cell %.0f px = %.0f px); "
                      "the area of use (%s) reaches %.0f px%s%s",
                      supported_px, cell_px, supported_px + cell_px, declared ? "declared by the task" : "valid image radius", use_px,
                      ok ? "" : ": the distortion is not determined by the data in the outer part of the image",
                      !ok && reach.any_two_px + cell_px >= use_px ? " (two pictures reach far enough, but they are one hold)" : "");
        r.reason = b;
      }
      out.checks.push_back(r);
    }
    const double use_norm = use_px / std::min(cam.fx, cam.fy);
    auto range_check = [&](const char* id, double limit, const char* area) {
      const CheckSpec c = spec(id);
      model::CheckResult r;
      r.id = c.id;
      r.title = c.title;
      r.check_class = c.check_class;
      const bool ok = dr.reachable_radius >= limit;
      r.status = calib.empty() ? model::CheckStatus::Skipped : ok ? model::CheckStatus::Passed : model::CheckStatus::Failed;
      r.value = dr.reachable_radius;
      char b[240];
      std::snprintf(b, sizeof(b), "the distortion %s normalised radius %.3f; the %s reaches %.3f",
                    ok ? "keeps increasing at least to" : "stops increasing (the model folds back) at", dr.reachable_radius, area, limit);
      r.reason = b;
      out.checks.push_back(r);
    };
    range_check("distortion_monotonic", std::min(use_norm, dr.corner_radius), "area of use");
    range_check("distortion_monotonic_corners", dr.corner_radius, "image corner radius");
    if (calib.empty() || supported_px <= 0) push_skip("extrapolation_ratio", "fewer than two calibration frames from separate holds of the board");
    else push_numeric("extrapolation_ratio", use_px / supported_px);

    // Validator 1.5 (KI-23): never decides. The record always has what was found, also when that is nothing.
    std::optional<targets::TargetConfig> board;
    if (auto t = targets::from_json(ctx.run.selection.contains("resolved_target") ? ctx.run.selection["resolved_target"] : ctx.run.settings.value("target", Json())); t.ok()) {
      board = std::move(t).value();
    }
    const BoardShape shape = board_shape(cam, calib, board);
    {
      const CheckSpec c = spec(kBoardShapeCheck);
      if (shape.state == BoardShape::State::Bent || shape.state == BoardShape::State::Quiet) {
        push_numeric(kBoardShapeCheck, std::max(std::abs(shape.rows_mm), std::abs(shape.columns_mm)));
        out.checks.back().status = shape.state == BoardShape::State::Bent ? model::CheckStatus::Failed : model::CheckStatus::Passed;
      } else {
        push_skip(kBoardShapeCheck, "");
      }
      const std::string numbers = shape.numbers();
      out.checks.back().reason = (numbers.empty() ? "" : numbers + ". ") + shape.sentence;
    }

    out.data = {{"calibration_views", calib.size()},
                {"calibration_frames", distinct_frames(calib)},
                {"evaluation_views", eval.size()},
                {"evaluation_views_posed", posed},
                {"evaluation_source", eval_source},
                {kBoardShapeCheck, shape.to_json()},
                {"area_of_use",
                 {{"radius_px", use_px},
                  {"source", declared ? "declared by the task (radial_coverage threshold)" : "valid image radius"},
                  {"valid_image_radius_px", valid_px},
                  {"supported_radius_px", supported_px},
                  {"supported_radius_any_two_px", reach.any_two_px},  // as validator 1.2 counted it
                  {"image_corner_radius_px", corner_px},
                  {"principal_point", {cam.cx, cam.cy}}}}};
    out.metrics = {{"rms_px", rms}};
    return out;
  }

 private:
  // Up to 60 of the calibration images (distinct frames, evenly spread), for the valid image area. Empty
  // when the run's dataset is not available (the valid radius then falls back to the image corners).
  static std::vector<cv::Mat> calibration_images(const ValidationContext& ctx, const std::vector<View>& calib) {
    std::vector<cv::Mat> out;
    if (ctx.source_datasets.empty()) return out;
    std::vector<std::string> paths;
    std::set<int> seen;
    for (const auto& v : calib) {
      if (!v.image.empty() && seen.insert(v.frame_index).second) paths.push_back(v.image);
    }
    for (std::size_t i : spread(paths.size(), 60)) {
      cv::Mat g = data::read_gray(ctx.source_datasets.front().path / paths[i]);
      if (!g.empty()) out.push_back(std::move(g));
    }
    return out;
  }

  std::vector<View> detect_independent(const ValidationContext& ctx, const CameraModel& cam, std::string* why) {
    std::vector<View> out;
    if (ctx.extra_datasets.empty()) {
      *why = "validation dataset missing";
      return out;
    }
    // Use the target exactly as the run resolved it (e.g. the probed AprilGrid border).
    auto target = targets::from_json(ctx.run.selection.contains("resolved_target") ? ctx.run.selection["resolved_target"]
                                                                                 : ctx.run.settings.value("target", Json()));
    if (!target.ok()) return out;
    const auto& ds = ctx.extra_datasets.front();
    auto reader = data::open_reader(ds.record.reader, ds.path);
    if (!reader.ok()) return out;
    std::string stream;
    for (const auto& si : reader.value()->streams()) {
      if (si.kind == "images") {
        stream = si.name;
        break;
      }
    }
    auto frames = reader.value()->image_frames(stream);
    if (!frames.ok()) return out;
    auto det = targets::make_detector(target.value());
    if (!det.ok()) return out;
    for (std::size_t i : spread(frames.value().size(), 100)) {
      if (ctx.cancel.requested()) break;
      cv::Mat gray = data::read_gray(frames.value()[i].path);
      if (gray.empty() || gray.cols != cam.width || gray.rows != cam.height) continue;
      const auto d = det.value()->detect(gray);
      if (d.ids.size() < 12) continue;
      View v;
      v.frame_index = static_cast<int>(i);
      v.ids = d.ids;
      for (std::size_t k = 0; k < d.ids.size(); ++k) {
        v.image_points.emplace_back(static_cast<float>(d.image_points[k][0]), static_cast<float>(d.image_points[k][1]));
        const auto o = targets::object_point(target.value(), d.ids[k]);
        v.object_points.emplace_back(static_cast<float>(o[0]), static_cast<float>(o[1]), static_cast<float>(o[2]));
      }
      out.push_back(std::move(v));
    }
    return out;
  }

  AlgorithmInfo info_;
};

}  // namespace

// ---------------------------------------------------------------- shared helpers

bool before(const std::string& version, int major, int minor) {
  int a = 0, b = 0;
  return std::sscanf(version.c_str(), "%d.%d", &a, &b) == 2 && (a < major || (a == major && b < minor));
}

bool from_shifted_corners(const model::Run& run) {
  if (run.algorithm_id != kAlgorithmId || !run.selection.is_object()) return false;
  const Json target = run.selection.value("resolved_target", Json());
  if (!target.is_object() || target.value("type", std::string()) != "aprilgrid") return false;
  return before(run.algorithm_version, 1, 3);
}

std::vector<std::size_t> spread(std::size_t n, std::size_t m) {
  std::vector<std::size_t> out;
  if (m == 0 || m >= n) {
    out.resize(n);
    std::iota(out.begin(), out.end(), 0);
    return out;
  }
  for (std::size_t i = 0; i < m; ++i) out.push_back(i * n / m);
  return out;
}

Result<targets::TargetConfig> resolve_target(const targets::TargetConfig& target,
                                             const std::vector<data::ImageFrame>& frames,
                                             const CancelToken& cancel, const ProgressFn& progress, Json* probe, int threads) {
  const auto picture = [&](std::size_t i) {
    try {
      return data::read_gray(frames[i].path);
    } catch (const std::exception& e) {
      throw std::runtime_error(frames[i].path.string() + ": " + e.what());  // which one; becomes the error in probe_open_prints()
    }
  };
  return resolve_target(target, frames.size(), picture, cancel, progress, probe, false, threads);
}

namespace {

// A board has one border, whichever way its corners are searched, so both ways count for it together: the wrong border can read
// as many tags as the right one where the black squares are separated (the owner's rig, 20 pictures: 120 and 119), but then next
// to none where they are not (0 and 96).
int board_border(const PrintCounts& tags) {
  std::map<int, std::size_t> sum;
  for (const auto& [print, n] : tags) sum[print.first] += n;
  int best = 0;
  for (const auto& [bits, n] : sum) if (best == 0 || n > sum[best]) best = bits;
  return best;
}

}  // namespace

std::vector<Print> open_prints(const targets::AprilGrid& grid, const PrintCounts* counts) {
  std::vector<int> borders = grid.tag_border_bits == 0 ? std::vector<int>{1, 2} : std::vector<int>{grid.tag_border_bits};
  if (counts && grid.tag_border_bits == 0) borders = {std::max(1, board_border(*counts))};
  std::vector<Print> out;
  for (int sep : grid.separate_corners < 0 ? std::vector<int>{0, 1} : std::vector<int>{grid.separate_corners}) {
    for (int bits : borders) out.emplace_back(bits, sep);
  }
  return out;
}

namespace {

// PrintEvidence::fit of one picture.
void fit_blocks(const targets::AprilGrid& grid, const targets::Detection& joined, const targets::Detection& separated,
                std::vector<std::array<float, 2>>& out) {
  using Corners = std::array<cv::Point2f, 4>;
  const auto by_tag = [](const targets::Detection& d) {
    std::map<int, Corners> tags;  // a detector gives whole tags only
    for (std::size_t i = 0; i < d.ids.size(); ++i) {
      tags[d.ids[i] / 4][static_cast<std::size_t>(d.ids[i] % 4)] = {static_cast<float>(d.image_points[i][0]), static_cast<float>(d.image_points[i][1])};
    }
    return tags;
  };
  const std::array<std::map<int, Corners>, 2> found = {by_tag(joined), by_tag(separated)};
  const targets::TargetConfig board{grid};
  for (int tag = 0; tag < grid.tag_rows * grid.tag_cols; ++tag) {
    if (tag % grid.tag_cols == grid.tag_cols - 1 || tag / grid.tag_cols == grid.tag_rows - 1) continue;
    const std::array<int, 4> block = {tag, tag + 1, tag + grid.tag_cols, tag + grid.tag_cols + 1};
    std::vector<cv::Point2f> flat;
    for (int t : block) {
      for (int k = 0; k < 4; ++k) {
        const auto p = targets::object_point(board, 4 * t + k);
        flat.emplace_back(static_cast<float>(p[0] / grid.tag_size_m), static_cast<float>(p[1] / grid.tag_size_m));
      }
    }
    std::array<float, 2> rms;
    rms.fill(std::numeric_limits<float>::quiet_NaN());
    for (std::size_t s = 0; s < 2; ++s) {
      if (!std::all_of(block.begin(), block.end(), [&](int t) { return found[s].count(t) > 0; })) continue;
      std::vector<cv::Point2f> seen, mapped;
      for (int t : block) seen.insert(seen.end(), found[s].at(t).begin(), found[s].at(t).end());
      const cv::Mat H = cv::findHomography(flat, seen);
      if (H.empty()) continue;
      cv::perspectiveTransform(flat, mapped, H);
      double sum = 0;
      for (std::size_t i = 0; i < seen.size(); ++i) sum += (mapped[i] - seen[i]).ddot(mapped[i] - seen[i]);
      rms[s] = static_cast<float>(std::sqrt(sum / static_cast<double>(seen.size())));
    }
    if (std::isfinite(rms[0]) || std::isfinite(rms[1])) out.push_back(rms);
  }
}

}  // namespace

void PrintEvidence::add(const PrintEvidence& more) {
  for (const auto& [print, n] : more.tags) tags[print] += n;
  fit.insert(fit.end(), more.fit.begin(), more.fit.end());
}

PrintFit PrintEvidence::typical_fit() const {
  PrintFit out;
  std::array<std::vector<double>, 2> both, own;  // logarithms
  for (const auto& f : fit) {
    for (std::size_t s = 0; s < 2; ++s) {
      if (!std::isfinite(f[s])) continue;
      own[s].push_back(std::log(std::max(0.01, static_cast<double>(f[s]))));
      if (std::isfinite(f[1 - s])) both[s].push_back(own[s].back());
    }
  }
  out.found = {own[0].size(), own[1].size()};
  out.same_blocks = both[0].size() >= kMinPrintBlocks;
  const auto& used = out.same_blocks ? both : own;
  for (std::size_t s = 0; s < 2; ++s) {
    out.blocks[s] = used[s].size();
    if (!used[s].empty()) out.px[s] = std::exp(std::accumulate(used[s].begin(), used[s].end(), 0.0) / static_cast<double>(used[s].size()));
  }
  return out;
}

Result<PrintEvidence> probe_prints(const targets::AprilGrid& grid, const std::vector<Print>& prints, std::size_t count,
                                   const std::function<cv::Mat(std::size_t)>& gray_image, const CancelToken& cancel, bool fast,
                                   PrintDetectors& detectors, const std::map<Print, targets::Detection>& known) {
  PrintEvidence out;
  for (const Print& print : prints) {
    auto& detector = detectors[print];
    if (!detector) {
      targets::AprilGrid g = grid;
      g.tag_border_bits = print.first;
      g.separate_corners = print.second;
      auto d = targets::make_detector(targets::TargetConfig{g}, fast);
      if (!d.ok()) return d.error();
      detector = std::move(d).value();
    }
    out.tags[print] = 0;
  }
  for (std::size_t i = 0; i < count; ++i) {
    std::map<Print, targets::Detection> found = known;
    const cv::Mat gray = gray_image(i);
    for (const Print& print : prints) {
      if (cancel.requested()) return make_error("run.cancelled", "cancelled");
      if (!gray.empty()) found[print] = detectors.at(print)->detect(gray);
    }
    std::array<const targets::Detection*, 2> best{};  // of each corner separation, the border that reads more tags
    for (const auto& [print, d] : found) {
      out.tags[print] += d.ids.size() / 4;
      auto& b = best[print.second > 0 ? 1 : 0];
      if (!b || d.ids.size() > b->ids.size()) b = &d;
    }
    if (best[0] && best[1]) fit_blocks(grid, *best[0], *best[1], out.fit);
  }
  return out;
}

Result<PrintEvidence> probe_open_prints(const targets::AprilGrid& grid, std::size_t count, const std::function<cv::Mat(std::size_t)>& gray_image,
                                        const CancelToken& cancel, bool fast, int threads) {
  const std::size_t wanted = threads > 0 ? static_cast<std::size_t>(threads) : std::clamp(std::thread::hardware_concurrency() / 2, 1u, 4u);
  const auto prints = open_prints(grid);
  std::vector<PrintEvidence> each(count);  // put together in the pictures' order, whoever searched them
  std::atomic<std::size_t> next{0};
  std::atomic<bool> stop{false};
  std::mutex mu;
  std::optional<Error> error;
  // An exception must not leave a thread: that ends the program. A picture with a damaged size is enough for one.
  const auto search = [&](std::size_t k, PrintDetectors& detectors) -> Result<PrintEvidence> {
    try {
      return probe_prints(grid, prints, 1, [&](std::size_t) { return gray_image(k); }, cancel, fast, detectors);
    } catch (const std::exception& e) {
      return make_error("detect.error", std::string("a picture cannot be searched for the board: ") + e.what());
    }
  };
  const auto work = [&] {
    PrintDetectors detectors;
    for (std::size_t k; !stop && (k = next++) < count;) {
      auto r = search(k, detectors);
      if (r.ok()) {
        each[k] = std::move(r).value();
        continue;
      }
      std::lock_guard<std::mutex> lock(mu);
      if (!error) error = r.error();
      stop = true;
    }
  };
  std::vector<std::thread> pool;
  try {
    for (std::size_t t = 1; t < std::min(wanted, count); ++t) pool.emplace_back(work);
  } catch (const std::exception&) {  // no more threads to be had: those there are do it
  }
  work();
  for (auto& t : pool) t.join();
  if (error) return *error;
  PrintEvidence out;
  for (const Print& print : prints) out.tags[print] = 0;
  for (const auto& e : each) out.add(e);
  return out;
}

targets::AprilGrid decide_print(targets::AprilGrid grid, const PrintEvidence& evidence) {
  if (evidence.tags.empty()) return grid;
  const int border = board_border(evidence.tags);
  std::map<int, std::size_t> read;  // tags, for each corner separation
  for (const auto& [print, tags] : evidence.tags) if (print.first == border) read[print.second] = tags;
  int best_sep = read.begin()->first;
  if (read.count(0) && read.count(1)) {
    constexpr std::size_t kAlmostNone = 20;
    const PrintFit fit = evidence.typical_fit();
    const auto [few, many] = std::minmax(fit.found[0], fit.found[1]);
    const std::size_t joined = read[0], separated = read[1];
    if (many >= kMinPrintBlocks && kAlmostNone * few <= many) {
      best_sep = fit.found[1] > fit.found[0] ? 1 : 0;
    } else if (std::min(fit.blocks[0], fit.blocks[1]) >= kMinPrintBlocks) {
      best_sep = fit.px[1] < fit.px[0] ? 1 : 0;
    } else {  // hardly anything seen: the rule before KI-17
      best_sep = separated >= 2 * std::max<std::size_t>(1, joined) ? 1 : 0;
    }
  }
  grid.border_decided = grid.border_decided || grid.tag_border_bits == 0;
  grid.corners_decided = grid.corners_decided || grid.separate_corners < 0;
  grid.tag_border_bits = border;
  grid.separate_corners = best_sep;
  return grid;
}

Result<targets::TargetConfig> resolve_target(const targets::TargetConfig& target, std::size_t count,
                                             const std::function<cv::Mat(std::size_t)>& gray_image,
                                             const CancelToken& cancel, const ProgressFn& progress, Json* probe, bool fast, int threads) {
  const auto* grid = std::get_if<targets::AprilGrid>(&target);
  if (!grid || (grid->tag_border_bits != 0 && grid->separate_corners >= 0)) return target;
  // A physical board has one tag border width and one print style: decide both once per run
  // by decoding a few frames with each candidate and keeping the best.
  progress({"probe", "probing AprilGrid tag border width and corner separation", -1});
  const auto sample = spread(count, 20);
  auto seen = probe_open_prints(*grid, sample.size(), [&](std::size_t k) { return gray_image(sample[k]); }, cancel, fast, threads);
  if (!seen.ok()) return seen.error();
  const targets::AprilGrid out = decide_print(*grid, seen.value());
  if (probe) {
    Json tags = Json::object();
    for (const auto& [print, n] : seen.value().tags) tags["border" + std::to_string(print.first) + "_separate" + std::to_string(print.second)] = n;
    const auto fit = seen.value().typical_fit();
    *probe = {{"tags", tags}, {"fit_blocks", {{"separate0", fit.blocks[0]}, {"separate1", fit.blocks[1]}}}, {"fit_px", {{"separate0", fit.px[0]}, {"separate1", fit.px[1]}}}, {"chosen", {{"tag_border_bits", out.tag_border_bits}, {"separate_corners", out.separate_corners}}}};
  }
  return targets::TargetConfig{out};
}

Result<DetectionBatch> detect_frames(const std::vector<data::ImageFrame>& frames, const std::vector<std::size_t>& picked,
                                     const targets::TargetConfig& target, int threads, const CancelToken& cancel,
                                     const ProgressFn& progress) {
  DetectionBatch out;
  out.detections.resize(picked.size());
  std::mutex mu;
  std::atomic<std::size_t> next{0}, finished{0};
  std::atomic<bool> error{false};
  std::string error_msg;
  const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
  const unsigned nthreads = threads > 0 ? static_cast<unsigned>(threads) : std::min(hw, 8u);
  auto worker = [&] {
    auto d = targets::make_detector(target);
    if (!d.ok()) {
      error = true;
      std::lock_guard<std::mutex> g(mu);
      error_msg = d.error().to_string();
      return;
    }
    for (;;) {
      const std::size_t k = next.fetch_add(1);
      if (k >= picked.size() || cancel.requested() || error) break;
      try {  // an exception that leaves a thread ends the program
        cv::Mat gray = data::read_gray(frames[picked[k]].path);
        if (!gray.empty()) {
          {
            std::lock_guard<std::mutex> g(mu);
            if (out.image_size.area() == 0) out.image_size = gray.size();
          }
          out.detections[k] = d.value()->detect(gray);
        }
      } catch (const std::exception& e) {
        std::lock_guard<std::mutex> g(mu);
        error_msg = "cannot search " + frames[picked[k]].path.string() + ": " + e.what();
        error = true;
        return;
      }
      finished.fetch_add(1);
    }
  };
  std::vector<std::thread> pool;
  for (unsigned i = 0; i < nthreads; ++i) pool.emplace_back(worker);
  while (finished.load() < picked.size() && !cancel.requested() && !error) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    progress({"detect", "detecting targets: " + std::to_string(finished.load()) + "/" + std::to_string(picked.size()) + " frames",
              static_cast<double>(finished.load()) / static_cast<double>(picked.size())});
  }
  for (auto& t : pool) t.join();
  if (error) return make_error("detect.error", error_msg);
  return out;
}

AlgorithmInfo make_info() {
  AlgorithmInfo info;
  info.id = kAlgorithmId;
  info.version = kAlgorithmVersion;
  info.kind = "camera_intrinsics";
  info.title = "Camera intrinsics (target-based, OpenCV)";
  info.description =
      "Detects a checkerboard or AprilGrid, solves pinhole-radtan (OpenCV calibrateCamera, k3 fixed) "
      "or pinhole-equi (OpenCV fisheye), rejects outlier views and re-solves.";
  info.sensors = {{model::SensorRole::Camera, "camera"}};
  info.recording =
      "The target moved over the whole image: centre, edges and corners, near and far, tilted in every direction; "
      "the target sharp (no motion blur) in the frames used.";
  info.data_requirements = {{0, "independent_frames", DataRequirement::Measure::Samples, "frames with the whole target visible"}};
  info.settings = {
      {"camera_model", "enum", "pinhole-radtan", {"pinhole-radtan", "pinhole-equi"}, false,
       "Projection + distortion model"},
      {"target", "object", Json(), {}, false, "Calibration target (checkerboard, aprilgrid, or checkerboard_set: one view per board)"},
      {"stream", "string", "", {}, true, "Image stream; empty = stream bound to the task sensor"},
      {"max_detect_frames", "int", 300, {}, true, "Frames searched for the target (evenly spaced; 0 = all)"},
      {"max_views", "int", 50, {}, true, "Maximum views passed to the solver (evenly spaced in time)"},
      {"min_points_per_view", "int", 12, {}, true, "Minimum detected corners for a view to be used"},
      {"outlier_factor", "number", kOutlierFactor, {}, true, "Views with RMS above factor x median are dropped"},
      {"threads", "int", 0, {}, true, "Detection threads (0 = automatic)"},
      {"estimate_k3", "bool", false, {}, true,
       "pinhole-radtan only: also estimate k3 (OpenCV 5-coefficient form; not representable in Kalibr radtan)"},
      {"frames", "object", Json::array(), {}, true,
       "Explicit frames (image paths relative to the dataset root), e.g. accepted in the capture window; empty = "
       "max_detect_frames evenly spread"},
  };
  info.validator_id = kValidatorId;
  info.checks = {
      {"result_valid", "Intrinsics finite, principal point inside image", CheckClass::Mandatory, Json(), "", "", false, true},
      {"min_views", "Calibration views used", CheckClass::Mandatory, 10, ">=", "views", true, true},
      {"independent_frames", "Distinct images among the calibration views (boards in one image are one frame)", CheckClass::Mandatory,
       10, ">=", "frames", true, true},
      {"pose_diversity", "Target tilt spread, weakest direction", CheckClass::Required, 5.0, ">=", "deg", true, true},
      {"radial_coverage", "Data reaches the outer band of the area of use (radius supported by two separate holds of the board + one grid cell)",
       CheckClass::Required, Json(), ">=", "px", true, true},
      {"distortion_monotonic", "Distortion monotonic (model invertible) over the area of use", CheckClass::Required, Json(), "", "",
       false, true},
      {"distortion_monotonic_corners", "Distortion monotonic out to the image corners (information)", CheckClass::Advisory, Json(),
       "", "", false, true},
      {"rms_px", "Reprojection RMS (calibration views)", CheckClass::Required, 1.0, "<=", "px", true, true},
      {"holdout_rms_px", "Reprojection RMS on held-out data (intrinsics fixed)", CheckClass::Required, 1.5, "<=", "px", true, true},
      {"coverage_fraction", "Valid image area covered by corners (8x6 grid cells within the lit radius)", CheckClass::Required, 0.4,
       ">=", "fraction", true, true},
      {"max_view_rms_px", "Worst single-view RMS", CheckClass::Optional, 2.0, "<=", "px", true, false},
      {"focal_std_ratio", "Focal length std / focal length", CheckClass::Advisory, 0.01, "<=", "ratio", true, true},
      {"aspect_ratio_deviation", "|fx/fy - 1|", CheckClass::Advisory, 0.05, "<=", "ratio", true, true},
      {"extrapolation_ratio", "Area-of-use radius / radius supported by the data (distortion used beyond the data)", CheckClass::Advisory,
       1.5, "<=", "ratio", true, true},
      {kBoardShapeCheck, "Bend of the board, along its rows or its columns", CheckClass::Advisory, kBentBoardMm, "<=", "mm", false, true},
  };
  return info;
}

void register_builtin(Registry& reg) {
  reg.add(std::make_shared<CameraIntrinsicsAlgorithm>());
  reg.add(std::make_shared<ReprojectionValidator>());
}

}  // namespace mscal::algorithms::camera_intrinsics
