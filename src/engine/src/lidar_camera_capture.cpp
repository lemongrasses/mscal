#include "mscal/engine/lidar_camera_capture.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <set>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include "area_of_use.hpp"                          // the run's area of use (private)
#include "camera_intrinsics/camera_intrinsics.hpp"  // camera model, PnP, spread, target resolution (private)
#include "lidar_camera/planes.hpp"                   // normal_diversity (private)
#include "mscal/data/dataset_reader.hpp"
#include "mscal/data/pixel_format.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/targets/target.hpp"

namespace mscal::engine {
namespace {

namespace ci = algorithms::camera_intrinsics;
constexpr const char* kAlgorithm = "lidar_camera.target_planes";
constexpr std::size_t kMinCorners = 12;  // as the run: boards with fewer corners are not posed
constexpr std::size_t kMaxLidarPx = 40000;

}  // namespace

struct LidarCameraCaptureSession::Impl {
  std::string dataset_id;
  std::vector<data::ImageFrame> frames;
  std::vector<data::CloudFrame> scans;
  targets::TargetConfig target;
  model::Json target_json;
  std::unique_ptr<targets::Detector> detector;
  std::optional<ci::CameraModel> cam;
  cv::Matx33d prior_R = cv::Matx33d::eye();
  cv::Vec3d prior_t{0, 0, 0};
  double max_range = 30.0, max_view_rms = 1.0;
  std::set<std::size_t> searched;
  double required_diversity = 0.1;
  std::size_t required_boards = 3;
  std::map<std::size_t, LidarCameraFrame> cache;
  std::string area_source = "none";
  double area_r = 0, area_cx = 0, area_cy = 0;
  bool external = false;

  std::size_t nearest_scan(std::int64_t t) const {
    if (t == 0 || scans.empty() || scans.front().timestamp_ns == 0) return 0;
    std::size_t best = 0;
    for (std::size_t k = 1; k < scans.size(); ++k) {
      if (std::llabs(scans[k].timestamp_ns - t) < std::llabs(scans[best].timestamp_ns - t)) best = k;
    }
    return best;
  }
};

LidarCameraCaptureSession::LidarCameraCaptureSession(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
LidarCameraCaptureSession::~LidarCameraCaptureSession() = default;

Result<std::unique_ptr<LidarCameraCaptureSession>> LidarCameraCaptureSession::open(
    Engine& engine, const std::string& dataset_id, const std::string& camera_stream, const std::string& lidar_stream,
    const model::Json& settings, const std::string& camera_sensor, const std::map<std::string, std::string>& input_sources,
    const model::Task* task) {
  auto impl = std::make_unique<Impl>();
  impl->dataset_id = dataset_id;
  auto d = engine.store().dataset(dataset_id);
  if (!d.ok()) return d.error();
  auto reader = data::open_reader(d.value().reader, engine.store().resolve_dataset_path(d.value()));
  if (!reader.ok()) return reader.error();
  auto frames = reader.value()->image_frames(camera_stream);
  if (!frames.ok()) return frames.error();
  impl->frames = frames.value();
  auto scans = reader.value()->cloud_frames(lidar_stream);
  if (!scans.ok()) return scans.error();
  impl->scans = scans.value();
  if (impl->frames.empty() || impl->scans.empty()) return make_error("capture.input", "camera or LiDAR stream is empty");
  // Settings as the run reads them.
  const model::Json s = settings.is_object() ? settings : model::Json::object();
  if (!s.contains("target") || s["target"].is_null()) return make_error("capture.input", "choose the calibration target first");
  auto t = targets::from_json(s["target"]);
  if (!t.ok()) return t.error();
  algorithms::CancelToken never;
  auto resolved = ci::resolve_target(t.value(), impl->frames, never, [](const algorithms::Progress&) {}, nullptr);
  if (!resolved.ok()) return resolved.error();
  impl->target = resolved.value();
  impl->target_json = targets::to_json(impl->target);
  auto det = targets::make_detector(impl->target);
  if (!det.ok()) return det.error();
  impl->detector = std::move(det).value();
  try {
    if (s.contains("initial_T_cam_lidar")) {
      const auto& p = s["initial_T_cam_lidar"];
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) impl->prior_R(r, c) = p.at("rotation").at(static_cast<std::size_t>(r)).at(static_cast<std::size_t>(c)).get<double>();
        impl->prior_t[r] = p.at("translation").at(static_cast<std::size_t>(r)).get<double>();
      }
    } else {  // the algorithm's default: camera right-down-forward from LiDAR forward-left-up
      impl->prior_R = cv::Matx33d(0, -1, 0, 0, 0, -1, 1, 0, 0);
    }
  } catch (const std::exception& e) {
    return make_error("capture.input", std::string("initial_T_cam_lidar: ") + e.what());
  }
  impl->max_range = s.value("max_range_m", 30.0);
  impl->max_view_rms = s.value("max_view_rms_px", 1.0);
  for (std::size_t k : ci::spread(impl->frames.size(), static_cast<std::size_t>(std::max(0, s.value("max_detect_frames", 5))))) {
    impl->searched.insert(k);
  }
  // Intrinsics as a run binds them: the external set the task names, else the camera's Active result.
  model::Json intrinsics, area;
  if (const auto it = input_sources.find("intrinsics"); it != input_sources.end() && !it->second.empty()) {
    impl->external = true;
    if (auto p = engine.store().parameters(it->second); p.ok()) intrinsics = p.value().values;
  } else {
    const std::string key = model::slot_key("camera_intrinsics", {camera_sensor});
    for (const auto& sl : engine.active_slots(false)) {
      if (sl.slot_key == key && sl.reasons.empty()) {
        intrinsics = sl.run.result;
        if (sl.validation.data.contains("area_of_use")) area = sl.validation.data["area_of_use"];
      }
    }
  }
  if (!intrinsics.is_null()) {
    if (auto c = ci::CameraModel::from_json(intrinsics); c.ok()) impl->cam = c.value();
  }
  // Area of use as the run applies it (validated area of the Active intrinsics, narrowed or declared by the
  // task's intrinsics_area_px; external intrinsics have none validated).
  if (impl->cam) {
    model::InputBinding binding;
    binding.area_of_use = area;
    const auto a = algorithms::area::area_of_use(binding, impl->cam->cx, impl->cam->cy, s.value("intrinsics_area_px", 0.0));
    impl->area_source = a.source, impl->area_r = a.radius_px, impl->area_cx = a.cx, impl->area_cy = a.cy;
  }
  // Thresholds of the existing checks: the task's acceptance settings, else the defaults.
  if (auto algo = engine.registry().algorithm(kAlgorithm)) {
    auto thr = [&](const char* id, double fallback) {
      if (task && task->acceptance.thresholds.contains(id) && task->acceptance.thresholds[id].is_number()) {
        return task->acceptance.thresholds[id].get<double>();
      }
      const auto* chk = algorithms::find_check(algo->info(), id);
      return chk && chk->default_threshold.is_number() ? chk->default_threshold.get<double>() : fallback;
    };
    impl->required_boards = static_cast<std::size_t>(std::llround(thr("board_planes", 3)));
    impl->required_diversity = thr("normal_diversity", 0.1);
  }
  return std::unique_ptr<LidarCameraCaptureSession>(new LidarCameraCaptureSession(std::move(impl)));
}

const std::string& LidarCameraCaptureSession::dataset_id() const { return impl_->dataset_id; }
std::size_t LidarCameraCaptureSession::frame_count() const { return impl_->frames.size(); }

Result<LidarCameraFrame> LidarCameraCaptureSession::frame(std::size_t index) {
  auto& im = *impl_;
  if (index >= im.frames.size()) return make_error("capture.range", "frame index out of range");
  if (const auto it = im.cache.find(index); it != im.cache.end()) return it->second;
  const auto& f = im.frames[index];
  const cv::Mat gray = data::read_gray(f.path);
  if (gray.empty()) return make_error("capture.io", "cannot read " + f.path.string());
  LidarCameraFrame out;
  out.index = index;
  out.timestamp_ns = f.timestamp_ns;
  out.path = f.path.string();
  out.searched = im.searched.count(index) > 0;
  // Boards as the run poses them.
  const auto det = im.detector->detect(gray);
  std::map<int, std::vector<std::size_t>> by_board;
  for (std::size_t i = 0; i < det.ids.size(); ++i) by_board[targets::board_of(im.target, det.ids[i])].push_back(i);
  for (const auto& [id, idx] : by_board) {
    CameraBoard b;
    b.id = id;
    for (std::size_t i : idx) b.corners.push_back({static_cast<float>(det.image_points[i][0]), static_cast<float>(det.image_points[i][1])});
    const bool restrict = im.area_source != "none";
    std::size_t within = 0;
    for (std::size_t i : idx) {
      if (!restrict || std::hypot(det.image_points[i][0] - im.area_cx, det.image_points[i][1] - im.area_cy) <= im.area_r) ++within;
    }
    b.corners_beyond = idx.size() - within;
    b.lost_to_area = idx.size() >= kMinCorners && within < kMinCorners;
    if (im.cam && within >= kMinCorners && gray.cols == im.cam->width && gray.rows == im.cam->height) {
      ci::View v;
      for (std::size_t i : idx) {
        if (restrict && std::hypot(det.image_points[i][0] - im.area_cx, det.image_points[i][1] - im.area_cy) > im.area_r) continue;
        v.ids.push_back(det.ids[i]);
        v.image_points.emplace_back(static_cast<float>(det.image_points[i][0]), static_cast<float>(det.image_points[i][1]));
        const auto o = targets::object_point(im.target, det.ids[i]);
        v.object_points.emplace_back(static_cast<float>(o[0]), static_cast<float>(o[1]), static_cast<float>(o[2]));
      }
      if (ci::solve_pose(*im.cam, v)) {
        b.rms_px = ci::rms_error(*im.cam, {v}, nullptr);
        if (b.rms_px <= im.max_view_rms) {
          cv::Matx33d R;
          cv::Rodrigues(v.rvec, R);
          b.posed = true;
          b.normal = {R(0, 2), R(1, 2), R(2, 2)};
          b.distance_m = cv::norm(v.tvec);
        }
      }
    }
    out.boards.push_back(std::move(b));
  }
  // Nearest scan under the coarse prior, for the overlay.
  out.scan = im.nearest_scan(f.timestamp_ns);
  if (f.timestamp_ns != 0 && im.scans[out.scan].timestamp_ns != 0) {
    out.scan_dt_s = static_cast<double>(im.scans[out.scan].timestamp_ns - f.timestamp_ns) * 1e-9;
  }
  if (im.cam) {
    if (auto c = data::read_cloud(im.scans[out.scan].path); c.ok()) {
      std::vector<cv::Point3f> pts;
      std::vector<float> range;
      const std::size_t stride = c.value().points.size() / kMaxLidarPx + 1;
      for (std::size_t i = 0; i < c.value().points.size(); i += stride) {
        const auto& p = c.value().points[i];
        const cv::Vec3d q(p[0], p[1], p[2]);
        const double r = cv::norm(q);
        if (!std::isfinite(r) || r < 0.5 || r > im.max_range) continue;
        const cv::Vec3d pc = im.prior_R * q + im.prior_t;
        if (pc[2] < 0.1) continue;  // behind the camera under the prior, as the run
        pts.emplace_back(static_cast<float>(pc[0]), static_cast<float>(pc[1]), static_cast<float>(pc[2]));
        range.push_back(static_cast<float>(r));
      }
      if (!pts.empty()) {
        const auto px = ci::project(*im.cam, pts, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0));
        for (std::size_t i = 0; i < px.size(); ++i) {
          if (px[i].x < 0 || px[i].y < 0 || px[i].x >= static_cast<float>(gray.cols) || px[i].y >= static_cast<float>(gray.rows)) continue;
          out.lidar_px.push_back({px[i].x, px[i].y, range[i]});
        }
      }
    }
  }
  return im.cache.emplace(index, std::move(out)).first->second;
}

LidarCameraCaptureStatus LidarCameraCaptureSession::status() const {
  const auto& im = *impl_;
  LidarCameraCaptureStatus st;
  st.frames = im.frames.size();
  st.searched = im.searched.size();
  st.scans = im.scans.size();
  st.required_boards = im.required_boards;
  st.required_diversity = im.required_diversity;
  st.intrinsics_known = im.cam.has_value();
  st.area_source = im.area_source;
  st.area_radius_px = im.area_r;
  st.intrinsics_external = im.external;
  // The run picks, among the frames it searches, the one with the most boards (any corners).
  bool have_best = false;
  for (const auto& [k, f] : im.cache) {
    std::size_t posed = 0;
    for (const auto& b : f.boards) posed += b.posed ? 1 : 0;
    if (posed > st.best_any_boards) st.best_any_boards = posed, st.best_any_frame = k;
    if (!f.searched) continue;
    ++st.searched_seen;
    if (!have_best || f.boards.size() > st.boards_detected) {
      have_best = true;
      st.best_frame = k;
      st.boards_detected = f.boards.size();
    }
  }
  if (have_best) {
    std::vector<cv::Vec3d> normals;
    for (const auto& b : im.cache.at(st.best_frame).boards) {
      if (b.posed) normals.emplace_back(b.normal[0], b.normal[1], b.normal[2]);
    }
    st.boards = normals.size();
    for (const auto& b : im.cache.at(st.best_frame).boards) st.boards_lost_to_area += b.lost_to_area ? 1 : 0;
    st.diversity = normals.empty() ? 0.0 : algorithms::lidar_camera::normal_diversity(normals);
  }
  st.enough = st.intrinsics_known && st.searched_seen == st.searched && st.boards >= st.required_boards &&
              st.diversity >= st.required_diversity;
  // What to do, in the user's terms.
  char b[260];
  if (!st.intrinsics_known) {
    st.hints.push_back("No intrinsics for this camera (adopt a camera intrinsics result or bind an external one): "
                       "boards cannot be posed and the LiDAR cannot be drawn into the image.");
  }
  if (st.intrinsics_known && (st.area_source == "none" || st.area_source == "declared")) {
    st.hints.push_back(st.intrinsics_external
                           ? "The task binds external intrinsics: they have no validated area of use, so the validation will be "
                             "Inconclusive (and LiDAR-camera results are candidates only). Calibrate, validate and adopt the "
                             "intrinsics with mscal."
                           : "The adopted intrinsics carry no validated area of use (validated before validator 1.2): validate them "
                             "again, or the validation will be Inconclusive.");
  }
  if (st.boards_lost_to_area > 0) {
    std::snprintf(b, sizeof(b), "%zu boards keep fewer than 12 corners inside the intrinsics' area of use (r <= %.0f px) and will "
                  "not be posed: move them nearer the image centre.", st.boards_lost_to_area, st.area_radius_px);
    st.hints.push_back(b);
  }
  if (st.searched_seen < st.searched) {
    std::snprintf(b, sizeof(b), "Look at the frames the run searches: %zu of %zu seen (marked in the frame counter).", st.searched_seen,
                  st.searched);
    st.hints.push_back(b);
  }
  if (have_best && st.intrinsics_known) {
    if (st.boards < st.required_boards) {
      std::snprintf(b, sizeof(b), "%zu boards posed in the best searched frame (needs %zu): place more boards, fully in view and sharp.",
                    st.boards, st.required_boards);
      st.hints.push_back(b);
    }
    if (st.boards >= 2 && st.diversity < st.required_diversity) {
      std::snprintf(b, sizeof(b),
                    "Board normal diversity %.2f (needs %.2f): turn the boards to different orientations (left, right, up, down).",
                    st.diversity, st.required_diversity);
      st.hints.push_back(b);
    }
    if (st.best_any_boards > st.boards) {
      std::snprintf(b, sizeof(b), "Frame %zu shows %zu posed boards, more than the frames the run searches: raise max_detect_frames.",
                    st.best_any_frame + 1, st.best_any_boards);
      st.hints.push_back(b);
    }
  }
  st.hints.push_back("Boards and diversity are from the camera only. The run counts the boards the LiDAR also sees (drawn under "
                     "the coarse initial extrinsic); its residual, distance-scale and normal-agreement checks show only in the run.");
  return st;
}

model::Json LidarCameraCaptureSession::task_settings(const model::Json& base) const {
  model::Json s = base.is_object() ? base : model::Json::object();
  s["target"] = impl_->target_json;
  return s;
}

}  // namespace mscal::engine
