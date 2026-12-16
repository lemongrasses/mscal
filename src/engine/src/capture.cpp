#include "mscal/engine/capture.hpp"

#include <algorithm>
#include <thread>
#include <optional>
#include <mutex>
#include <functional>
#include <atomic>
#include <cmath>
#include <map>

#include <opencv2/imgcodecs.hpp>

#include "camera_intrinsics/camera_intrinsics.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/data/pixel_format.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/targets/target.hpp"
#include "sample_gray.hpp"

namespace mscal::engine {
namespace {

using model::Json;
constexpr int kFastWidth = 1400;  // live images from this width on are searched at half size
constexpr double kRange[4] = {0.7, 0.7, 0.4, 0.5};  // ROS camera_calibration param_ranges

double l1(const BoardParams& a, const BoardParams& b) {
  return std::abs(a.x - b.x) + std::abs(a.y - b.y) + std::abs(a.size - b.size) + std::abs(a.skew - b.skew);
}

// Outer corners of the detected grid from the board coordinates of the detected points.
std::array<std::array<float, 2>, 4> outline(const targets::TargetConfig& t, const targets::Detection& d) {
  double best[4] = {1e300, -1e300, -1e300, 1e300};  // min(x+y), max(x-y), max(x+y), min(x-y)
  std::array<std::array<float, 2>, 4> out{};
  for (std::size_t i = 0; i < d.ids.size(); ++i) {
    const auto o = targets::object_point(t, d.ids[i]);
    const double s = o[0] + o[1], m = o[0] - o[1];
    const std::array<float, 2> p{static_cast<float>(d.image_points[i][0]), static_cast<float>(d.image_points[i][1])};
    if (s < best[0]) best[0] = s, out[0] = p;
    if (m > best[1]) best[1] = m, out[1] = p;
    if (s > best[2]) best[2] = s, out[2] = p;
    if (m < best[3]) best[3] = m, out[3] = p;
  }
  return out;
}

BoardParams params(const std::array<std::array<float, 2>, 4>& q, const std::vector<std::array<float, 2>>& pts, int w, int h) {
  const auto sub = [](const std::array<float, 2>& a, const std::array<float, 2>& b) {
    return std::array<double, 2>{static_cast<double>(a[0]) - b[0], static_cast<double>(a[1]) - b[1]};
  };
  // Area of the quadrilateral up-left, up-right, down-right, down-left (ROS _calculate_area).
  const auto a = sub(q[1], q[0]), b = sub(q[2], q[1]), c = sub(q[3], q[2]);
  const std::array<double, 2> p{b[0] + c[0], b[1] + c[1]}, r{a[0] + b[0], a[1] + b[1]};
  const double area = std::abs(p[0] * r[1] - p[1] * r[0]) / 2.0;
  // Skew: angle at up-right between up-left and down-right (ROS _calculate_skew).
  const auto u = sub(q[0], q[1]), v = sub(q[2], q[1]);
  const double ang = std::acos(std::clamp((u[0] * v[0] + u[1] * v[1]) / (std::hypot(u[0], u[1]) * std::hypot(v[0], v[1]) + 1e-12), -1.0, 1.0));
  double mx = 0, my = 0;
  for (const auto& pt : pts) mx += pt[0], my += pt[1];
  mx /= static_cast<double>(pts.size()), my /= static_cast<double>(pts.size());
  const double border = std::sqrt(area);
  BoardParams bp;
  bp.x = std::clamp((mx - border / 2) / (w - border), 0.0, 1.0);
  bp.y = std::clamp((my - border / 2) / (h - border), 0.0, 1.0);
  bp.size = std::sqrt(area / (static_cast<double>(w) * h));
  bp.skew = std::min(1.0, 2.0 * std::abs(CV_PI / 2 - ang));
  return bp;
}

}  // namespace

struct CaptureSession::Impl {
  std::string dataset_id, stream;
  fs::path root;
  std::vector<data::ImageFrame> frames;
  targets::TargetConfig target;
  Json target_json;
  std::unique_ptr<targets::Detector> detector;
  CaptureOptions opt;
  int width = 0, height = 0;
  std::map<std::size_t, CaptureFrame> cache;
  std::map<std::size_t, std::vector<int>> ids;  // corner ids of the detected frames, as `corners`
  std::vector<std::size_t> accepted;  // in acceptance order

  // The accepted frames the solver will use: in time order, without those the run holds out (the task's default
  // validation data: every n-th frame).
  std::vector<std::size_t> calibration_frames() const {
    std::vector<std::size_t> sorted = accepted, out;
    std::sort(sorted.begin(), sorted.end());
    const model::ValidationDataSpec vd;
    const auto every = static_cast<std::size_t>(std::max(2.0, std::round(1.0 / vd.holdout_fraction)));
    for (std::size_t k = 0; k < sorted.size(); ++k) {
      if (vd.mode == "holdout" && k % every == every / 2) continue;
      out.push_back(sorted[k]);
    }
    return out;
  }
  cv::Mat lit_max;                    // per-pixel maximum of the frames seen (as the validator's lit_maximum)
  double valid_px = -1;               // lit image radius of lit_max; < 0: to be computed
  double valid_x = 0, valid_y = 0;    // centre it was computed about
  bool fast = false;                  // live only: large images are searched at half size
  bool target_resolved = true;        // live only: false until a frame showed how the AprilGrid is printed

  double novelty(const BoardParams& p) const {
    double best = 1e9;
    for (std::size_t i : accepted) best = std::min(best, l1(cache.at(i).params, p));
    return best;
  }

  // Detects the target in one image and caches the frame (the one path for recorded and live frames). With `mu`,
  // several threads may work on different frames, each with its own detector.
  void analyse(std::size_t index, std::int64_t timestamp_ns, const cv::Mat& gray, std::string path, std::string relative_path,
               targets::Detector& det, std::mutex* mu = nullptr) {
    CaptureFrame cf;
    cf.index = index;
    cf.timestamp_ns = timestamp_ns;
    cf.path = std::move(path);
    cf.relative_path = std::move(relative_path);
    // Lit image area (validator 1.2): maximum over every frame read, blurred as lit_maximum does.
    const cv::Mat lit = algorithms::camera_intrinsics::lit_maximum({gray});
    const auto d = det.detect(gray);
    std::unique_lock<std::mutex> lock;
    if (mu) lock = std::unique_lock<std::mutex>(*mu);
    if (!lit.empty() && (lit_max.empty() || lit_max.size() == lit.size())) {
      if (lit_max.empty()) lit_max = lit;
      else cv::max(lit_max, lit, lit_max);
      valid_px = -1;
    }
    for (const auto& p : d.image_points) cf.corners.push_back({static_cast<float>(p[0]), static_cast<float>(p[1])});
    cf.detected = static_cast<int>(d.ids.size()) >= opt.min_corners;
    if (cf.detected) {
      cf.outline = outline(target, d);
      cf.params = params(cf.outline, cf.corners, gray.cols, gray.rows);
      ids[index] = d.ids;
    }
    cache.emplace(index, std::move(cf));
  }
};

// 8-bit gray of a sample as a device delivers it.
Result<cv::Mat> sample_gray(const devices::ImageSample& s, const std::string& stated) {
  if (s.encoding == "png" || s.encoding == "jpeg") {
    const cv::Mat g = data::decode_gray(s.data, stated);
    if (g.empty()) return make_error("capture.input", "an image of stream " + s.stream + " cannot be decoded");
    return g;
  }
  const auto f = data::parse_pixel_format(s.encoding);
  if (!f) return make_error("capture.input", "unknown pixel format '" + s.encoding + "'");
  const std::size_t bytes = static_cast<std::size_t>(std::max(0, s.width)) * static_cast<std::size_t>(std::max(0, s.height)) *
                            static_cast<std::size_t>(f->channels * f->bytes_per_value());
  if (bytes == 0 || s.data.size() != bytes) return make_error("capture.input", "an image of stream " + s.stream + " has the wrong size");
  const cv::Mat stored(s.height, s.width, CV_MAKETYPE(f->bits > 8 ? CV_16U : CV_8U, f->channels),
                       const_cast<std::uint8_t*>(s.data.data()));
  const cv::Mat g = data::to_gray(stored, *f);
  if (g.empty()) return make_error("capture.input", "a " + s.encoding + " image cannot be converted");
  return g.data == stored.data ? g.clone() : g;  // never a view of the caller's pixels
}

namespace {

// The target of a capture session: one board.
Result<targets::TargetConfig> single_board(const Json& target) {
  auto t = targets::from_json(target);
  if (!t.ok()) return t.error();
  if (std::holds_alternative<targets::CheckerboardSet>(t.value())) {
    return make_error("capture.input", "the capture window needs a single-board target, not checkerboard_set");
  }
  return t;
}

}  // namespace

CaptureSession::CaptureSession(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
CaptureSession::~CaptureSession() = default;

Result<std::unique_ptr<CaptureSession>> CaptureSession::open(Engine& engine, const std::string& dataset_id,
                                                             const std::string& stream, const Json& target,
                                                             CaptureOptions options) {
  auto impl = std::make_unique<Impl>();
  impl->opt = options;
  auto d = engine.store().dataset(dataset_id);
  if (!d.ok()) return d.error();
  impl->dataset_id = dataset_id;
  impl->root = engine.store().resolve_dataset_path(d.value());
  auto reader = data::open_reader(d.value().reader, impl->root);
  if (!reader.ok()) return reader.error();
  impl->stream = stream;
  if (impl->stream.empty()) {
    for (const auto& s : reader.value()->streams()) {
      if (s.kind == "images") {
        impl->stream = s.name;
        break;
      }
    }
  }
  auto frames = reader.value()->image_frames(impl->stream);
  if (!frames.ok()) return frames.error();
  impl->frames = frames.value();
  if (impl->frames.empty()) return make_error("capture.input", "stream '" + impl->stream + "' has no images");
  auto t = single_board(target);
  if (!t.ok()) return t.error();
  algorithms::CancelToken never;
  auto resolved = algorithms::camera_intrinsics::resolve_target(t.value(), impl->frames, never, [](const algorithms::Progress&) {},
                                                                nullptr);
  if (!resolved.ok()) return resolved.error();
  impl->target = resolved.value();
  impl->target_json = targets::to_json(impl->target);
  auto det = targets::make_detector(impl->target);
  if (!det.ok()) return det.error();
  impl->detector = std::move(det).value();
  const cv::Mat first = data::read_gray(impl->frames.front().path);
  if (first.empty()) return make_error("capture.input", "cannot read " + impl->frames.front().path.string());
  impl->width = first.cols, impl->height = first.rows;
  return std::unique_ptr<CaptureSession>(new CaptureSession(std::move(impl)));
}

Result<std::unique_ptr<CaptureSession>> CaptureSession::live(const Json& target, CaptureOptions options) {
  auto impl = std::make_unique<Impl>();
  impl->opt = options;
  auto t = single_board(target);
  if (!t.ok()) return t.error();
  if (auto v = targets::validate(t.value()); !v.ok()) return v.error();
  impl->target = t.value();
  impl->target_json = targets::to_json(impl->target);
  const auto* grid = std::get_if<targets::AprilGrid>(&impl->target);
  impl->target_resolved = !grid || (grid->tag_border_bits != 0 && grid->separate_corners >= 0);
  auto det = targets::make_detector(impl->target);
  if (!det.ok()) return det.error();
  impl->detector = std::move(det).value();
  return std::unique_ptr<CaptureSession>(new CaptureSession(std::move(impl)));
}

Result<CaptureFrame> CaptureSession::push(const devices::ImageSample& image, const std::string& stated) {
  if (!impl_->dataset_id.empty()) return make_error("capture.state", "this session reads a dataset; frames cannot be added");
  auto g = sample_gray(image, stated);
  if (!g.ok()) return g.error();
  const cv::Mat& gray = g.value();
  if (impl_->frames.empty()) {
    impl_->width = gray.cols, impl_->height = gray.rows;
    impl_->stream = image.stream;
    impl_->fast = gray.cols >= kFastWidth;  // the frames are only looked at here; the recording is read in full later
    if (impl_->fast) {
      auto det = targets::make_detector(impl_->target, true);
      if (!det.ok()) return det.error();
      impl_->detector = std::move(det).value();
    }
  } else if (gray.cols != impl_->width || gray.rows != impl_->height) {
    return make_error("capture.input", "the image size changed from " + std::to_string(impl_->width) + " x " + std::to_string(impl_->height) +
                                           " to " + std::to_string(gray.cols) + " x " + std::to_string(gray.rows));
  }
  if (!impl_->target_resolved) {
    algorithms::CancelToken never;
    auto r = algorithms::camera_intrinsics::resolve_target(impl_->target, 1, [&](std::size_t) { return gray; }, never,
                                                           [](const algorithms::Progress&) {}, nullptr, impl_->fast);
    if (!r.ok()) return r.error();
    auto det = targets::make_detector(r.value(), impl_->fast);
    if (!det.ok()) return det.error();
    // Kept only once a frame shows the target with it; until then every frame is probed again.
    if (static_cast<int>(det.value()->detect(gray).ids.size()) >= impl_->opt.min_corners) {
      impl_->target = r.value();
      impl_->target_json = targets::to_json(impl_->target);
      impl_->detector = std::move(det).value();
      impl_->target_resolved = true;
    }
  }
  const std::size_t index = impl_->frames.size();
  data::ImageFrame f;
  f.timestamp_ns = image.stamp.host_ns;
  impl_->frames.push_back(f);
  impl_->analyse(index, f.timestamp_ns, gray, "", "", *impl_->detector);
  return frame(index);
}

std::size_t CaptureSession::frame_count() const { return impl_->frames.size(); }
int CaptureSession::width() const { return impl_->width; }
int CaptureSession::height() const { return impl_->height; }
const std::string& CaptureSession::dataset_id() const { return impl_->dataset_id; }
const std::string& CaptureSession::stream() const { return impl_->stream; }
const Json& CaptureSession::resolved_target() const { return impl_->target_json; }

Status CaptureSession::preload(const std::vector<std::size_t>& indices, const std::function<bool(std::size_t)>& on_done) {
  if (impl_->dataset_id.empty()) return ok_status();
  std::vector<std::size_t> todo;
  for (std::size_t i : indices) {
    if (i < impl_->frames.size() && !impl_->cache.count(i)) todo.push_back(i);
  }
  std::mutex mu;
  std::atomic<std::size_t> next{0};
  std::atomic<bool> stop{false};
  std::size_t done = 0;
  std::optional<Error> error;
  // Half of the computer: a rig's drivers and recorder run beside this.
  const std::size_t n = std::min<std::size_t>(std::clamp(std::thread::hardware_concurrency() / 2, 1u, 8u), todo.size());
  std::vector<std::thread> pool;
  for (std::size_t t = 0; t < n; ++t) {
    pool.emplace_back([&] {
      const auto give_up = [&](Error e) {
        std::lock_guard<std::mutex> lock(mu);
        if (!error) error = std::move(e);
        stop = true;
      };
      auto det = targets::make_detector(impl_->target);
      if (!det.ok()) return give_up(det.error());
      for (std::size_t k; !stop && (k = next++) < todo.size();) {
        const auto& f = impl_->frames[todo[k]];
        const cv::Mat gray = data::read_gray(f.path);
        if (gray.empty()) return give_up(make_error("capture.io", "cannot read " + f.path.string()));
        impl_->analyse(todo[k], f.timestamp_ns, gray, f.path.string(), fs::relative(f.path, impl_->root).generic_string(), *det.value(), &mu);
        std::lock_guard<std::mutex> lock(mu);
        if (on_done && !on_done(++done)) stop = true;
      }
    });
  }
  for (auto& t : pool) t.join();
  if (error) return *error;
  return ok_status();
}

Result<CaptureFrame> CaptureSession::frame(std::size_t index) {
  if (index >= impl_->frames.size()) return make_error("capture.range", "frame index out of range");
  auto it = impl_->cache.find(index);
  if (it == impl_->cache.end()) {
    const auto& f = impl_->frames[index];
    const cv::Mat gray = data::read_gray(f.path);
    if (gray.empty()) return make_error("capture.io", "cannot read " + f.path.string());
    impl_->analyse(index, f.timestamp_ns, gray, f.path.string(), fs::relative(f.path, impl_->root).generic_string(), *impl_->detector);
    it = impl_->cache.find(index);
  }
  CaptureFrame out = it->second;
  out.accepted = std::find(impl_->accepted.begin(), impl_->accepted.end(), index) != impl_->accepted.end();
  out.novelty = out.detected ? impl_->novelty(out.params) : 0.0;
  return out;
}

Result<bool> CaptureSession::offer(std::size_t index) {
  auto f = frame(index);
  if (!f.ok()) return f.error();
  if (!f.value().detected || f.value().accepted || f.value().novelty <= impl_->opt.min_novelty) return false;
  impl_->accepted.push_back(index);
  return true;
}

Status CaptureSession::accept(std::size_t index) {
  auto f = frame(index);
  if (!f.ok()) return f.error();
  if (!f.value().detected) return make_error("capture.reject", "no board detected in this frame");
  if (!f.value().accepted) impl_->accepted.push_back(index);
  return ok_status();
}

void CaptureSession::reject(std::size_t index) {
  auto& a = impl_->accepted;
  a.erase(std::remove(a.begin(), a.end(), index), a.end());
}

CaptureCoverage CaptureSession::coverage() const {
  CaptureCoverage c;
  c.accepted = impl_->accepted.size();
  if (impl_->accepted.empty()) return c;
  BoardParams lo{1e9, 1e9, 0.0, 0.0}, hi{-1e9, -1e9, -1e9, -1e9};  // ROS: no reward for small size / skew
  for (std::size_t i : impl_->accepted) {
    const auto& p = impl_->cache.at(i).params;
    lo.x = std::min(lo.x, p.x), lo.y = std::min(lo.y, p.y);
    hi.x = std::max(hi.x, p.x), hi.y = std::max(hi.y, p.y), hi.size = std::max(hi.size, p.size), hi.skew = std::max(hi.skew, p.skew);
  }
  c.x_min = lo.x, c.x_max = hi.x, c.y_min = lo.y, c.y_max = hi.y;
  c.x = std::min((hi.x - lo.x) / kRange[0], 1.0);
  c.y = std::min((hi.y - lo.y) / kRange[1], 1.0);
  c.size = std::min((hi.size - lo.size) / kRange[2], 1.0);
  c.skew = std::min((hi.skew - lo.skew) / kRange[3], 1.0);
  c.good_enough = c.accepted >= 40 || (c.x >= 1.0 && c.y >= 1.0 && c.size >= 1.0 && c.skew >= 1.0);
  return c;
}

const char* to_string(RadialReach::State s) {
  switch (s) {
    case RadialReach::State::NoData: return "no_data";
    case RadialReach::State::Reached: return "reached";
    case RadialReach::State::Tolerated: return "tolerated";
    case RadialReach::State::Short: return "short";
  }
  return "?";
}

void CaptureSession::set_declared_area(double radius_px) { impl_->opt.declared_area_px = std::max(0.0, radius_px); }

RadialReach CaptureSession::radial_reach(const TrialFit* trial) const {
  namespace ci = algorithms::camera_intrinsics;
  RadialReach r;
  const cv::Size size(impl_->width, impl_->height);
  r.centre_x = impl_->width / 2.0, r.centre_y = impl_->height / 2.0;
  if (trial && trial->solved) r.centre_x = trial->cx, r.centre_y = trial->cy;
  r.corner_px = ci::corner_radius_px(r.centre_x, r.centre_y, size);
  r.cell_px = ci::grid_cell_px(size);
  if (impl_->valid_px < 0 || impl_->valid_x != r.centre_x || impl_->valid_y != r.centre_y) {
    impl_->valid_px = ci::valid_image_radius(impl_->lit_max, r.centre_x, r.centre_y, size);
    impl_->valid_x = r.centre_x, impl_->valid_y = r.centre_y;
  }
  r.valid_image_px = impl_->valid_px;
  r.declared = impl_->opt.declared_area_px > 0;
  r.area_px = r.declared ? std::min(impl_->opt.declared_area_px, r.corner_px) : r.valid_image_px;
  // Supported radius as the validator computes it: one view per accepted frame, over the calibration views only.
  std::vector<ci::View> views;
  for (std::size_t i : impl_->calibration_frames()) {
    ci::View v;
    v.frame_index = static_cast<int>(i);
    for (const auto& c : impl_->cache.at(i).corners) {
      v.image_points.emplace_back(c[0], c[1]);
      const bool right = c[0] >= r.centre_x, down = c[1] >= r.centre_y;
      auto& q = r.quarter_px[down ? (right ? 2 : 3) : (right ? 1 : 0)];
      q = std::max(q, std::hypot(c[0] - r.centre_x, c[1] - r.centre_y));
    }
    views.push_back(std::move(v));
  }
  r.supported_px = ci::supported_radius_px(r.centre_x, r.centre_y, views);
  r.covered = ci::coverage_fraction_within(views, size, r.centre_x, r.centre_y, r.valid_image_px);
  if (r.supported_px <= 0) return r;  // NoData
  r.extrapolated_px = std::max(0.0, r.area_px - r.supported_px);
  r.extrapolation_ratio = r.area_px / r.supported_px;
  r.state = r.supported_px >= r.area_px              ? RadialReach::State::Reached
            : r.supported_px + r.cell_px >= r.area_px ? RadialReach::State::Tolerated
                                                      : RadialReach::State::Short;
  return r;
}

std::function<TrialFit()> CaptureSession::trial_job() const {
  namespace ci = algorithms::camera_intrinsics;
  std::vector<ci::View> views;
  for (std::size_t i : impl_->calibration_frames()) {
    const auto& f = impl_->cache.at(i);
    ci::View v;
    v.frame_index = static_cast<int>(i);
    v.ids = impl_->ids.at(i);
    for (std::size_t k = 0; k < v.ids.size(); ++k) {
      v.image_points.emplace_back(f.corners[k][0], f.corners[k][1]);
      const auto o = targets::object_point(impl_->target, v.ids[k]);
      v.object_points.emplace_back(static_cast<float>(o[0]), static_cast<float>(o[1]), static_cast<float>(o[2]));
    }
    views.push_back(std::move(v));
  }
  return [views = std::move(views), size = cv::Size(impl_->width, impl_->height)]() mutable {
    TrialFit t;
    if (views.size() < 8) return t;
    t.views = views.size();
    const auto posed = [](std::vector<ci::View>& v) {
      v.erase(std::remove_if(v.begin(), v.end(), [](const ci::View& x) { return !x.has_pose; }), v.end());
    };
    auto sr = ci::solve("pinhole-radtan", size, views);
    if (!sr.ok || sr.per_view_rms.size() != views.size()) return t;
    // Outlier views, with the run's rule and its default factor.
    std::vector<double> sorted = sr.per_view_rms;
    std::nth_element(sorted.begin(), sorted.begin() + static_cast<std::ptrdiff_t>(sorted.size() / 2), sorted.end());
    const double limit = std::max(3.0 * sorted[sorted.size() / 2], 0.5);
    std::vector<ci::View> kept;
    for (std::size_t i = 0; i < views.size(); ++i) {
      if (views[i].has_pose && sr.per_view_rms[i] <= limit) kept.push_back(views[i]);
    }
    if (kept.size() >= 6 && kept.size() < views.size()) {
      views = std::move(kept);
      sr = ci::solve("pinhole-radtan", size, views);
      if (!sr.ok) return t;
    }
    posed(views);
    if (views.size() < 6) return t;
    t.views = views.size();
    t.solved = true;
    t.tilt_deg = ci::tilt_spread_deg(views);
    t.rms_px = ci::rms_error(sr.camera, views, nullptr);
    t.cx = sr.camera.cx, t.cy = sr.camera.cy;
    return t;
  };
}

std::vector<std::size_t> CaptureSession::accepted() const { return impl_->accepted; }

Json CaptureSession::task_settings(const Json& base) const {
  Json s = base.is_object() ? base : Json::object();
  s["target"] = impl_->target_json;
  Json frames = Json::array();
  std::vector<std::size_t> sorted = impl_->accepted;
  std::sort(sorted.begin(), sorted.end());
  for (std::size_t i : sorted) frames.push_back(impl_->cache.at(i).relative_path);
  s["frames"] = frames;
  s["max_views"] = std::max<int>(s.value("max_views", 50), static_cast<int>(sorted.size()));
  if (!impl_->stream.empty()) s["stream"] = impl_->stream;
  return s;
}

Json CaptureSession::task_thresholds(const Json& base) const {
  Json t = base.is_object() ? base : Json::object();
  if (impl_->opt.declared_area_px > 0) t["radial_coverage"] = impl_->opt.declared_area_px;
  return t;
}

}  // namespace mscal::engine
