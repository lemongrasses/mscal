#include "mscal/engine/capture.hpp"

#include <algorithm>
#include <thread>
#include <optional>
#include <mutex>
#include <functional>
#include <limits>
#include <chrono>
#include <future>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <map>
#include <set>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>

#include "camera_intrinsics/camera_intrinsics.hpp"
#include "mscal/core/parse.hpp"
#include "mscal/core/version.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/data/pixel_format.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/targets/target.hpp"
#include "sample_gray.hpp"

namespace mscal::engine {
namespace {

using model::Json;
constexpr int kFastWidth = 1400;  // live images from this width on are searched at half size
constexpr std::size_t kPrintPictures = 8;  // live: how the board is printed counts as decided from this many pictures of it, ...
constexpr std::int64_t kPrintApartNs = 500'000'000;  // ... which are this far apart at least
constexpr std::int64_t kNeighbourNs = 500'000'000;  // choose(): movement is judged between pictures this close
constexpr std::int64_t kJustLostNs = 1'000'000'000, kLatelyNs = 10'000'000'000;  // BoardInPicture::beyond, BoardLately
constexpr std::size_t kLatelyLeast = 10;
constexpr double kRange[4] = {0.7, 0.7, 0.4, 0.5};  // ROS camera_calibration param_ranges

// For trying other numbers on the rig's computer, not for users: how many threads search a recording's pictures after Stop.
// 0: not set, the usual number.
unsigned stated_threads() {
  const char* s = std::getenv("MSCAL_CHECK_THREADS");
  const auto n = s ? parse_int64(s) : std::nullopt;
  return n && *n >= 1 && *n <= 64 ? static_cast<unsigned>(*n) : 0;
}

double l1(const BoardParams& a, const BoardParams& b) {
  return algorithms::camera_intrinsics::pose_distance({a.x, a.y, a.size, a.skew}, {b.x, b.y, b.size, b.skew});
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
  targets::SeenBoards boards{targets::TargetConfig{}};  // in the frames searched
  std::map<std::size_t, algorithms::camera_intrinsics::BoardPose> poses;  // of those frames, as the validator will compute them
  std::vector<std::size_t> accepted;  // in acceptance order
  struct Choice {
    std::string status, reason;
  };
  std::map<std::size_t, Choice> choices;  // "used" exactly for the accepted frames
  Json rule;                              // of choose(), or of the opened task; null: offer()'s
  std::string based_on;                   // the opened task, with its settings and thresholds
  Json task_base = Json::object(), threshold_base = Json::object();
  std::size_t lost_on_opening = 0;
  std::map<std::size_t, std::string> in_run;
  bool by_user = false;                   // the opened task's selection was already changed by hand

  std::string relative(std::size_t index) const { return fs::relative(frames[index].path, root).generic_string(); }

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
  // Live only, when the print is not stated. It is guessed from one picture and decided by all looked at since, spread over
  // the collection as the recording's check spreads its own: the first 20 of EuRoC cam_april say something else than the
  // whole. Counted beside the search; when the answer changes, the accepted pictures are searched again.
  std::optional<targets::AprilGrid> stated;
  algorithms::camera_intrinsics::PrintEvidence print_evidence;
  targets::Detection newest_found;  // in the last picture pushed, by the print in use
  std::size_t print_pictures = 0;  // counted, and showed the board
  std::int64_t print_last_ns = 0;
  std::future<Result<algorithms::camera_intrinsics::PrintEvidence>> print_probe;
  const std::shared_ptr<algorithms::camera_intrinsics::PrintDetectors> print_detectors =
      std::make_shared<algorithms::camera_intrinsics::PrintDetectors>();  // one count runs at a time
  std::map<std::size_t, cv::Mat> kept;  // the accepted pictures
  std::size_t kept_size = 0;            // bytes
  cv::Mat newest;                       // the last one pushed

  static std::size_t bytes(const cv::Mat& m) { return m.total() * m.elemSize(); }
  void keep(std::size_t index) {
    if (!kept.emplace(index, newest).second) return;
    kept_size += bytes(newest);
    while (kept_size > opt.kept_bytes) forget(kept.begin()->first);
  }
  void forget(std::size_t index) {
    const auto it = kept.find(index);
    if (it == kept.end()) return;
    kept_size -= bytes(it->second);
    kept.erase(it);
  }

  Status decide_print(std::int64_t t) {
    namespace ci = algorithms::camera_intrinsics;
    if (!stated || !target_resolved) return ok_status();
    bool counted = false;
    if (print_probe.valid() && print_probe.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      auto r = print_probe.get();
      if (!r.ok()) return r.error();
      for (const auto& [print, tags] : r.value().tags) counted = counted || tags > 0;
      print_evidence.add(r.value());
      print_pictures += counted ? 1 : 0;
    }
    if (!print_probe.valid() && (print_last_ns == 0 || t - print_last_ns >= kPrintApartNs)) {
      // Only what can still change the answer: the search itself has looked for the print in use, and after a few pictures one
      // border of each kind is out.
      const auto& grid = std::get<targets::AprilGrid>(target);
      const ci::Print used{grid.tag_border_bits, grid.separate_corners};
      auto prints = ci::open_prints(*stated, print_pictures >= kPrintPictures ? &print_evidence.tags : nullptr);
      prints.erase(std::remove(prints.begin(), prints.end(), used), prints.end());
      print_last_ns = t;
      print_probe = std::async(std::launch::async, [prints, used, d = print_detectors, found = newest_found, g = *stated, gray = newest, quick = fast] {
        auto r = ci::probe_prints(g, prints, 1, [&](std::size_t) { return gray; }, algorithms::CancelToken(), quick, *d, {{used, found}});
        for (auto it = d->begin(); it != d->end();) {  // about 40 MiB each
          it = std::find(prints.begin(), prints.end(), it->first) == prints.end() ? d->erase(it) : std::next(it);
        }
        return r;
      });
    }
    if (!counted) return ok_status();
    const targets::TargetConfig now{ci::decide_print(*stated, print_evidence)};
    if (targets::to_json(now) == target_json) return ok_status();
    auto det = targets::make_detector(now, fast);
    if (!det.ok()) return det.error();
    target = now;
    target_json = targets::to_json(target);
    detector = std::move(det).value();
    const auto before = std::exchange(accepted, {});
    for (const std::size_t i : before) {
      const auto t_i = cache.at(i).timestamp_ns;
      const auto picture = kept.find(i);
      if (picture == kept.end()) { choices.erase(i); continue; }  // accepted later than it was pushed
      cache.erase(i), ids.erase(i);
      analyse(i, t_i, picture->second, "", "", *detector);
      if (cache.at(i).detected) accepted.push_back(i);
      else choices.erase(i), forget(i);
    }
    return ok_status();
  }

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
    const cv::Mat lit = opt.lit_area ? algorithms::camera_intrinsics::lit_maximum({gray}) : cv::Mat();
    const auto d = det.detect(gray);
    std::unique_lock<std::mutex> lock;
    if (mu) lock = std::unique_lock<std::mutex>(*mu);
    if (stated) newest_found = d;
    boards.add(d);
    if (!lit.empty() && (lit_max.empty() || lit_max.size() == lit.size())) {
      if (lit_max.empty()) lit_max = lit;
      else cv::max(lit_max, lit, lit_max);
      valid_px = -1;
    }
    for (const auto& p : d.image_points) cf.corners.push_back({static_cast<float>(p[0]), static_cast<float>(p[1])});
    cf.detected = static_cast<int>(d.ids.size()) >= opt.min_corners;
    if (cf.detected) {
      namespace ci = algorithms::camera_intrinsics;
      std::vector<cv::Point2f> image;
      std::vector<cv::Point3d> object, stored;  // a run keeps the board coordinates as floats: among equally far corners of a
      for (std::size_t k = 0; k < d.ids.size(); ++k) {  // board seen in part, rounding can choose another one
        const auto o = targets::object_point(target, d.ids[k]);
        object.emplace_back(o[0], o[1], o[2]);
        stored.emplace_back(cv::Point3f(static_cast<float>(o[0]), static_cast<float>(o[1]), static_cast<float>(o[2])));
        image.emplace_back(cf.corners[k][0], cf.corners[k][1]);
      }
      const auto outline = ci::board_outline(object, image);
      for (std::size_t k = 0; k < 4; ++k) cf.outline[k] = {outline[k].x, outline[k].y};
      const auto p = ci::board_pose(outline, image, gray.size());
      cf.params = {p.x, p.y, p.size, p.skew};
      poses[index] = ci::board_pose(ci::board_outline(stored, image), image, gray.size());
      ids[index] = d.ids;
    }
    cache.emplace(index, std::move(cf));
  }

  // ---- how much of the board the pushed pictures show
  std::optional<std::pair<std::int64_t, std::array<bool, 4>>> with_board;  // the newest one with it: when, and beyond which edges it went
  std::deque<std::pair<std::int64_t, bool>> looked;                        // those BoardLately counts: when, and whether cut
  BoardLately lately;

  // How large the board is and where the corners that were not read must be, from a flat fit through those that were. On real pictures two
  // tags place the whole board to 4 % of its width (the rig) or 21 % (EuRoC's wide lens, whose distortion is not known here), 95 times of 100.
  BoardInPicture in_picture(const CaptureFrame& f) const {
    BoardInPicture b;
    const auto* grid = std::get_if<targets::AprilGrid>(&target);
    if (grid) b.needed = BoardInPicture::kGridNeeds;
    if (!f.detected) return b;
    const int all = targets::point_count(target);
    const auto& read = ids.at(f.index);
    b.found = b.in_view = std::min(1.0, static_cast<double>(read.size()) / all);
    const auto print = targets::print_edges(target);
    if (!print) return b;  // several boards: how large they are is not known
    std::vector<bool> known(static_cast<std::size_t>(all));
    std::vector<cv::Point2d> board, image;
    const auto on_board = [&](int id) {
      const auto o = targets::object_point(target, id);
      return cv::Point2d(o[0], o[1]);
    };
    for (std::size_t k = 0; k < read.size(); ++k) {
      known[static_cast<std::size_t>(read[k])] = true;
      board.push_back(on_board(read[k])), image.emplace_back(f.corners[k][0], f.corners[k][1]);
    }
    const cv::Mat fit = cv::findHomography(board, image);
    if (fit.empty()) return b;
    const cv::Matx33d H(fit);
    const double front = (H * cv::Vec3d(board.front().x, board.front().y, 1))[2];
    const auto put = [&](const cv::Point2d& p) -> std::optional<cv::Point2d> {  // nothing: behind the camera
      const cv::Vec3d q = H * cv::Vec3d(p.x, p.y, 1);
      if (q[2] * front <= 0) return {};
      return cv::Point2d(q[0] / q[2], q[1] / q[2]);
    };
    double off = 0;
    for (std::size_t k = 0; k < board.size(); ++k) {
      const auto q = put(board[k]);
      if (!q) return b;
      off += (*q - image[k]).dot(*q - image[k]);
    }
    const int first = grid ? read.front() / 4 * 4 : 0;  // and the next: two corners of one tag, or of one square
    const auto one = put(on_board(first)), next = put(on_board(first + 1));
    if (!one || !next) return b;
    const double side = cv::norm(*next - *one);
    if (!(std::sqrt(off / static_cast<double>(board.size())) < side / 4)) return b;  // a tag that is not the board's: nothing is said of the rest
    const auto [x0, y0, x1, y1] = *print;
    if (const auto p = put({x0, y0}), q = put({x1, y0}), r = put({x1, y1}), s = put({x0, y1}); p && q && r && s) {
      const cv::Point2d across = *q - *p + (*r - *s), down = *s - *p + (*r - *q);
      const double along_x = (cv::norm(*q - *p) + cv::norm(*r - *s)) / 2, along_y = (cv::norm(*s - *p) + cv::norm(*r - *q)) / 2;
      const bool upright = std::abs(across.x) + std::abs(down.y) >= std::abs(across.y) + std::abs(down.x);  // else it lies on its side
      b.wide = (upright ? along_x : along_y) / width, b.high = (upright ? along_y : along_x) / height;
    }
    std::size_t inside = 0;
    for (int id = 0; id < all; ++id) {
      if (known[static_cast<std::size_t>(id)]) continue;
      const auto q = put(on_board(id));
      if (!q) continue;
      const double edge = side / 10;  // a tag at the very edge is not read
      const std::array<bool, 4> out{q->x < edge, q->x > width - 1 - edge, q->y < edge, q->y > height - 1 - edge};
      for (std::size_t k = 0; k < 4; ++k) b.beyond[k] = b.beyond[k] || out[k];
      inside += out[0] || out[1] || out[2] || out[3] ? 0 : 1;
    }
    b.in_view += static_cast<double>(inside) / all;
    return b;
  }

  // Once for each pushed picture, in order.
  BoardInPicture watch_board(const CaptureFrame& f) {
    const std::int64_t t = f.timestamp_ns;
    BoardInPicture b = in_picture(f);
    const bool seen = b.in_view > 0;  // also a part that is no use
    if (seen) with_board = {t, b.beyond};
    else if (with_board && t >= with_board->first && t - with_board->first < kJustLostNs) b.beyond = with_board->second;
    while (!looked.empty() && (t - looked.front().first >= kLatelyNs || t < looked.front().first)) looked.pop_front();
    if (seen || b.over_an_edge()) looked.emplace_back(t, b.cut());
    lately.pictures = looked.size();
    lately.cut = static_cast<std::size_t>(std::count_if(looked.begin(), looked.end(), [](const auto& x) { return x.second; }));
    lately.often = lately.pictures >= kLatelyLeast && (lately.often ? 10 * lately.cut >= lately.pictures : 4 * lately.cut > lately.pictures);
    return b;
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
                                                                nullptr, static_cast<int>(stated_threads()));
  if (!resolved.ok()) return resolved.error();
  impl->target = resolved.value();
  impl->target_json = targets::to_json(impl->target);
  impl->boards = targets::SeenBoards(impl->target);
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
  impl->boards = targets::SeenBoards(impl->target);
  const auto* grid = std::get_if<targets::AprilGrid>(&impl->target);
  impl->target_resolved = !grid || (grid->tag_border_bits != 0 && grid->separate_corners >= 0);
  if (!impl->target_resolved) impl->stated = *grid;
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
  // Until a frame shows the board, not more often than later: four searches for each frame would leave out most of them.
  if (const auto t = image.stamp.host_ns; !impl_->target_resolved && (impl_->print_last_ns == 0 || t - impl_->print_last_ns >= kPrintApartNs)) {
    namespace ci = algorithms::camera_intrinsics;
    impl_->print_last_ns = t;
    auto seen = ci::probe_prints(*impl_->stated, ci::open_prints(*impl_->stated), 1, [&](std::size_t) { return gray; },
                                 algorithms::CancelToken(), impl_->fast, *impl_->print_detectors);
    if (!seen.ok()) return seen.error();
    const auto grid = ci::decide_print(*impl_->stated, seen.value());
    if (4 * seen.value().tags.at({grid.tag_border_bits, grid.separate_corners}) >= static_cast<std::size_t>(impl_->opt.min_corners)) {
      auto det = targets::make_detector(targets::TargetConfig{grid}, impl_->fast);
      if (!det.ok()) return det.error();
      impl_->target = grid;
      impl_->target_json = targets::to_json(impl_->target);
      impl_->detector = std::move(det).value();
      impl_->target_resolved = true;
      impl_->print_last_ns = 0;  // counted from this frame on
    }
  }
  const std::size_t index = impl_->frames.size();
  data::ImageFrame f;
  f.timestamp_ns = image.stamp.host_ns;
  impl_->frames.push_back(f);
  impl_->analyse(index, f.timestamp_ns, gray, "", "", *impl_->detector);
  const BoardInPicture board = impl_->watch_board(impl_->cache.at(index));
  impl_->newest = gray;
  if (auto st = impl_->decide_print(f.timestamp_ns); !st.ok()) return st.error();
  auto out = frame(index);
  if (out.ok()) out.value().board = board;
  return out;
}

BoardLately CaptureSession::board_lately() const { return impl_->lately; }

bool CaptureSession::board_settled() const { return !impl_->stated || impl_->print_pictures >= kPrintPictures; }

std::size_t CaptureSession::frame_count() const { return impl_->frames.size(); }
int CaptureSession::width() const { return impl_->width; }
int CaptureSession::height() const { return impl_->height; }
const std::string& CaptureSession::dataset_id() const { return impl_->dataset_id; }
const std::string& CaptureSession::stream() const { return impl_->stream; }
std::vector<int> CaptureSession::corner_ids(std::size_t index) const {
  const auto it = impl_->ids.find(index);
  return it == impl_->ids.end() ? std::vector<int>{} : it->second;
}

const Json& CaptureSession::resolved_target() const { return impl_->target_json; }

std::optional<Instruction> CaptureSession::other_board() const {
  const auto seen = impl_->boards.other();
  if (!seen) return {};
  const auto& set = std::get<targets::Checkerboard>(impl_->target);
  Instruction i{Ask::OtherBoard};
  i.in_view = {seen->rows, seen->cols}, i.set = {set.rows, set.cols};
  return i;
}

unsigned search_threads(unsigned cores) { return cores > 2 ? std::min(cores - 2, 8u) : 1; }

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
  const unsigned stated = stated_threads();
  const std::size_t n = std::min<std::size_t>(stated > 0 ? stated : search_threads(std::thread::hardware_concurrency()), todo.size());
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
        try {  // an exception that leaves a thread ends the program
          const cv::Mat gray = data::read_gray(f.path);
          if (gray.empty()) return give_up(make_error("capture.io", "cannot read " + f.path.string()));
          impl_->analyse(todo[k], f.timestamp_ns, gray, f.path.string(), fs::relative(f.path, impl_->root).generic_string(), *det.value(), &mu);
        } catch (const std::exception& e) {
          return give_up(make_error("capture.io", "cannot search " + f.path.string() + ": " + e.what()));
        }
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
  if (const auto c = impl_->choices.find(index); c != impl_->choices.end()) out.status = c->second.status, out.reason = c->second.reason;
  if (const auto r = impl_->in_run.find(index); r != impl_->in_run.end()) out.in_run = r->second;
  return out;
}

Result<bool> CaptureSession::offer(std::size_t index) {
  auto f = frame(index);
  if (!f.ok()) return f.error();
  if (f.value().accepted || f.value().reason == "by_hand") return false;
  if (!f.value().detected) return impl_->choices[index] = {"no_board", ""}, false;
  if (f.value().novelty <= impl_->opt.min_novelty) return impl_->choices[index] = {"rejected", "duplicate"}, false;
  impl_->accepted.push_back(index);
  impl_->choices[index] = {"used", ""};
  if (!impl_->rule.is_null() || !impl_->based_on.empty()) impl_->by_user = true;  // not what its rule chose
  return true;
}

Status CaptureSession::accept(std::size_t index) {
  auto f = frame(index);
  if (!f.ok()) return f.error();
  if (!f.value().detected) return make_error("capture.reject", "no board detected in this frame");
  if (f.value().accepted) return ok_status();
  impl_->accepted.push_back(index);
  impl_->choices[index] = {"used", "by_hand"};
  if (impl_->stated && index + 1 == impl_->frames.size()) impl_->keep(index);
  return ok_status();
}

void CaptureSession::reject(std::size_t index) {
  auto& a = impl_->accepted;
  a.erase(std::remove(a.begin(), a.end(), index), a.end());
  impl_->forget(index);
  const auto f = impl_->cache.find(index);
  if (f != impl_->cache.end() && f->second.detected) impl_->choices[index] = {"rejected", "by_hand"};
}

bool CaptureSession::held_still(const CaptureFrame& before, const CaptureFrame& now, double max_speed, int width) {
  if (max_speed <= 0) return true;
  const double dt = static_cast<double>(now.timestamp_ns - before.timestamp_ns) * 1e-9;
  if (dt <= 0 || dt > 3.0) return false;
  std::array<double, 4> d{};
  for (std::size_t i = 0; i < 4; ++i) d[i] = std::hypot(now.outline[i][0] - before.outline[i][0], now.outline[i][1] - before.outline[i][1]);
  std::sort(d.begin(), d.end());
  // Over a long gap (a slow computer) the board could move and stop again unseen: no more than 0.3 s of movement.
  return 0.5 * (d[1] + d[2]) <= max_speed * std::min(dt, 0.3) * width;
}

double ChooseProgress::at(std::size_t done, std::size_t total) {
  if (total > total_) {
    before_ = total_, total_ = total;
    from_ = to_, to_ = before_ == 0 ? 0.8 : (1 + from_) / 2;
  }
  if (total_ > before_ && done > before_) {
    const double share = static_cast<double>(done - before_) / static_cast<double>(total_ - before_);
    shown_ = std::max(shown_, from_ + (to_ - from_) * std::min(1.0, share));
  }
  return shown_;
}

Status CaptureSession::choose(const ChooseRule& rule, const std::function<bool(std::size_t, std::size_t)>& on_done) {
  auto& s = *impl_;
  if (s.dataset_id.empty()) return make_error("capture.state", "frames are chosen from a recording");
  if (rule.max_considered == 0) return make_error("capture.input", "max_considered must be at least 1");
  std::size_t stride = std::max<std::size_t>(1, (s.frames.size() + rule.max_considered - 1) / rule.max_considered);
  if (const std::size_t n = s.frames.size(); n > 1 && rule.max_interval_s > 0) {
    const double each = static_cast<double>(s.frames.back().timestamp_ns - s.frames.front().timestamp_ns) * 1e-9 / static_cast<double>(n - 1);
    if (each > 0) stride = std::min(stride, static_cast<std::size_t>(std::max(1.0, rule.max_interval_s / each)));
  }
  std::vector<std::size_t> considered, missing;
  for (std::size_t i = 0; i < s.frames.size(); i += stride) considered.push_back(i);
  missing = considered;
  std::size_t searched = 0, total = 0;
  bool stopped = false;
  while (!missing.empty()) {
    total += missing.size();
    const Status st = preload(missing, [&](std::size_t n) {
      if (on_done && !on_done(searched + n, total)) stopped = true;
      return !stopped;
    });
    if (!st.ok()) return st;
    if (stopped) return make_error("run.cancelled", "stopped");
    searched += missing.size();
    // All over again each time: whether a frame is new depends on those taken before it. A frame whose neighbour has
    // not been searched is taken for now, and the neighbour searched next; the last round misses none.
    std::set<std::size_t> wanted;
    const auto still = [&](std::size_t i) {
      if (rule.max_board_speed <= 0) return true;
      const auto near = [&](std::size_t a, std::size_t b) {  // close enough in time to tell movement from a new place
        const auto dt = s.frames[b].timestamp_ns - s.frames[a].timestamp_ns;
        return dt > 0 && dt <= kNeighbourNs;
      };
      // Against the frame before it; the first of a recording or after a pause, against the one after it. A picture
      // without either (single pictures, seconds apart) says nothing about movement and is not refused for it.
      for (std::size_t k = 1; k <= std::min<std::size_t>(3, i) && near(i - k, i); ++k) {  // the board may be missed in one
        const auto before = s.cache.find(i - k);
        if (before == s.cache.end()) return wanted.insert(i - k), true;
        if (before->second.detected) return held_still(before->second, s.cache.at(i), rule.max_board_speed, s.width);
      }
      if (i > 0 && near(i - 1, i)) return false;  // it was not there just before: it is coming into view
      if (i + 1 >= s.frames.size() || !near(i, i + 1)) return true;
      const auto after = s.cache.find(i + 1);
      if (after == s.cache.end()) return wanted.insert(i + 1), true;
      return after->second.detected && held_still(s.cache.at(i), after->second, rule.max_board_speed, s.width);
    };
    s.accepted.clear(), s.choices.clear();
    for (std::size_t i : considered) {
      const auto& f = s.cache.at(i);
      if (!f.detected) s.choices[i] = {"no_board", ""};
      else if (s.novelty(f.params) <= s.opt.min_novelty) s.choices[i] = {"rejected", "duplicate"};
      else if (!still(i)) s.choices[i] = {"rejected", "moving"};
      else s.accepted.push_back(i), s.choices[i] = {"used", ""};
    }
    missing.assign(wanted.begin(), wanted.end());
  }
  s.by_user = false;
  s.rule = {{"id", "new_and_still/1"}, {"min_novelty", s.opt.min_novelty}, {"min_corners", s.opt.min_corners},
            {"max_board_speed", rule.max_board_speed}, {"stride", stride}};
  return ok_status();
}

Result<std::unique_ptr<CaptureSession>> CaptureSession::open_task(Engine& engine, const std::string& task_id,
                                                                  const std::function<bool(std::size_t)>& on_done) {
  auto t = engine.store().task(task_id);
  if (!t.ok()) return t.error();
  const auto& task = t.value();
  if (task.kind != "camera_intrinsics" || task.dataset_ids.empty() || !task.settings.contains("target")) {
    return make_error("capture.input", "only a camera calibration over a recording has a selection of pictures");
  }
  if (const Json frames = task.settings.value("frames", Json()); !frames.is_array() || frames.empty()) {
    return make_error("capture.input", "the pictures of this calibration were not chosen beforehand: its run picked them");
  }
  const Json kept = task.settings.value("selection", Json::object());
  CaptureOptions options;
  if (kept.is_object() && kept.contains("rule") && kept["rule"].is_object()) {  // as it was chosen, whatever the defaults are now
    if (const Json v = kept["rule"].value("min_corners", Json()); v.is_number_integer()) options.min_corners = v;
    if (const Json v = kept["rule"].value("min_novelty", Json()); v.is_number()) options.min_novelty = v;
  }
  if (const auto& th = task.acceptance.thresholds; th.contains("radial_coverage") && th["radial_coverage"].is_number()) {
    options.declared_area_px = th["radial_coverage"].get<double>();
  }
  auto opened = open(engine, task.dataset_ids.front(), task.settings.value("stream", std::string()), task.settings["target"], options);
  if (!opened.ok()) return opened.error();
  auto& s = *opened.value()->impl_;
  s.based_on = task.id, s.task_base = task.settings, s.threshold_base = task.acceptance.thresholds;
  s.task_base.erase("selection");
  std::map<std::string, std::size_t> index;
  for (std::size_t i = 0; i < s.frames.size(); ++i) index[s.relative(i)] = i;
  if (kept.is_object() && kept.contains("frames") && kept["frames"].is_object()) {
    if (kept.contains("rule")) s.rule = kept["rule"];
    s.by_user = kept.contains("chosen_by") && kept["chosen_by"] == "user";
    for (const auto& [path, f] : kept["frames"].items()) {
      const auto at = index.find(path);
      if (at == index.end() || !f.is_object() || !f.contains("status") || !f["status"].is_string()) continue;
      const Json why = f.value("reason", Json(""));
      s.choices[at->second] = {f["status"].get<std::string>(), why.is_string() ? why.get<std::string>() : std::string()};
    }
  }
  if (!kept.is_object() || !kept.contains("rule")) {  // from before there was a list: how they were chosen is not known
    s.rule = {{"id", "not_recorded"}};
    s.by_user = true;
  }
  std::vector<std::size_t> used;
  if (const Json frames = task.settings.value("frames", Json::array()); frames.is_array()) {
    for (const auto& p : frames) {
      const auto at = p.is_string() ? index.find(p.get<std::string>()) : index.end();
      if (at == index.end()) return make_error("capture.input", "the recording has no picture " + p.dump() + " that the task uses");
      used.push_back(at->second);
    }
  }
  bool stopped = false;
  const Status st = opened.value()->preload(used, [&](std::size_t n) { return !(stopped = on_done && !on_done(n)); });
  if (!st.ok()) return st.error();
  if (stopped) return make_error("run.cancelled", "stopped");
  // `frames` was edited after the choice: what it no longer names was taken out, and what it adds was put in, by hand.
  const std::set<std::size_t> named(used.begin(), used.end());
  for (auto& [i, c] : s.choices) {
    if (c.status == "used" && !named.count(i)) c = {"rejected", "by_hand"};
  }
  for (std::size_t i : named) {
    if (!s.cache.at(i).detected) {
      s.choices[i] = {"no_board", ""};  // the run gets nothing from it either
      ++s.lost_on_opening;
      continue;
    }
    s.accepted.push_back(i);
    auto& c = s.choices[i];
    if (c.status != "used") c = {"used", kept.empty() ? "" : "by_hand"};
  }
  const auto runs = engine.store().runs();  // oldest first
  for (auto r = runs.rbegin(); r != runs.rend(); ++r) {
    if (r->task_id != task.id || r->status != model::RunStatus::Succeeded || !r->selection.is_object()) continue;
    // Dropped last: a frame is in both lists when only one of several boards in it was dropped.
    for (const auto& [list, as] : {std::pair{"calibration_frames", "solved"}, {"holdout_frames", "held_out"}, {"rejected_frames", "dropped"}}) {
      for (const auto& i : r->selection.value(list, Json::array())) {
        if (i.is_number_integer() && i.get<std::int64_t>() >= 0) s.in_run[i.get<std::size_t>()] = as;
      }
    }
    break;
  }
  return std::move(opened).value();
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

// `support`: the frames the reach is made of, in order of time.
void CaptureSession::count_visits(RadialReach& r, const std::vector<std::size_t>& dropped, const std::vector<std::size_t>& support) const {
  constexpr std::int64_t kApartNs = 2'000'000'000;
  const auto& frames = impl_->cache;
  if (frames.size() < 2) return;
  // A recording judged from some of its pictures only: further apart than 2 s, each would be a visit of its own.
  std::int64_t first = std::numeric_limits<std::int64_t>::max(), last = std::numeric_limits<std::int64_t>::min();
  for (const auto& [i, f] : frames) first = std::min(first, f.timestamp_ns), last = std::max(last, f.timestamp_ns);
  const std::int64_t apart = std::max(kApartNs, (last - first) / static_cast<std::int64_t>(frames.size() - 1) * 5 / 2);
  std::array<double, 4> need{};
  const double enough = std::max(0.0, r.area_px - r.cell_px);
  for (std::size_t q = 0; q < 4; ++q) {
    const double dx = (q == 1 || q == 2 ? r.width : 0) - r.centre_x, dy = (q >= 2 ? r.height : 0) - r.centre_y;
    need[q] = std::min(r.area_px, std::hypot(dx, dy)) - r.cell_px;
    need[q] = need[q] > 0 ? need[q] * need[q] : std::numeric_limits<double>::infinity();
  }
  std::array<std::int64_t, 4> seen{};     // there, last
  std::array<bool, 4> any{}, counted{};   // seen at all; a picture was taken in the present visit
  std::array<std::size_t, 4> stay{}, common{};  // number of the present visit to each corner; those all pictures since the last
                                                // support visit have in common, 0: none
  for (const auto& [i, f] : frames) {
    if (!f.detected) continue;
    std::array<bool, 4> there{};
    bool supports = false;
    for (const auto& c : f.corners) {
      const double dx = c[0] - r.centre_x, dy = c[1] - r.centre_y;
      const std::size_t q = dy >= 0 ? (dx >= 0 ? 2 : 3) : (dx >= 0 ? 1 : 0);
      there[q] = there[q] || dx * dx + dy * dy >= need[q];
      supports = supports || dx * dx + dy * dy >= enough * enough;
    }
    if (std::none_of(there.begin(), there.end(), [](bool b) { return b; })) continue;
    const auto among = [i = i](const std::vector<std::size_t>& v) { return std::find(v.begin(), v.end(), i) != v.end(); };
    const bool taken = among(impl_->accepted) && !among(dropped);
    supports = supports && among(support);
    for (std::size_t q = 0; q < 4; ++q) {
      if (!there[q]) continue;
      if (!any[q] || f.timestamp_ns - seen[q] > apart) counted[q] = false, ++stay[q];
      any[q] = true, seen[q] = f.timestamp_ns;
      if (!taken) continue;
      if (!counted[q]) counted[q] = true, ++r.visits[q];
      r.last_visit_ns[q] = f.timestamp_ns;
    }
    if (!supports) continue;
    // The same visit as long as one corner of the picture has the board in it all the time.
    bool same = false;
    for (std::size_t q = 0; q < 4; ++q) common[q] = there[q] && common[q] == stay[q] ? stay[q] : 0, same = same || common[q] > 0;
    if (same) continue;
    ++r.support_visits;
    for (std::size_t q = 0; q < 4; ++q) common[q] = there[q] ? stay[q] : 0;
  }
}

RadialReach CaptureSession::radial_reach(const TrialFit* trial, bool fitted_only) const {
  namespace ci = algorithms::camera_intrinsics;
  RadialReach r;
  const cv::Size size(impl_->width, impl_->height);
  r.width = impl_->width, r.height = impl_->height;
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
  std::vector<ci::FrameReach> reach;
  std::vector<std::size_t> support;
  for (std::size_t i : impl_->calibration_frames()) {
    if (trial && trial->solved) {
      const auto among = [i](const std::vector<std::size_t>& v) { return std::find(v.begin(), v.end(), i) != v.end(); };
      if (among(trial->dropped) || (fitted_only && !among(trial->used))) continue;
    }
    ci::View v;
    v.frame_index = static_cast<int>(i);
    support.push_back(i);
    double& radius = reach.emplace_back(ci::FrameReach{0, impl_->cache.at(i).timestamp_ns, impl_->poses.at(i)}).radius_px;
    for (const auto& c : impl_->cache.at(i).corners) {
      radius = std::max(radius, std::hypot(c[0] - r.centre_x, c[1] - r.centre_y));
      v.image_points.emplace_back(c[0], c[1]);
      const bool right = c[0] >= r.centre_x, down = c[1] >= r.centre_y;
      auto& q = r.quarter_px[down ? (right ? 2 : 3) : (right ? 1 : 0)];
      q = std::max(q, std::hypot(c[0] - r.centre_x, c[1] - r.centre_y));
    }
    views.push_back(std::move(v));
  }
  const auto reached = ci::reach_of(std::move(reach));
  r.supported_px = reached.two_holds_px;
  r.spare_px = reached.three_holds_px;
  r.covered = ci::coverage_fraction_within(views, size, r.centre_x, r.centre_y, r.valid_image_px);
  const auto grid = ci::coverage_cells(views, size, r.centre_x, r.centre_y, r.valid_image_px);
  r.columns = grid.columns, r.rows = grid.rows;
  for (const auto& cell : grid.cells) r.cells.push_back({cell.counted, cell.hit});
  if (r.supported_px <= 0) return r;  // NoData
  count_visits(r, trial && trial->solved ? trial->dropped : std::vector<std::size_t>(), support);
  if (fitted_only) r.visits = {}, r.last_visit_ns = {};
  r.extrapolated_px = std::max(0.0, r.area_px - r.supported_px);
  r.extrapolation_ratio = r.area_px / r.supported_px;
  r.state = r.supported_px >= r.area_px              ? RadialReach::State::Reached
            : r.supported_px + r.cell_px >= r.area_px ? RadialReach::State::Tolerated
                                                      : RadialReach::State::Short;
  return r;
}

TrialFit::How judge_fast_fit(const TrialFit& fast, double up_to_px) {
  if (!fast.solved) return TrialFit::How::FullAfterNotSolved;
  return fast.rms_px <= up_to_px ? TrialFit::How::Fast : TrialFit::How::FullAfterError;
}

std::function<TrialFit()> CaptureSession::trial_job(std::optional<double> fast_up_to_px) const {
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
  const auto fit = [given = impl_->calibration_frames(), size = cv::Size(impl_->width, impl_->height)](std::vector<ci::View> in, ci::Effort effort) {
    TrialFit t;
    t.views = in.size();
    const auto posed = [](std::vector<ci::View>& v) {
      v.erase(std::remove_if(v.begin(), v.end(), [](const ci::View& x) { return !x.has_pose; }), v.end());
    };
    auto sr = ci::solve("pinhole-radtan", size, in, false, effort);
    if (!sr.ok || sr.per_view_rms.size() != in.size()) return t;
    auto kept = ci::without_outliers(in, sr.per_view_rms, ci::kOutlierFactor);  // as the run
    if (kept.size() >= 6 && kept.size() < in.size()) {
      in = std::move(kept);
      sr = ci::solve("pinhole-radtan", size, in, false, effort);
      if (!sr.ok) return t;
    }
    posed(in);
    if (in.size() < 6) return t;
    t.views = in.size();
    for (const std::size_t i : given) {
      if (std::none_of(in.begin(), in.end(), [&](const ci::View& v) { return v.frame_index == static_cast<int>(i); })) t.dropped.push_back(i);
      else t.used.push_back(i);
    }
    t.solved = true;
    t.tilt_deg = ci::tilt_spread_deg(in);
    t.rms_px = ci::rms_error(sr.camera, in, nullptr);
    t.cx = sr.camera.cx, t.cy = sr.camera.cy;
    return t;
  };
  return [fit, views = std::move(views), fast_up_to_px]() {
    if (views.size() < 8) return TrialFit();
    auto how = TrialFit::How::Full;
    if (fast_up_to_px) {
      auto t = fit(views, ci::Effort::Fast);
      how = t.how = judge_fast_fit(t, *fast_up_to_px);
      if (how == TrialFit::How::Fast) return t;
    }
    auto t = fit(views, ci::Effort::Full);
    t.how = how;
    return t;
  };
}

std::vector<std::size_t> CaptureSession::accepted() const { return impl_->accepted; }
const std::string& CaptureSession::based_on() const { return impl_->based_on; }
std::string chosen_by_hand(const Json& settings) {
  std::size_t out = 0, in = 0;
  if (!settings.is_object()) return "";
  const Json selection = settings.value("selection", Json::object());
  if (!selection.is_object() || !selection.contains("frames") || !selection["frames"].is_object()) return "";
  for (const auto& f : selection["frames"]) {
    if (!f.is_object() || f.value("reason", Json()) != "by_hand") continue;
    ++(f.value("status", Json()) == "used" ? in : out);
  }
  if (in + out == 0) return "";
  return std::to_string(out) + " left out, " + std::to_string(in) + " added";
}

std::size_t CaptureSession::lost_on_opening() const { return impl_->lost_on_opening; }

std::map<std::string, std::size_t> CaptureSession::run_use() const {
  std::map<std::string, std::size_t> out;
  for (const auto& [i, use] : impl_->in_run) ++out[use];
  return out;
}

std::vector<std::size_t> CaptureSession::decided() const {
  std::vector<std::size_t> out;
  for (const auto& [i, c] : impl_->choices) out.push_back(i);
  return out;
}

Result<TaskSpec> CaptureSession::changed_task(Engine& engine, const Json& base) const {
  if (impl_->based_on.empty()) return make_error("capture.state", "no task was opened");
  auto t = engine.store().task(impl_->based_on);
  if (!t.ok()) return t.error();
  const auto& from = t.value();
  TaskSpec spec;
  spec.name = from.name, spec.kind = from.kind, spec.sensors = from.sensors, spec.algorithm_id = from.algorithm_id;
  spec.dataset_ids = from.dataset_ids, spec.validation_data = from.validation_data, spec.input_sources = from.input_sources;
  spec.settings = task_settings(base), spec.thresholds = task_thresholds();
  spec.enabled_optional_checks = from.acceptance.enabled_optional_checks;
  return spec;
}

Json CaptureSession::task_settings(const Json& base) const {
  Json s = impl_->task_base;
  if (base.is_object()) s.update(base);
  s["target"] = impl_->target_json;
  Json frames = Json::array();
  std::vector<std::size_t> sorted = impl_->accepted;
  std::sort(sorted.begin(), sorted.end());
  for (std::size_t i : sorted) frames.push_back(impl_->cache.at(i).relative_path);
  s["frames"] = frames;
  if (!impl_->dataset_id.empty()) {
    Json chosen = Json::object();
    bool by_hand = impl_->by_user;
    for (const auto& [i, c] : impl_->choices) {
      auto& f = chosen[impl_->relative(i)] = {{"status", c.status}};
      if (!c.reason.empty()) f["reason"] = c.reason;
      by_hand = by_hand || c.reason == "by_hand";
    }
    Json rule = impl_->rule;
    if (rule.is_null()) rule = {{"id", "new/1"}, {"min_novelty", impl_->opt.min_novelty}, {"min_corners", impl_->opt.min_corners}};
    s["selection"] = {{"version", 1}, {"chosen_by", by_hand ? "user" : "program"}, {"program", kVersion}, {"rule", rule}, {"frames", chosen}};
    if (!impl_->based_on.empty()) s["selection"]["based_on"] = impl_->based_on;
  }
  s["max_views"] = std::max<int>(s.value("max_views", 50), static_cast<int>(sorted.size()));
  if (!impl_->stream.empty()) s["stream"] = impl_->stream;
  return s;
}

Json CaptureSession::task_thresholds(const Json& base) const {
  Json t = impl_->threshold_base;
  t.erase("radial_coverage");
  if (base.is_object()) t.update(base);
  if (impl_->opt.declared_area_px > 0) t["radial_coverage"] = impl_->opt.declared_area_px;
  return t;
}

}  // namespace mscal::engine
