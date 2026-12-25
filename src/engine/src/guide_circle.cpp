#include "mscal/engine/guide_circle.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/calib3d.hpp>

#include "camera_intrinsics/camera_intrinsics.hpp"
#include "mscal/targets/target.hpp"

namespace mscal::engine {
namespace {
constexpr double kDeg = 180 / CV_PI;
}

std::array<double, 2> board_size_m(const model::Json& target) {
  const auto board = targets::from_json(target);
  const auto print = board.ok() ? targets::print_edges(board.value()) : std::nullopt;
  if (!print) return {};
  const auto [x0, y0, x1, y1] = *print;
  return {x1 - x0, y1 - y0};
}

std::optional<PictureRoom> PictureRoom::through(const model::Json& result) {
  const auto lens = algorithms::camera_intrinsics::CameraModel::from_json(result);
  if (!lens.ok()) return {};
  const auto& c = lens.value();
  if (c.width <= 0 || c.height <= 0 || !(c.fx > 0) || !(c.fy > 0)) return {};
  // The middles of the picture's edges: left, right, top, bottom.
  const double w = c.width, h = c.height;
  const std::vector<cv::Point2d> edges{{0, h / 2}, {w, h / 2}, {w / 2, 0}, {w / 2, h}};
  std::vector<cv::Point2d> rays;
  if (c.is_fisheye()) cv::fisheye::undistortPoints(edges, rays, c.K(), cv::Vec4d(c.dist[0], c.dist[1], c.dist[2], c.dist[3]));
  else cv::undistortPoints(edges, rays, c.K(), c.opencv_radtan());
  const auto between = [&](std::size_t a, std::size_t b) {
    const cv::Vec3d p(rays[a].x, rays[a].y, 1), q(rays[b].x, rays[b].y, 1);
    return kDeg * std::atan2(cv::norm(p.cross(q)), p.dot(q));
  };
  PictureRoom r;
  r.width_ = c.width, r.height_ = c.height, r.fx_ = c.fx, r.fy_ = c.fy;
  r.wide_deg_ = between(0, 1), r.high_deg_ = between(2, 3);
  if (!(r.wide_deg_ > 0 && r.high_deg_ > 0)) return {};  // also when one is no number
  return r;
}

double PictureRoom::beside(double wide, double high) const {
  const auto left = [](double all_deg, double size_px, double f) { return all_deg / 2 - kDeg * std::atan(size_px / 2 / f); };
  return std::min(left(wide_deg_, wide * width_, fx_), left(high_deg_, high * height_, fy_));
}

double PictureRoom::distance_m(const std::array<double, 2>& board_m, double room_deg) const {
  double far = 0;
  for (const auto& [all_deg, size] : {std::pair(wide_deg_, board_m[0]), std::pair(high_deg_, board_m[1])}) {
    const double half = all_deg / 2 - room_deg;  // what is left for half of the board
    if (half <= 0 || !(size > 0)) return 0;
    far = std::max(far, size / 2 / std::tan(half / kDeg));
  }
  return far;
}

std::array<double, 2> PictureRoom::shown_m(double distance_m) const {
  return {2 * distance_m * std::tan(wide_deg_ / 2 / kDeg), 2 * distance_m * std::tan(high_deg_ / 2 / kDeg)};
}

std::array<double, 2> PictureRoom::share(const std::array<double, 2>& board_m, double distance_m) const {
  return {fx_ * board_m[0] / distance_m / width_, fy_ * board_m[1] / distance_m / height_};
}

std::optional<GuidePlace> guide_place(const model::Json& camera_result, const model::Json& target) {
  const auto room = PictureRoom::through(camera_result);
  GuidePlace p;
  p.board_m = board_size_m(target);
  const double far = room ? room->distance_m(p.board_m, GuidePlace::kRoomDeg) : 0;
  if (!(far > 0) || !std::isfinite(far)) return {};
  p.distance_m = std::round(10 * far) / 10;
  // Near to a wide lens 5 cm are much: who stands where the page says must not be told to step back.
  const auto share = room->share(p.board_m, p.distance_m);
  if (!(room->beside(share[0], share[1]) >= CircleRoom::kFarEnoughDeg)) p.distance_m += 0.1;
  p.board_share = room->share(p.board_m, p.distance_m), p.shown_m = room->shown_m(p.distance_m);
  p.circle_m = p.distance_m * std::tan(recipe::kCircleDeg / kDeg);
  return p;
}

void CircleRoom::look(std::int64_t t_ns, std::optional<double> room) {
  while (!lately_.empty() && (t_ns - lately_.front().first >= kLatelyNs || t_ns < lately_.front().first)) lately_.pop_front();
  if (room) lately_.emplace_back(t_ns, *room);
  if (lately_.empty()) return deg_.reset(), void(too_near_ = false);
  if (lately_.size() < kLeast) return;  // as it was
  std::vector<double> sorted;
  for (const auto& [t, deg] : lately_) sorted.push_back(deg);
  std::sort(sorted.begin(), sorted.end());
  deg_ = (sorted[(sorted.size() - 1) / 2] + sorted[sorted.size() / 2]) / 2;
  too_near_ = *deg_ < (too_near_ ? kFarEnoughDeg : kTooNearDeg);
}

}  // namespace mscal::engine
