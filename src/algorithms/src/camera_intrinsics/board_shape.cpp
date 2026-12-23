#include "board_shape.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <map>
#include <numeric>

#include <opencv2/calib3d.hpp>

namespace mscal::algorithms::camera_intrinsics {

namespace {

// fx fy cx cy, five of distortion (the fisheye model has four), the shape a b c [mm], and how far the tag corners of an AprilGrid
// are found outwards [px].
constexpr int kParams = 13, kShape = 9, kShift = 12;
using VecP = cv::Vec<double, kParams>;
using MatP = cv::Matx<double, kParams, kParams>;
using MatPX = cv::Matx<double, kParams, 6>;
using Used = std::array<bool, kParams>;

struct Corner {
  cv::Vec2d seen;
  double x = 0, y = 0;     // on the board [m]
  cv::Vec3d bend;          // X^2, Y^2, XY, with X and Y from -1 to 1 over the whole board
  cv::Vec2d outwards;      // from the middle of its tag, in the picture; 0 for a checkerboard
};
struct Picture {
  std::int64_t t = 0;
  std::vector<Corner> corners;
};
struct Pose {
  cv::Matx33d R;
  cv::Vec3d t;
};

// Pixel of a point in camera coordinates, with its derivatives by the point and by the first nine parameters.
bool project(const VecP& p, bool fisheye, const cv::Vec3d& c, cv::Vec2d& q, cv::Matx23d& by_point, cv::Matx<double, 2, kShape>& by_camera) {
  by_camera = cv::Matx<double, 2, kShape>::zeros();
  cv::Vec2d m;             // distorted, before the focal length
  cv::Matx23d dm;
  if (fisheye) {           // by atan2, so also beyond 90 degrees
    const double r = std::hypot(c[0], c[1]), n = r * r + c[2] * c[2];
    if (n <= 0) return false;
    const double th = std::atan2(r, c[2]), t2 = th * th;
    const double thd = th * (1 + t2 * (p[4] + t2 * (p[5] + t2 * (p[6] + t2 * p[7]))));
    const double slope = 1 + t2 * (3 * p[4] + t2 * (5 * p[5] + t2 * (7 * p[6] + t2 * 9 * p[7])));
    if (r < 1e-9) {
      if (c[2] <= 0) return false;
      m = {c[0] / c[2], c[1] / c[2]};
      dm = {1 / c[2], 0, -c[0] / (c[2] * c[2]), 0, 1 / c[2], -c[1] / (c[2] * c[2])};
    } else {
      const double s = thd / r, by_r = (slope * c[2] / n - s) / r, by_z = -slope / n;  // s = thd / r, by r and by z
      m = {s * c[0], s * c[1]};
      for (int i = 0; i < 2; ++i) {
        for (int k = 0; k < 2; ++k) dm(i, k) = c[i] * by_r * c[k] / r + (i == k ? s : 0);
        dm(i, 2) = c[i] * by_z;
      }
      double power = th;
      for (int k = 0; k < 4; ++k) {
        power *= t2;
        for (int i = 0; i < 2; ++i) by_camera(i, 4 + k) = p[i] * power * c[i] / r;
      }
    }
  } else {
    if (c[2] <= 1e-9) return false;
    const double x = c[0] / c[2], y = c[1] / c[2], r2 = x * x + y * y;
    const double k1 = p[4], k2 = p[5], p1 = p[6], p2 = p[7], k3 = p[8];
    const double radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3)), by_r2 = k1 + r2 * (2 * k2 + 3 * r2 * k3);
    m = {x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x), y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y};
    const double xx = radial + 2 * x * x * by_r2 + 2 * p1 * y + 6 * p2 * x, xy = 2 * x * y * by_r2 + 2 * p1 * x + 2 * p2 * y;
    const double yy = radial + 2 * y * y * by_r2 + 6 * p1 * y + 2 * p2 * x;
    dm = {xx / c[2], xy / c[2], -(xx * x + xy * y) / c[2], xy / c[2], yy / c[2], -(xy * x + yy * y) / c[2]};
    const std::array<cv::Vec2d, 5> by = {cv::Vec2d(x * r2, y * r2), cv::Vec2d(x * r2 * r2, y * r2 * r2), cv::Vec2d(2 * x * y, r2 + 2 * y * y),
                                         cv::Vec2d(r2 + 2 * x * x, 2 * x * y), cv::Vec2d(x * r2 * r2 * r2, y * r2 * r2 * r2)};
    for (int k = 0; k < 5; ++k) {
      for (int i = 0; i < 2; ++i) by_camera(i, 4 + k) = p[i] * by[static_cast<std::size_t>(k)][i];
    }
  }
  for (int i = 0; i < 2; ++i) {
    q[i] = p[i] * m[i] + p[2 + i];
    by_camera(i, i) = m[i], by_camera(i, 2 + i) = 1;
    for (int k = 0; k < 3; ++k) by_point(i, k) = p[i] * dm(i, k);
  }
  return std::isfinite(q[0]) && std::isfinite(q[1]);
}

struct System {
  MatP A = MatP::zeros();
  VecP g = VecP::all(0);
  std::vector<cv::Matx66d> H;
  std::vector<MatPX> W;
  std::vector<cv::Vec6d> h;
  double cost = 0;
  std::size_t corners = 0;
};

bool linearise(const VecP& p, const Used& used, bool fisheye, const std::vector<const Picture*>& pictures, const std::vector<Pose>& poses, System& s) {
  s = System();
  for (std::size_t v = 0; v < pictures.size(); ++v) {
    cv::Matx66d H = cv::Matx66d::zeros();
    MatPX W = MatPX::zeros();
    cv::Vec6d h = cv::Vec6d::all(0);
    const Pose& pose = poses[v];
    const cv::Vec3d normal(pose.R(0, 2), pose.R(1, 2), pose.R(2, 2));
    for (const Corner& k : pictures[v]->corners) {
      const double z = 1e-3 * (p[kShape] * k.bend[0] + p[kShape + 1] * k.bend[1] + p[kShape + 2] * k.bend[2]);
      const cv::Vec3d turned = pose.R * cv::Vec3d(k.x, k.y, z);
      cv::Vec2d q;
      cv::Matx23d by_point;
      cv::Matx<double, 2, kShape> by_camera;
      if (!project(p, fisheye, turned + pose.t, q, by_point, by_camera)) return false;
      const cv::Vec2d by_z = by_point * normal;
      for (int i = 0; i < 2; ++i) {
        const double e = k.seen[i] - q[i] - p[kShift] * k.outwards[i];
        std::array<double, kParams> c{};
        for (int j = 0; j < kShape; ++j) c[static_cast<std::size_t>(j)] = by_camera(i, j);
        for (int j = 0; j < 3; ++j) c[static_cast<std::size_t>(kShape + j)] = 1e-3 * by_z[i] * k.bend[j];
        c[kShift] = k.outwards[i];
        // The pose is changed by a small turn (from the left) and a shift.
        const std::array<double, 6> x = {turned[1] * by_point(i, 2) - turned[2] * by_point(i, 1), turned[2] * by_point(i, 0) - turned[0] * by_point(i, 2),
                                         turned[0] * by_point(i, 1) - turned[1] * by_point(i, 0), by_point(i, 0), by_point(i, 1), by_point(i, 2)};
        for (int a = 0; a < kParams; ++a) {
          const double ca = used[static_cast<std::size_t>(a)] ? c[static_cast<std::size_t>(a)] : 0;
          if (ca == 0) continue;
          s.g[a] += ca * e;
          for (int b = 0; b < kParams; ++b) if (used[static_cast<std::size_t>(b)]) s.A(a, b) += ca * c[static_cast<std::size_t>(b)];
          for (int b = 0; b < 6; ++b) W(a, b) += ca * x[static_cast<std::size_t>(b)];
        }
        for (int a = 0; a < 6; ++a) {
          h[a] += x[static_cast<std::size_t>(a)] * e;
          for (int b = 0; b < 6; ++b) H(a, b) += x[static_cast<std::size_t>(a)] * x[static_cast<std::size_t>(b)];
        }
        s.cost += e * e;
      }
      ++s.corners;
    }
    s.H.push_back(H), s.W.push_back(W), s.h.push_back(h);
  }
  for (int a = 0; a < kParams; ++a) if (!used[static_cast<std::size_t>(a)]) s.A(a, a) = 1;
  return std::isfinite(s.cost);
}

struct Solution {
  bool ok = false;
  VecP p;
  std::vector<Pose> poses;
  VecP sd = VecP::all(0);
};

// Levenberg-Marquardt over camera, shape and all poses; the poses are eliminated from each step.
Solution solve_shape(VecP p, const Used& used, bool fisheye, const std::vector<const Picture*>& pictures, std::vector<Pose> poses) {
  constexpr int kSteps = 100;
  Solution out;
  System s, next;
  if (!linearise(p, used, fisheye, pictures, poses, s)) return out;
  const auto reduced = [&](double lambda, MatP& S, VecP& y, std::vector<cv::Matx66d>& inverse) {
    S = s.A, y = s.g;
    for (int a = 0; a < kParams; ++a) S(a, a) *= 1 + lambda;
    inverse.resize(s.H.size());
    for (std::size_t v = 0; v < s.H.size(); ++v) {
      cv::Matx66d H = s.H[v];
      for (int a = 0; a < 6; ++a) H(a, a) *= 1 + lambda;
      bool regular = false;
      inverse[v] = H.inv(cv::DECOMP_CHOLESKY, &regular);
      if (!regular) return false;
      const MatPX WH = s.W[v] * inverse[v];
      S -= WH * s.W[v].t();
      y -= WH * s.h[v];
    }
    return true;
  };
  double lambda = 1e-4;
  MatP S;
  VecP y;
  std::vector<cv::Matx66d> inverse;
  for (int step = 0; step < kSteps && !out.ok; ++step) {
    bool better = false, done = false;
    cv::Mat d;
    if (reduced(lambda, S, y, inverse) && cv::solve(cv::Mat(S), cv::Mat(y), d, cv::DECOMP_CHOLESKY)) {
      const VecP dp(d.ptr<double>());
      std::vector<Pose> moved = poses;
      for (std::size_t v = 0; v < poses.size(); ++v) {
        const cv::Vec6d x = inverse[v] * (s.h[v] - s.W[v].t() * dp);
        cv::Matx33d turn;
        cv::Rodrigues(cv::Vec3d(x[0], x[1], x[2]), turn);
        moved[v].R = turn * poses[v].R;
        moved[v].t = poses[v].t + cv::Vec3d(x[3], x[4], x[5]);
      }
      if (linearise(p + dp, used, fisheye, pictures, moved, next) && next.cost < s.cost) {
        better = true, done = s.cost - next.cost < 1e-10 * s.cost;
        p += dp;
        std::swap(poses, moved), std::swap(s, next);
      }
    }
    if (better) {
      lambda = std::max(lambda / 10, 1e-12);
      out.ok = done;
    } else {
      lambda *= 10;
      out.ok = lambda > 1e8;  // nothing lower in any direction
    }
  }
  cv::Mat C;
  if (!out.ok || !reduced(0, S, y, inverse) || cv::invert(cv::Mat(S), C, cv::DECOMP_CHOLESKY) == 0) {
    out.ok = false;
    return out;
  }
  const double unknowns = static_cast<double>(std::count(used.begin(), used.end(), true)) + 6.0 * static_cast<double>(pictures.size());
  const double variance = s.cost / std::max(1.0, 2.0 * static_cast<double>(s.corners) - unknowns);
  for (int a = 0; a < kParams; ++a) if (used[static_cast<std::size_t>(a)]) out.sd[a] = std::sqrt(C.at<double>(a, a) * variance);
  out.p = p, out.poses = std::move(poses);
  for (int a = 0; a < kParams; ++a) out.ok = out.ok && std::isfinite(out.p[a]) && std::isfinite(out.sd[a]);
  return out;
}

std::string mm(double v, bool sign = false) {
  char b[32];
  if (std::abs(v) < 0.05) v = 0;  // no "-0.0"
  std::snprintf(b, sizeof(b), sign ? "%+.1f" : "%.1f", v);
  return b;
}

BoardShape not_checked(const std::string& why) {
  BoardShape s;
  s.sentence = "Board shape not checked: " + why;
  return s;
}

}  // namespace

std::string BoardShape::numbers() const {
  if (!has_values()) return {};
  return "along the rows " + mm(rows_mm, true) + " mm (± " + mm(rows_u_mm) + "), along the columns " + mm(columns_mm, true) + " mm (± " + mm(columns_u_mm) +
         "), plus: the middle stands out towards the camera; twist " + mm(twist_mm, true) + " mm (not judged)";
}

Json BoardShape::to_json() const {
  static const std::map<State, const char*> names = {{State::Bent, "bent"}, {State::Quiet, "quiet"}, {State::CannotTell, "cannot_tell"}, {State::NotChecked, "not_checked"}};
  Json j = {{"state", names.at(state)}, {"limit_mm", kBentBoardMm}, {"sentence", sentence}};
  if (has_values()) {
    j["rows_mm"] = rows_mm, j["rows_u_mm"] = rows_u_mm, j["rows_own_u_mm"] = rows_own_u_mm;
    j["columns_mm"] = columns_mm, j["columns_u_mm"] = columns_u_mm, j["columns_own_u_mm"] = columns_own_u_mm;
    j["twist_mm"] = twist_mm, j["twist_judged"] = false, j["k3_solved"] = k3_solved;
  }
  return j;
}

void judge(BoardShape& s, double limit) {
  using State = BoardShape::State;
  const auto one = [&](double value, double u) {
    const double v = std::abs(value);
    if (v - 2 * u > limit || (v > limit && 2 * u <= limit)) return State::Bent;
    return 2 * u > limit ? State::CannotTell : State::Quiet;
  };
  const State rows = one(s.rows_mm, s.rows_u_mm), columns = one(s.columns_mm, s.columns_u_mm);
  if (rows == State::Bent || columns == State::Bent) {
    s.state = State::Bent;
    const bool by_rows = columns != State::Bent || (rows == State::Bent && std::abs(s.rows_mm) >= std::abs(s.columns_mm));
    const double value = by_rows ? s.rows_mm : s.columns_mm, u = by_rows ? s.rows_u_mm : s.columns_u_mm;
    const std::string along = by_rows ? "row" : "column", size = mm(std::abs(value)) + " mm (± " + mm(u) + ") behind the ";
    char most[16];
    std::snprintf(most, sizeof(most), "%g", limit);
    s.sentence = "The board seems bent: along its " + along + "s " + (value > 0 ? "the two ends lie " + size + "middle" : "the middle lies " + size + "two ends") +
                 "; more than " + most + " mm. A bent board gives a wrong focal length. Check it with a ruler along the middle " + along + ", and use a flat board.";
  } else if (rows == State::CannotTell || columns == State::CannotTell) {
    s.state = State::CannotTell;
    s.sentence = "The pictures cannot tell whether the board is bent by 3 mm. Tilt the board more, and in more directions.";
  } else {
    s.state = State::Quiet;
    s.sentence = "No bend above 3 mm found. A smaller one can still change the focal length.";
  }
}

BoardShape board_shape(const CameraModel& cam, const std::vector<View>& views, const std::optional<targets::TargetConfig>& target) {
  constexpr std::size_t kMinPictures = 8, kFifths = 5;
  if (!target) return not_checked("the record does not say which board it was.");
  if (std::holds_alternative<targets::CheckerboardSet>(*target)) return not_checked("each board is seen in one position only.");
  if (views.size() < kMinPictures) return not_checked("fewer than 8 pictures.");
  const BoardShape no_end = not_checked("the calculation did not end.");

  cv::Vec2d extent;
  const auto* grid = std::get_if<targets::AprilGrid>(&*target);
  if (grid) {
    const auto side = [&](int n) { return grid->tag_size_m * (n + (n - 1) * grid->tag_spacing); };
    extent = {side(grid->tag_cols), side(grid->tag_rows)};
  } else {
    const auto& c = std::get<targets::Checkerboard>(*target);
    extent = {(c.cols - 1) * c.square_size_m, (c.rows - 1) * c.square_size_m};
  }
  if (!(extent[0] > 0) || !(extent[1] > 0)) return no_end;

  std::vector<Picture> pictures;
  std::vector<Pose> poses;
  int away = 0;  // +1: the board's z points away from the camera
  std::vector<std::size_t> order(views.size());
  std::iota(order.begin(), order.end(), std::size_t{0});
  std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return views[a].timestamp_ns < views[b].timestamp_ns; });
  for (const std::size_t i : order) {
    View v = views[i];
    if (v.ids.size() != v.image_points.size() || v.ids.size() != v.object_points.size() || (!v.has_pose && !solve_pose(cam, v))) return no_end;
    Picture p;
    p.t = v.timestamp_ns;
    std::map<int, std::pair<cv::Vec2d, int>> tags;
    if (grid) {
      for (std::size_t k = 0; k < v.ids.size(); ++k) {
        auto& tag = tags[v.ids[k] / 4];
        tag.first += cv::Vec2d(v.image_points[k].x, v.image_points[k].y), ++tag.second;
      }
    }
    cv::Vec3d middle(0, 0, 0);
    for (std::size_t k = 0; k < v.ids.size(); ++k) {
      Corner c;
      c.seen = {v.image_points[k].x, v.image_points[k].y};
      c.x = v.object_points[k].x, c.y = v.object_points[k].y;
      const double X = 2 * c.x / extent[0] - 1, Y = 2 * c.y / extent[1] - 1;
      c.bend = {X * X, Y * Y, X * Y};
      if (grid) {
        const auto& tag = tags[v.ids[k] / 4];
        const cv::Vec2d d = c.seen - tag.first * (1.0 / tag.second);
        const double length = cv::norm(d);
        if (tag.second == 4 && length > 0) c.outwards = d * (1.0 / length);
      }
      middle += cv::Vec3d(c.x, c.y, 0) * (1.0 / static_cast<double>(v.ids.size()));
      p.corners.push_back(c);
    }
    Pose pose;
    cv::Rodrigues(v.rvec, pose.R);
    pose.t = v.tvec;
    const int side = cv::Vec3d(pose.R(0, 2), pose.R(1, 2), pose.R(2, 2)).dot(pose.R * middle + pose.t) > 0 ? 1 : -1;
    if (away != 0 && side != away) return no_end;  // a board is seen from its front only
    away = side;
    pictures.push_back(std::move(p)), poses.push_back(pose);
  }

  VecP p = VecP::all(0);
  p[0] = cam.fx, p[1] = cam.fy, p[2] = cam.cx, p[3] = cam.cy;
  for (std::size_t k = 0; k < std::min<std::size_t>(cam.dist.size(), 5); ++k) p[4 + static_cast<int>(k)] = cam.dist[k];
  Used used;
  used.fill(true);
  used[8] = !cam.is_fisheye();
  used[kShift] = grid != nullptr;

  try {
    std::vector<const Picture*> all;
    for (const auto& x : pictures) all.push_back(&x);
    const Solution whole = solve_shape(p, used, cam.is_fisheye(), all, poses);
    if (!whole.ok) return no_end;
    std::array<cv::Vec3d, kFifths> without;  // a, b, c without each fifth of the pictures, blocks in time
    std::size_t from = 0;
    for (std::size_t f = 0; f < kFifths; ++f) {
      const std::size_t to = from + all.size() / kFifths + (f < all.size() % kFifths ? 1 : 0);
      std::vector<const Picture*> rest;
      std::vector<Pose> start;
      for (std::size_t i = 0; i < all.size(); ++i) if (i < from || i >= to) rest.push_back(all[i]), start.push_back(whole.poses[i]);
      const Solution s = solve_shape(whole.p, used, cam.is_fisheye(), rest, std::move(start));
      if (!s.ok) return no_end;
      without[f] = {s.p[kShape], s.p[kShape + 1], s.p[kShape + 2]};
      from = to;
    }
    const auto own_u = [&](int k) {  // the larger of the solve's own and the jackknife
      double mean = 0, sum = 0;
      for (const auto& w : without) mean += w[k] / kFifths;
      for (const auto& w : without) sum += (w[k] - mean) * (w[k] - mean);
      return std::max(whole.sd[kShape + k], std::sqrt(sum * (kFifths - 1) / kFifths));
    };
    BoardShape out;
    out.rows_mm = away * whole.p[kShape], out.columns_mm = away * whole.p[kShape + 1], out.twist_mm = away * whole.p[kShape + 2];
    out.rows_own_u_mm = own_u(0), out.columns_own_u_mm = own_u(1);
    out.rows_u_mm = std::hypot(out.rows_own_u_mm, kBetweenRecordingsMm), out.columns_u_mm = std::hypot(out.columns_own_u_mm, kBetweenRecordingsMm);
    out.k3_solved = !cam.is_fisheye() && cam.dist.size() < 5;
    judge(out);
    return out;
  } catch (const cv::Exception&) {
    return no_end;
  }
}

}  // namespace mscal::algorithms::camera_intrinsics
