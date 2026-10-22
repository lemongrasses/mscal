#include "checkerboard_set.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

#include <opencv2/imgproc.hpp>

namespace mscal::targets::detail {
namespace {

constexpr double kPi = 3.14159265358979323846;

// Four quadrant kernels of a disk split by two lines through the centre (directions a1, a2),
// Gaussian-weighted by the distance to the centre, each normalised to sum 1.
struct Template {
  cv::Mat a1, a2, b1, b2;
};

Template make_template(double angle1, double angle2, int radius) {
  const int width = 2 * radius + 1;
  Template t;
  for (cv::Mat* m : {&t.a1, &t.a2, &t.b1, &t.b2}) *m = cv::Mat::zeros(width, width, CV_64F);
  const cv::Vec2d n1(-std::sin(angle1), std::cos(angle1)), n2(-std::sin(angle2), std::cos(angle2));
  const double sigma = radius / 2.0;
  for (int v = 0; v < width; ++v) {
    for (int u = 0; u < width; ++u) {
      const cv::Vec2d vec(u - radius, v - radius);
      const double dist = cv::norm(vec);
      const double s1 = vec.dot(n1), s2 = vec.dot(n2);
      const double w = std::exp(-0.5 * dist * dist / (sigma * sigma));
      if (s1 <= -0.1 && s2 <= -0.1) t.a1.at<double>(v, u) = w;
      else if (s1 >= 0.1 && s2 >= 0.1) t.a2.at<double>(v, u) = w;
      else if (s1 <= -0.1 && s2 >= 0.1) t.b1.at<double>(v, u) = w;
      else if (s1 >= 0.1 && s2 <= -0.1) t.b2.at<double>(v, u) = w;
    }
  }
  for (cv::Mat* m : {&t.a1, &t.a2, &t.b1, &t.b2}) {
    const double s = cv::sum(*m)[0];
    if (s > 0) *m /= s;
  }
  return t;
}

// Corner likelihood from the four kernel responses: one diagonal pair bright, the other dark.
double likelihood(double a1, double a2, double b1, double b2) {
  const double mu = (a1 + a2 + b1 + b2) / 4;
  const double case1 = std::min(std::min(a1 - mu, a2 - mu), std::min(mu - b1, mu - b2));
  const double case2 = std::min(std::min(mu - a1, mu - a2), std::min(b1 - mu, b2 - mu));
  return std::max(case1, case2);
}

cv::Mat corner_likelihood(const cv::Mat& img) {
  cv::Mat out = cv::Mat::zeros(img.size(), CV_64F);
  for (int radius : {4, 8, 12}) {
    for (const auto& angles : {cv::Vec2d(0, kPi / 2), cv::Vec2d(kPi / 4, -kPi / 4)}) {
      const Template t = make_template(angles[0], angles[1], radius);
      cv::Mat fa1, fa2, fb1, fb2;
      cv::filter2D(img, fa1, CV_64F, t.a1, cv::Point(-1, -1), 0, cv::BORDER_REPLICATE);
      cv::filter2D(img, fa2, CV_64F, t.a2, cv::Point(-1, -1), 0, cv::BORDER_REPLICATE);
      cv::filter2D(img, fb1, CV_64F, t.b1, cv::Point(-1, -1), 0, cv::BORDER_REPLICATE);
      cv::filter2D(img, fb2, CV_64F, t.b2, cv::Point(-1, -1), 0, cv::BORDER_REPLICATE);
      for (int y = 0; y < img.rows; ++y) {
        auto* o = out.ptr<double>(y);
        const auto *p1 = fa1.ptr<double>(y), *p2 = fa2.ptr<double>(y), *q1 = fb1.ptr<double>(y), *q2 = fb2.ptr<double>(y);
        for (int x = 0; x < img.cols; ++x) o[x] = std::max(o[x], likelihood(p1[x], p2[x], q1[x], q2[x]));
      }
    }
  }
  return out;
}

// Local maxima above `tau` in (2n+1)^2 windows, scanning blocks of (n+1)^2.
std::vector<cv::Point> non_maximum_suppression(const cv::Mat& m, int n, double tau, int margin) {
  std::vector<cv::Point> out;
  for (int y = n + margin; y < m.rows - n - margin; y += n + 1) {
    for (int x = n + margin; x < m.cols - n - margin; x += n + 1) {
      int bx = x, by = y;
      double best = m.at<double>(y, x);
      for (int v = y; v <= std::min(y + n, m.rows - 1); ++v) {
        for (int u = x; u <= std::min(x + n, m.cols - 1); ++u) {
          if (m.at<double>(v, u) > best) best = m.at<double>(v, u), bx = u, by = v;
        }
      }
      if (best < tau) continue;
      bool is_max = true;
      for (int v = std::max(by - n, 0); v <= std::min(by + n, m.rows - 1) && is_max; ++v) {
        for (int u = std::max(bx - n, 0); u <= std::min(bx + n, m.cols - 1); ++u) {
          if (m.at<double>(v, u) > best) {
            is_max = false;
            break;
          }
        }
      }
      if (is_max && bx >= margin + n && by >= margin + n && bx < m.cols - margin - n && by < m.rows - margin - n) {
        out.emplace_back(bx, by);
      }
    }
  }
  std::sort(out.begin(), out.end(), [](const cv::Point& a, const cv::Point& b) { return a.y != b.y ? a.y < b.y : a.x < b.x; });
  out.erase(std::unique(out.begin(), out.end()), out.end());
  return out;
}

// Two dominant edge directions from a weighted histogram of gradient orientations
// (32 bins over [0, pi), circular Gaussian smoothing, hill-climbing to modes).
bool edge_orientations(const std::vector<double>& angles, const std::vector<double>& weights, cv::Vec2d* v1, cv::Vec2d* v2) {
  constexpr int kBins = 32;
  std::vector<double> hist(kBins, 0.0);
  for (std::size_t i = 0; i < angles.size(); ++i) {
    double a = angles[i] + kPi / 2;  // gradient normal -> edge direction
    if (a >= kPi) a -= kPi;
    const int bin = std::clamp(static_cast<int>(std::floor(a / (kPi / kBins))), 0, kBins - 1);
    hist[static_cast<std::size_t>(bin)] += weights[i];
  }
  std::vector<double> smooth(kBins, 0.0);
  for (int i = 0; i < kBins; ++i) {
    for (int k = -3; k <= 3; ++k) {
      smooth[static_cast<std::size_t>(i)] += hist[static_cast<std::size_t>((i + k + kBins) % kBins)] * std::exp(-0.5 * k * k);
    }
  }
  if (*std::max_element(smooth.begin(), smooth.end()) < 1e-5) return false;
  std::vector<std::pair<double, int>> modes;  // (height, bin)
  for (int i = 0; i < kBins; ++i) {
    int j = i;
    for (;;) {  // hill-climb
      const int l = (j - 1 + kBins) % kBins, r = (j + 1) % kBins;
      const auto h = [&](int b) { return smooth[static_cast<std::size_t>(b)]; };
      if (h(l) > h(j) && h(l) >= h(r)) j = l;
      else if (h(r) > h(j)) j = r;
      else break;
    }
    if (std::none_of(modes.begin(), modes.end(), [&](const auto& m) { return m.second == j; })) {
      modes.emplace_back(smooth[static_cast<std::size_t>(j)], j);
    }
  }
  if (modes.size() < 2) return false;
  std::sort(modes.begin(), modes.end(), std::greater<>());
  double a1 = modes[0].second * kPi / kBins, a2 = modes[1].second * kPi / kBins;
  if (a1 > a2) std::swap(a1, a2);
  const double delta = std::min(a2 - a1, a1 + kPi - a2);
  if (delta <= 0.3) return false;
  *v1 = cv::Vec2d(std::cos(a1), std::sin(a1));
  *v2 = cv::Vec2d(std::cos(a2), std::sin(a2));
  return true;
}

cv::Vec2d smallest_eigenvector(const cv::Matx22d& a) {
  cv::Mat evals, evecs;
  cv::eigen(cv::Mat(a), evals, evecs);  // descending eigenvalues
  return cv::Vec2d(evecs.at<double>(1, 0), evecs.at<double>(1, 1));
}

// Refines edge directions and the corner position (gradient least squares over edge pixels).
bool refine_corner(const cv::Mat& du, const cv::Mat& dv, const cv::Mat& angle, const cv::Mat& weight, Corner& c) {
  constexpr int r = 10;
  const int cu = static_cast<int>(std::lround(c.p.x)), cv_ = static_cast<int>(std::lround(c.p.y));
  const int u0 = std::max(cu - r, 0), u1 = std::min(cu + r, du.cols - 1);
  const int v0 = std::max(cv_ - r, 0), v1 = std::min(cv_ + r, du.rows - 1);
  std::vector<double> angles, weights;
  for (int v = v0; v <= v1; ++v) {
    for (int u = u0; u <= u1; ++u) {
      angles.push_back(angle.at<double>(v, u));
      weights.push_back(weight.at<double>(v, u));
    }
  }
  if (!edge_orientations(angles, weights, &c.v1, &c.v2)) return false;
  cv::Matx22d a1 = cv::Matx22d::zeros(), a2 = cv::Matx22d::zeros();
  for (int v = v0; v <= v1; ++v) {
    for (int u = u0; u <= u1; ++u) {
      const cv::Vec2d g(du.at<double>(v, u), dv.at<double>(v, u));
      const double n = cv::norm(g);
      if (n < 0.1) continue;
      const cv::Vec2d o = g / n;
      const cv::Matx22d gg(g[0] * g[0], g[0] * g[1], g[0] * g[1], g[1] * g[1]);
      if (std::abs(o.dot(c.v1)) < 0.25) a1 += gg;
      if (std::abs(o.dot(c.v2)) < 0.25) a2 += gg;
    }
  }
  c.v1 = smallest_eigenvector(a1);
  c.v2 = smallest_eigenvector(a2);
  cv::Matx22d G = cv::Matx22d::zeros();
  cv::Vec2d b(0, 0);
  for (int v = v0; v <= v1; ++v) {
    for (int u = u0; u <= u1; ++u) {
      if (u == cu && v == cv_) continue;
      const cv::Vec2d g(du.at<double>(v, u), dv.at<double>(v, u));
      const double n = cv::norm(g);
      if (n < 0.1) continue;
      const cv::Vec2d o = g / n;
      const cv::Vec2d w(u - cu, v - cv_);
      const double d1 = cv::norm(w - w.dot(c.v1) * c.v1), d2 = cv::norm(w - w.dot(c.v2) * c.v2);
      if ((d1 < 3 && std::abs(o.dot(c.v1)) < 0.25) || (d2 < 3 && std::abs(o.dot(c.v2)) < 0.25)) {
        const cv::Matx22d H(g[0] * g[0], g[0] * g[1], g[0] * g[1], g[1] * g[1]);
        G += H;
        b += H * cv::Vec2d(u, v);
      }
    }
  }
  if (std::abs(cv::determinant(G)) < 1e-9) return false;
  const cv::Vec2d p = G.inv() * b;
  if (cv::norm(p - cv::Vec2d(c.p.x, c.p.y)) >= 4) return false;
  c.p = cv::Point2d(p[0], p[1]);
  return true;
}

double correlation_score(const cv::Mat& img, const cv::Mat& weight, const Corner& c, int radius) {
  const int cu = static_cast<int>(std::lround(c.p.x)), cv_ = static_cast<int>(std::lround(c.p.y));
  if (cu - radius < 0 || cv_ - radius < 0 || cu + radius >= img.cols || cv_ + radius >= img.rows) return 0.0;
  const cv::Rect roi(cu - radius, cv_ - radius, 2 * radius + 1, 2 * radius + 1);
  const cv::Mat patch = img(roi), wpatch = weight(roi);
  // Gradient score: correlation of gradient magnitude with an ideal two-line edge pattern.
  cv::Mat filter(roi.size(), CV_64F, cv::Scalar(-1.0));
  for (int y = 0; y < roi.height; ++y) {
    for (int x = 0; x < roi.width; ++x) {
      const cv::Vec2d p1(x - radius, y - radius);
      if (cv::norm(p1 - p1.dot(c.v1) * c.v1) <= 1.5 || cv::norm(p1 - p1.dot(c.v2) * c.v2) <= 1.5) {
        filter.at<double>(y, x) = 1.0;
      }
    }
  }
  const auto standardise = [](const cv::Mat& m) {
    cv::Scalar mean, sd;
    cv::meanStdDev(m, mean, sd);
    cv::Mat out = m - mean[0];
    if (sd[0] > 0) out /= sd[0];
    return out;
  };
  const double n = static_cast<double>(roi.area());
  const double score_gradient = std::max(standardise(wpatch).dot(standardise(filter)) / (n - 1), 0.0);
  // Intensity score: the corner template oriented along the measured edges.
  const Template t = make_template(std::atan2(c.v1[1], c.v1[0]), std::atan2(c.v2[1], c.v2[0]), radius);
  const double score_intensity = std::max(likelihood(t.a1.dot(patch), t.a2.dot(patch), t.b1.dot(patch), t.b2.dot(patch)), 0.0);
  return score_gradient * score_intensity;
}

// --- board growing ---------------------------------------------------------

using Grid = std::vector<std::vector<int>>;  // [row][col] corner indices

double board_energy(const Grid& g, const std::vector<Corner>& corners) {
  if (g.empty()) return std::numeric_limits<double>::infinity();
  const auto rows = g.size(), cols = g[0].size();
  double structure = 0.0;
  const auto triple = [&](int i, int j, int k) {
    const cv::Point2d &a = corners[static_cast<std::size_t>(i)].p, &b = corners[static_cast<std::size_t>(j)].p,
                      &c = corners[static_cast<std::size_t>(k)].p;
    structure = std::max(structure, cv::norm(a + c - 2 * b) / std::max(cv::norm(a - c), 1e-9));
  };
  for (std::size_t r = 0; r < rows; ++r) {
    for (std::size_t c = 0; c + 2 < cols; ++c) triple(g[r][c], g[r][c + 1], g[r][c + 2]);
  }
  for (std::size_t c = 0; c < cols; ++c) {
    for (std::size_t r = 0; r + 2 < rows; ++r) triple(g[r][c], g[r + 1][c], g[r + 2][c]);
  }
  const double n = static_cast<double>(rows * cols);
  return -n + n * structure;
}

std::vector<char> used_mask(const Grid& g, std::size_t n) {
  std::vector<char> used(n, 0);
  for (const auto& row : g) {
    for (int i : row) {
      if (i >= 0) used[static_cast<std::size_t>(i)] = 1;
    }
  }
  return used;
}

// Nearest unused corner along direction v from corner `from` (distance along v plus 5x the
// perpendicular offset), or -1.
int directional_neighbor(int from, const cv::Vec2d& v, const std::vector<char>& used, const std::vector<Corner>& corners,
                         double* dist_out) {
  int best = -1;
  double best_score = std::numeric_limits<double>::infinity(), best_dist = 0;
  const cv::Point2d p0 = corners[static_cast<std::size_t>(from)].p;
  for (std::size_t i = 0; i < corners.size(); ++i) {
    if (used[i]) continue;
    const cv::Vec2d d(corners[i].p.x - p0.x, corners[i].p.y - p0.y);
    const double along = d.dot(v);
    if (along < 0) continue;
    const double score = along + 5 * cv::norm(d - along * v);
    if (score < best_score) best_score = score, best = static_cast<int>(i), best_dist = along;
  }
  if (dist_out) *dist_out = best_dist;
  return best;
}

Grid init_board(int seed, const std::vector<Corner>& corners) {
  if (corners.size() < 9) return {};
  Grid g(3, std::vector<int>(3, -1));
  const cv::Vec2d v1 = corners[static_cast<std::size_t>(seed)].v1, v2 = corners[static_cast<std::size_t>(seed)].v2;
  g[1][1] = seed;
  std::vector<double> d1(2), d2(6);
  auto used = used_mask(g, corners.size());
  const auto step = [&](int from, const cv::Vec2d& v, double* d) {
    if (from < 0) return -1;
    const int n = directional_neighbor(from, v, used, corners, d);
    if (n >= 0) used[static_cast<std::size_t>(n)] = 1;
    return n;
  };
  g[1][2] = step(seed, v1, &d1[0]);
  g[1][0] = step(seed, -v1, &d1[1]);
  g[2][1] = step(seed, v2, &d2[0]);
  g[0][1] = step(seed, -v2, &d2[1]);
  g[0][0] = step(g[1][0], -v2, &d2[2]);
  g[2][0] = step(g[1][0], v2, &d2[3]);
  g[0][2] = step(g[1][2], -v2, &d2[4]);
  g[2][2] = step(g[1][2], v2, &d2[5]);
  for (const auto& row : g) {
    if (std::any_of(row.begin(), row.end(), [](int i) { return i < 0; })) return {};
  }
  const auto spread = [](const std::vector<double>& d) {
    const double mean = std::accumulate(d.begin(), d.end(), 0.0) / static_cast<double>(d.size());
    double var = 0;
    for (double x : d) var += (x - mean) * (x - mean);
    return mean > 0 ? std::sqrt(var / static_cast<double>(d.size() - 1)) / mean : 1e9;
  };
  if (spread(d1) > 0.3 || spread(d2) > 0.3) return {};
  return g;
}

// Predicts the next corner after p1 -> p2 -> p3 (extrapolating direction and spacing).
cv::Point2d predict(const cv::Point2d& p1, const cv::Point2d& p2, const cv::Point2d& p3) {
  const cv::Point2d v1 = p2 - p1, v2 = p3 - p2;
  const double a1 = std::atan2(v1.y, v1.x), a2 = std::atan2(v2.y, v2.x);
  const double a3 = 2 * a2 - a1;
  const double s3 = 2 * cv::norm(v2) - cv::norm(v1);
  return p3 + 0.75 * s3 * cv::Point2d(std::cos(a3), std::sin(a3));
}

// Grows the board by one row or column on `side` (0 right, 1 bottom, 2 left, 3 top).
Grid grow(const Grid& g, int side, const std::vector<Corner>& corners) {
  const int rows = static_cast<int>(g.size()), cols = static_cast<int>(g[0].size());
  const auto P = [&](int r, int c) { return corners[static_cast<std::size_t>(g[static_cast<std::size_t>(r)][static_cast<std::size_t>(c)])].p; };
  std::vector<cv::Point2d> pred;
  if (side == 0) for (int r = 0; r < rows; ++r) pred.push_back(predict(P(r, cols - 3), P(r, cols - 2), P(r, cols - 1)));
  if (side == 1) for (int c = 0; c < cols; ++c) pred.push_back(predict(P(rows - 3, c), P(rows - 2, c), P(rows - 1, c)));
  if (side == 2) for (int r = 0; r < rows; ++r) pred.push_back(predict(P(r, 2), P(r, 1), P(r, 0)));
  if (side == 3) for (int c = 0; c < cols; ++c) pred.push_back(predict(P(2, c), P(1, c), P(0, c)));
  const auto used = used_mask(g, corners.size());
  std::vector<int> cand;
  for (std::size_t i = 0; i < corners.size(); ++i) {
    if (!used[i]) cand.push_back(static_cast<int>(i));
  }
  if (cand.size() < pred.size()) return {};
  // Greedy closest assignment over each prediction's few nearest candidates.
  struct Pair {
    double d;
    int cand, pred;
  };
  constexpr std::size_t kNearest = 4;
  std::vector<Pair> pairs;
  std::vector<Pair> near;
  for (std::size_t j = 0; j < pred.size(); ++j) {
    near.clear();
    for (int i : cand) near.push_back({cv::norm(corners[static_cast<std::size_t>(i)].p - pred[j]), i, static_cast<int>(j)});
    const auto k = std::min(kNearest, near.size());
    std::partial_sort(near.begin(), near.begin() + static_cast<std::ptrdiff_t>(k), near.end(),
                      [](const Pair& a, const Pair& b) { return a.d < b.d; });
    pairs.insert(pairs.end(), near.begin(), near.begin() + static_cast<std::ptrdiff_t>(k));
  }
  std::sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) { return a.d < b.d; });
  std::vector<int> assigned(pred.size(), -1);
  std::vector<char> taken(corners.size(), 0);
  for (const auto& p : pairs) {
    if (assigned[static_cast<std::size_t>(p.pred)] >= 0 || taken[static_cast<std::size_t>(p.cand)]) continue;
    assigned[static_cast<std::size_t>(p.pred)] = p.cand;
    taken[static_cast<std::size_t>(p.cand)] = 1;
  }
  if (std::any_of(assigned.begin(), assigned.end(), [](int a) { return a < 0; })) return {};
  Grid out = g;
  if (side == 0) for (int r = 0; r < rows; ++r) out[static_cast<std::size_t>(r)].push_back(assigned[static_cast<std::size_t>(r)]);
  if (side == 2) for (int r = 0; r < rows; ++r) out[static_cast<std::size_t>(r)].insert(out[static_cast<std::size_t>(r)].begin(), assigned[static_cast<std::size_t>(r)]);
  if (side == 1) out.push_back(assigned);
  if (side == 3) out.insert(out.begin(), assigned);
  return out;
}

}  // namespace

std::vector<Corner> find_corners(const cv::Mat& gray, const BoardSetParams& params) {
  cv::Mat img;
  gray.convertTo(img, CV_64F);
  double lo = 0, hi = 0;
  cv::minMaxLoc(img, &lo, &hi);
  img = (img - lo) / std::max(hi - lo, 1e-9);
  const cv::Mat like = corner_likelihood(img);
  cv::Mat du, dv;
  cv::filter2D(img, du, CV_64F, cv::Matx13d(-1, 0, 1), cv::Point(-1, -1), 0, cv::BORDER_REPLICATE);
  cv::filter2D(img, dv, CV_64F, cv::Matx31d(-1, 0, 1), cv::Point(-1, -1), 0, cv::BORDER_REPLICATE);
  cv::Mat angle(img.size(), CV_64F), weight(img.size(), CV_64F);
  for (int y = 0; y < img.rows; ++y) {
    for (int x = 0; x < img.cols; ++x) {
      double a = std::atan2(dv.at<double>(y, x), du.at<double>(y, x));
      if (a < 0) a += kPi;
      if (a >= kPi) a -= kPi;
      angle.at<double>(y, x) = a;
      weight.at<double>(y, x) = std::hypot(du.at<double>(y, x), dv.at<double>(y, x));
    }
  }
  std::vector<Corner> out;
  for (const auto& p : non_maximum_suppression(like, 3, params.nms_threshold, 5)) {
    Corner c;
    c.p = cv::Point2d(p.x, p.y);
    if (!refine_corner(du, dv, angle, weight, c)) continue;
    for (int radius : {4, 8, 12}) c.score = std::max(c.score, correlation_score(img, weight, c, radius));
    if (c.score >= params.corner_threshold) out.push_back(c);
  }
  return out;
}

std::vector<BoardGrid> grow_boards(const std::vector<Corner>& corners, const BoardSetParams& params) {
  std::vector<Grid> boards;
  std::vector<double> energies;
  std::vector<char> on_board(corners.size(), 0);  // seeds already inside an accepted board are skipped
  for (std::size_t seed = 0; seed < corners.size(); ++seed) {
    if (on_board[seed]) continue;
    Grid g = init_board(static_cast<int>(seed), corners);
    if (g.empty() || board_energy(g, corners) > 0) continue;
    double energy = board_energy(g, corners);
    for (;;) {
      Grid best;
      double best_energy = energy;
      for (int side = 0; side < 4; ++side) {
        Grid p = grow(g, side, corners);
        if (p.empty()) continue;
        const double e = board_energy(p, corners);
        if (e < best_energy) best_energy = e, best = std::move(p);
      }
      if (best.empty()) break;
      g = std::move(best);
      energy = best_energy;
    }
    if (energy >= params.max_energy) continue;
    // Overlapping boards: keep the lower energy.
    const auto mine = used_mask(g, corners.size());
    std::vector<std::size_t> overlapping;
    for (std::size_t b = 0; b < boards.size(); ++b) {
      const auto theirs = used_mask(boards[b], corners.size());
      for (std::size_t i = 0; i < corners.size(); ++i) {
        if (mine[i] && theirs[i]) {
          overlapping.push_back(b);
          break;
        }
      }
    }
    if (std::any_of(overlapping.begin(), overlapping.end(), [&](std::size_t b) { return energies[b] <= energy; })) continue;
    for (auto it = overlapping.rbegin(); it != overlapping.rend(); ++it) {
      boards.erase(boards.begin() + static_cast<std::ptrdiff_t>(*it));
      energies.erase(energies.begin() + static_cast<std::ptrdiff_t>(*it));
    }
    for (std::size_t i = 0; i < corners.size(); ++i) on_board[i] = on_board[i] || mine[i];
    boards.push_back(std::move(g));
    energies.push_back(energy);
  }
  std::vector<BoardGrid> out;
  for (const auto& g : boards) {
    BoardGrid b;
    b.rows = static_cast<int>(g.size());
    b.cols = static_cast<int>(g[0].size());
    for (const auto& row : g) b.idx.insert(b.idx.end(), row.begin(), row.end());
    out.push_back(std::move(b));
  }
  return out;
}

}  // namespace mscal::targets::detail
