#include "planes.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>

#include <opencv2/calib3d.hpp>

namespace mscal::algorithms::lidar_camera {
namespace {

constexpr double kPi = 3.14159265358979323846;

// Symmetric 3x3 eigen-decomposition; eigenvalues ascending, eigenvectors as rows.
void eigen_sym(const cv::Matx33d& m, cv::Vec3d* values, cv::Matx33d* vectors) {
  cv::Mat w, v;
  cv::eigen(cv::Mat(m), w, v);  // descending
  for (int i = 0; i < 3; ++i) {
    (*values)[i] = w.at<double>(2 - i);
    for (int j = 0; j < 3; ++j) (*vectors)(i, j) = v.at<double>(2 - i, j);
  }
}

struct Moments {
  cv::Vec3d sum{0, 0, 0};
  cv::Matx33d outer = cv::Matx33d::zeros();
  std::size_t n = 0;
  void add(const cv::Vec3d& p) {
    sum += p;
    outer += p * p.t();
    ++n;
  }
  cv::Vec3d mean() const { return sum / static_cast<double>(n); }
  cv::Matx33d covariance() const {
    const cv::Vec3d m = mean();
    return outer * (1.0 / static_cast<double>(n)) - m * m.t();
  }
};

// Uniform grid for radius queries.
class Grid {
 public:
  Grid(const std::vector<cv::Vec3d>& pts, double cell) : pts_(pts), cell_(cell) {
    for (std::size_t i = 0; i < pts.size(); ++i) cells_[key(cell_of(pts[i]))].push_back(static_cast<int>(i));
  }
  void radius(const cv::Vec3d& p, double r, std::vector<int>& out) const {
    out.clear();
    const cv::Vec3i c = cell_of(p);
    const int k = static_cast<int>(std::ceil(r / cell_));
    for (int dx = -k; dx <= k; ++dx) {
      for (int dy = -k; dy <= k; ++dy) {
        for (int dz = -k; dz <= k; ++dz) {
          const auto it = cells_.find(key({c[0] + dx, c[1] + dy, c[2] + dz}));
          if (it == cells_.end()) continue;
          for (int i : it->second) {
            if (cv::norm(pts_[static_cast<std::size_t>(i)] - p) <= r) out.push_back(i);
          }
        }
      }
    }
  }

 private:
  cv::Vec3i cell_of(const cv::Vec3d& p) const {
    return {static_cast<int>(std::floor(p[0] / cell_)), static_cast<int>(std::floor(p[1] / cell_)),
            static_cast<int>(std::floor(p[2] / cell_))};
  }
  static std::int64_t key(const cv::Vec3i& c) {
    const auto u = [](int v) { return static_cast<std::int64_t>(v + (1 << 20)) & 0x1FFFFF; };
    return (u(c[0]) << 42) | (u(c[1]) << 21) | u(c[2]);
  }
  const std::vector<cv::Vec3d>& pts_;
  double cell_;
  std::unordered_map<std::int64_t, std::vector<int>> cells_;
};

cv::Matx33d exp_so3(const cv::Vec3d& w) {
  cv::Matx33d R;
  cv::Rodrigues(w, R);
  return R;
}

}  // namespace

Plane oriented(cv::Vec3d n, double d) {
  const double len = cv::norm(n);
  n /= len;
  d /= len;
  if (d < 0) n = -n, d = -d;
  return {n, d};
}

Plane fit_plane(const std::vector<cv::Vec3d>& pts, double* rms, double* normal_sigma_deg) {
  // Two passes (centred covariance) for accuracy; region growing uses the running form.
  cv::Vec3d mean(0, 0, 0);
  for (const auto& p : pts) mean += p / static_cast<double>(pts.size());
  cv::Matx33d cov = cv::Matx33d::zeros();
  for (const auto& p : pts) cov += (p - mean) * (p - mean).t();
  cov *= 1.0 / static_cast<double>(pts.size());
  cv::Vec3d values;
  cv::Matx33d vectors;
  eigen_sym(cov, &values, &vectors);
  const cv::Vec3d n(vectors(0, 0), vectors(0, 1), vectors(0, 2));
  // RMS from the residuals, not sqrt(smallest eigenvalue): for near-exact planes that eigenvalue is
  // rounding noise (~eps * largest) and its square root is ~1e-9 m, platform dependent.
  double ss = 0;
  for (const auto& p : pts) ss += std::pow(n.dot(p - mean), 2);
  const double r = std::sqrt(ss / static_cast<double>(pts.size()));
  if (rms) *rms = r;
  if (normal_sigma_deg) {  // tilt about the narrower in-plane axis: rms / (spread * sqrt(N))
    const double spread = std::sqrt(std::max(values[1], 1e-12));
    *normal_sigma_deg = std::atan(r / (spread * std::sqrt(static_cast<double>(pts.size())))) * 180.0 / kPi;
  }
  return oriented(n, -n.dot(mean));
}

Plane fit_plane_trimmed(std::vector<cv::Vec3d> pts, std::size_t min_points, double* rms, double* normal_sigma_deg,
                        std::size_t* used) {
  double r = 0, sigma = 0;
  Plane p = fit_plane(pts, &r, &sigma);
  for (int it = 0; it < 3 && pts.size() > 10; ++it) {
    std::vector<cv::Vec3d> kept;
    for (const auto& q : pts) {
      if (std::abs(p.n.dot(q) + p.d) <= 2.5 * std::max(r, 1e-3)) kept.push_back(q);
    }
    if (kept.size() == pts.size() || kept.size() < min_points) break;
    pts = std::move(kept);
    p = fit_plane(pts, &r, &sigma);
  }
  if (rms) *rms = r;
  if (normal_sigma_deg) *normal_sigma_deg = sigma;
  if (used) *used = pts.size();
  return p;
}

Plane to_lidar(const Plane& cam, const cv::Matx33d& R, const cv::Vec3d& t) {
  // n_c . (R x + t) + d_c = 0  ->  (R^T n_c) . x + (d_c + n_c . t) = 0
  return {R.t() * cam.n, cam.d + cam.n.dot(t)};
}

std::vector<cv::Vec3d> voxel_downsample(const std::vector<cv::Vec3d>& pts, double voxel) {
  std::unordered_map<std::int64_t, std::pair<cv::Vec3d, int>> acc;
  acc.reserve(pts.size() / 4);
  for (const auto& p : pts) {
    const auto u = [&](double v) { return static_cast<std::int64_t>(std::floor(v / voxel) + (1 << 20)) & 0x1FFFFF; };
    auto& a = acc[(u(p[0]) << 42) | (u(p[1]) << 21) | u(p[2])];
    a.first += p;
    ++a.second;
  }
  std::vector<cv::Vec3d> out;
  out.reserve(acc.size());
  for (const auto& [k, a] : acc) out.push_back(a.first / a.second);
  // Deterministic order (hash-map iteration order is not).
  std::sort(out.begin(), out.end(), [](const cv::Vec3d& a, const cv::Vec3d& b) {
    return a[0] != b[0] ? a[0] < b[0] : a[1] != b[1] ? a[1] < b[1] : a[2] < b[2];
  });
  return out;
}

std::vector<Segment> segment_planes(const std::vector<cv::Vec3d>& pts, const SegmentParams& params) {
  const Grid grid(pts, params.radius);
  const std::size_t n = pts.size();
  std::vector<std::vector<int>> nb(n);
  std::vector<cv::Vec3d> normals(n);
  std::vector<double> curvature(n, 1.0);
  for (std::size_t i = 0; i < n; ++i) {
    grid.radius(pts[i], params.radius, nb[i]);
    if (nb[i].size() < 5) continue;
    Moments m;
    for (int j : nb[i]) m.add(pts[static_cast<std::size_t>(j)]);
    cv::Vec3d values;
    cv::Matx33d vectors;
    eigen_sym(m.covariance(), &values, &vectors);
    normals[i] = cv::Vec3d(vectors(0, 0), vectors(0, 1), vectors(0, 2));
    const double total = values[0] + values[1] + values[2];
    curvature[i] = total > 0 ? values[0] / total : 1.0;
  }
  std::vector<std::size_t> order(n);
  for (std::size_t i = 0; i < n; ++i) order[i] = i;
  std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return curvature[a] < curvature[b]; });
  const double cos_max = std::cos(params.max_angle_deg * kPi / 180.0);
  std::vector<int> label(n, -1);
  std::vector<Segment> out;
  int next = 0;
  for (std::size_t seed : order) {
    if (label[seed] >= 0 || curvature[seed] > params.max_curvature) continue;
    const int id = next++;
    label[seed] = id;
    std::vector<std::size_t> members{seed}, stack{seed};
    cv::Vec3d n0 = normals[seed], p0 = pts[seed];
    Moments m;
    m.add(pts[seed]);
    while (!stack.empty()) {
      const std::size_t i = stack.back();
      stack.pop_back();
      for (int jj : nb[i]) {
        const auto j = static_cast<std::size_t>(jj);
        if (label[j] >= 0 || curvature[j] >= 1.0) continue;
        if (std::abs(normals[j].dot(n0)) < cos_max || std::abs((pts[j] - p0).dot(n0)) > params.max_offset) continue;
        label[j] = id;
        stack.push_back(j);
        members.push_back(j);
        m.add(pts[j]);
        if (members.size() % 200 == 0) {  // follow the region's plane as it grows
          cv::Vec3d values;
          cv::Matx33d vectors;
          eigen_sym(m.covariance(), &values, &vectors);
          n0 = cv::Vec3d(vectors(0, 0), vectors(0, 1), vectors(0, 2));
          p0 = m.mean();
        }
      }
    }
    if (members.size() < params.min_points) continue;
    Segment s;
    for (std::size_t j : members) s.points.push_back(pts[j]);
    s.plane = fit_plane(s.points, &s.rms);
    out.push_back(std::move(s));
  }
  return out;
}

Pose align_planes(const std::vector<std::pair<Plane, Plane>>& pairs, const cv::Vec3d& t_prior, double lambda) {
  Pose pose;
  cv::Matx33d H = cv::Matx33d::zeros();
  for (const auto& [c, l] : pairs) H += l.n * c.n.t();
  cv::Mat w, u, vt;
  cv::SVD::compute(cv::Mat(H), w, u, vt);
  const cv::Matx33d U(u), V = cv::Matx33d(vt).t();
  const double s = cv::determinant(V * U.t()) < 0 ? -1.0 : 1.0;
  pose.R = V * cv::Matx33d(1, 0, 0, 0, 1, 0, 0, 0, s) * U.t();
  cv::Matx33d A = lambda * cv::Matx33d::eye();
  cv::Vec3d b = lambda * t_prior;
  for (const auto& [c, l] : pairs) {
    A += c.n * c.n.t();
    b += c.n * (l.d - c.d);
  }
  pose.t = A.inv() * b;
  return pose;
}

double point_to_plane_rms(const std::vector<PlaneGroup>& groups, const Pose& pose, double scale) {
  double sum = 0;
  std::size_t n = 0;
  for (const auto& g : groups) {
    for (const auto& p : g.lidar_points) {
      const double r = g.cam_plane.n.dot(pose.R * p + pose.t) + scale * g.cam_plane.d;
      sum += r * r;
      ++n;
    }
  }
  return n ? std::sqrt(sum / static_cast<double>(n)) : std::nan("");
}

RefineResult refine_point_to_plane(const std::vector<PlaneGroup>& groups, const Pose& init, int max_iterations,
                                   bool estimate_scale, double init_scale) {
  RefineResult res;
  res.pose = init;
  for (const auto& g : groups) res.points += g.lidar_points.size();
  const int np = estimate_scale ? 7 : 6;
  if (res.points < static_cast<std::size_t>(np)) return res;
  // Parameters: rotation increment (R <- exp(omega) R), translation, [distance scale].
  const auto normal_equations = [&](const Pose& pose, double s, cv::Mat* A, cv::Mat* b) {
    *A = cv::Mat::zeros(np, np, CV_64F);
    *b = cv::Mat::zeros(np, 1, CV_64F);
    double cost = 0;
    double J[7];
    for (const auto& g : groups) {
      const cv::Vec3d& n = g.cam_plane.n;
      for (const auto& p : g.lidar_points) {
        const cv::Vec3d q = pose.R * p;
        const double r = n.dot(q + pose.t) + s * g.cam_plane.d;
        const cv::Vec3d jw = q.cross(n);  // d r / d omega
        J[0] = jw[0], J[1] = jw[1], J[2] = jw[2], J[3] = n[0], J[4] = n[1], J[5] = n[2], J[6] = g.cam_plane.d;
        for (int i = 0; i < np; ++i) {
          b->at<double>(i) += g.weight * J[i] * r;
          for (int j = 0; j < np; ++j) A->at<double>(i, j) += g.weight * J[i] * J[j];
        }
        cost += g.weight * r * r;
      }
    }
    return cost;
  };
  cv::Mat A, b;
  double scale = estimate_scale ? init_scale : 1.0;
  double cost = normal_equations(res.pose, scale, &A, &b), lambda = 1e-4;
  for (int it = 0; it < max_iterations; ++it) {
    bool improved = false;
    while (lambda < 1e6) {
      cv::Mat Ad = A.clone();
      for (int k = 0; k < np; ++k) Ad.at<double>(k, k) *= 1.0 + lambda;
      cv::Mat dx;
      if (!cv::solve(Ad, -b, dx, cv::DECOMP_CHOLESKY)) {
        lambda *= 10;
        continue;
      }
      Pose trial;
      trial.R = exp_so3(cv::Vec3d(dx.at<double>(0), dx.at<double>(1), dx.at<double>(2))) * res.pose.R;
      trial.t = res.pose.t + cv::Vec3d(dx.at<double>(3), dx.at<double>(4), dx.at<double>(5));
      const double trial_scale = estimate_scale ? scale + dx.at<double>(6) : 1.0;
      cv::Mat A2, b2;
      const double c2 = normal_equations(trial, trial_scale, &A2, &b2);
      if (c2 < cost) {
        const bool converged = cost - c2 < 1e-12 * cost || cv::norm(dx) < 1e-10;
        res.pose = trial, scale = trial_scale, cost = c2, A = A2, b = b2, improved = true;
        lambda = std::max(lambda / 10, 1e-9);
        if (converged) it = max_iterations;
        break;
      }
      lambda *= 10;
    }
    if (!improved) break;
  }
  const double dof = static_cast<double>(res.points) - np;
  const double sigma2 = dof > 0 ? cost / dof : 0.0;
  cv::Mat Ainv;
  const bool invertible = cv::invert(A, Ainv, cv::DECOMP_CHOLESKY) != 0.0;
  res.covariance = cv::Matx66d::eye() * 1e6;
  if (invertible) {
    for (int i = 0; i < 6; ++i) {
      for (int j = 0; j < 6; ++j) res.covariance(i, j) = Ainv.at<double>(i, j) * sigma2;
    }
  }
  res.scale = scale;
  res.rms = point_to_plane_rms(groups, res.pose, scale);  // unweighted
  res.ok = invertible && std::isfinite(cost);
  return res;
}

cv::Matx33d rotation_from_normals(const std::vector<std::pair<cv::Vec3d, cv::Vec3d>>& pairs) {
  cv::Matx33d H = cv::Matx33d::zeros();
  for (const auto& [a, b] : pairs) H += a * b.t();
  cv::Mat w, u, vt;
  cv::SVD::compute(cv::Mat(H), w, u, vt);
  const cv::Matx33d U(u), V = cv::Matx33d(vt).t();
  const double s = cv::determinant(V * U.t()) < 0 ? -1.0 : 1.0;
  return V * cv::Matx33d(1, 0, 0, 0, 1, 0, 0, 0, s) * U.t();
}

RefineResult solve_from_normals(const std::vector<PlaneGroup>& groups, const Pose& init, std::size_t min_points,
                                bool estimate_scale) {
  RefineResult res;
  res.pose = init;
  std::vector<std::pair<cv::Vec3d, cv::Vec3d>> pairs;
  for (const auto& g : groups) {
    if (g.lidar_points.size() < min_points) continue;
    cv::Vec3d n = fit_plane_trimmed(g.lidar_points, min_points).n;
    if ((init.R * n).dot(g.cam_plane.n) < 0) n = -n;
    pairs.push_back({n, g.cam_plane.n});
  }
  if (pairs.size() < 2) return res;
  res.pose.R = rotation_from_normals(pairs);
  // With R fixed the residual n . (R p) + n . t + s d is linear in (t, s).
  const int np = estimate_scale ? 4 : 3;
  cv::Mat A = cv::Mat::zeros(np, np, CV_64F), b = cv::Mat::zeros(np, 1, CV_64F);
  double J[4];
  for (const auto& g : groups) {
    const cv::Vec3d& n = g.cam_plane.n;
    for (const auto& p : g.lidar_points) {
      const double r0 = n.dot(res.pose.R * p) + (estimate_scale ? 0.0 : g.cam_plane.d);
      J[0] = n[0], J[1] = n[1], J[2] = n[2], J[3] = g.cam_plane.d;
      for (int i = 0; i < np; ++i) {
        b.at<double>(i) += g.weight * J[i] * r0;
        for (int j = 0; j < np; ++j) A.at<double>(i, j) += g.weight * J[i] * J[j];
      }
    }
  }
  cv::Mat x;
  if (!cv::solve(A, -b, x, cv::DECOMP_CHOLESKY)) return res;
  res.pose.t = cv::Vec3d(x.at<double>(0), x.at<double>(1), x.at<double>(2));
  const double scale = estimate_scale ? x.at<double>(3) : 1.0;
  // Covariance and RMS at the result (no iterations).
  RefineResult at = refine_point_to_plane(groups, res.pose, 0, estimate_scale, scale);
  at.ok = at.ok && std::isfinite(scale) && scale > 0;
  return at;
}

OutlineResult board_outline(const cv::Matx33d& Rb, const cv::Vec3d& tb, const cv::Vec2d& lo, const cv::Vec2d& hi,
                            const Plane& cam_plane, double scale, const std::vector<cv::Vec3d>& lidar, const Pose& pose,
                            std::size_t min_points) {
  constexpr double kGate = 0.25, kMargin = 0.5, kEdge = 0.05;
  OutlineResult res;
  std::vector<cv::Vec3d> sel;
  for (const auto& l : lidar) {
    const cv::Vec3d p = pose.R * l + pose.t;
    if (std::abs(cam_plane.n.dot(p) + scale * cam_plane.d) > kGate) continue;
    const cv::Vec3d q = Rb.t() * (p - tb);
    if (q[0] < lo[0] - kMargin || q[0] > hi[0] + kMargin || q[1] < lo[1] - kMargin || q[1] > hi[1] + kMargin) continue;
    sel.push_back(l);
  }
  if (sel.size() < min_points) return res;
  double rms = 0;
  const Plane lp = fit_plane_trimmed(sel, min_points, &rms);
  std::vector<double> xs, ys;
  for (const auto& l : sel) {
    if (std::abs(lp.n.dot(l) + lp.d) > std::max(0.03, 2.5 * rms)) continue;
    const cv::Vec3d q = Rb.t() * (pose.R * l + pose.t - tb);
    xs.push_back(q[0]);
    ys.push_back(q[1]);
  }
  if (xs.size() < min_points) return res;
  const auto pct = [](std::vector<double>& v, double f) {
    const auto k = static_cast<std::ptrdiff_t>(std::lround(f * static_cast<double>(v.size() - 1)));
    std::nth_element(v.begin(), v.begin() + k, v.end());
    return v[static_cast<std::size_t>(k)];
  };
  const double x0 = pct(xs, 0.005), x1 = pct(xs, 0.995), y0 = pct(ys, 0.005), y1 = pct(ys, 0.995);
  if (x0 < lo[0] - kMargin + kEdge || x1 > hi[0] + kMargin - kEdge || y0 < lo[1] - kMargin + kEdge ||
      y1 > hi[1] + kMargin - kEdge) {
    return res;  // not separated from its surroundings
  }
  res.offset = Rb * cv::Vec3d(0.5 * (x0 + x1 - lo[0] - hi[0]), 0.5 * (y0 + y1 - lo[1] - hi[1]), 0.0);
  res.points = xs.size();
  res.ok = true;
  return res;
}

double normal_diversity(const std::vector<cv::Vec3d>& normals) {
  if (normals.empty()) return 0.0;
  cv::Matx33d m = cv::Matx33d::zeros();
  for (const auto& n : normals) m += n * n.t();
  m *= 1.0 / static_cast<double>(normals.size());
  cv::Vec3d values;
  cv::Matx33d vectors;
  eigen_sym(m, &values, &vectors);
  return std::sqrt(std::max(values[0], 0.0));
}

GainResult translation_gain(const std::vector<PlaneGroup>& groups, const cv::Matx33d& R) {
  GainResult out;
  const std::size_t boards = groups.size();
  if (boards < 2) return out;
  // Normal matrix with every board averaged over its own points (equal boards), and each board's mean
  // Jacobian row, which is how a shift of that board's plane distance enters the normal equations.
  cv::Matx<double, 7, 7> H = cv::Matx<double, 7, 7>::zeros();
  std::vector<cv::Matx<double, 7, 1>> rows(boards);
  for (std::size_t k = 0; k < boards; ++k) {
    const auto& g = groups[k];
    const std::size_t n_points = g.lidar_points.size();
    if (n_points == 0) return out;
    const cv::Vec3d n = g.cam_plane.n;
    const double d = g.cam_plane.d;
    cv::Matx<double, 7, 7> hk = cv::Matx<double, 7, 7>::zeros();
    cv::Vec3d cross_sum(0, 0, 0);
    for (const auto& p : g.lidar_points) {
      const cv::Vec3d c = (R * p).cross(n);
      const cv::Matx<double, 7, 1> j(c[0], c[1], c[2], n[0], n[1], n[2], d);
      hk += j * j.t();
      cross_sum += c;
    }
    H += hk * (1.0 / static_cast<double>(n_points));
    cross_sum *= 1.0 / static_cast<double>(n_points);
    rows[k] = cv::Matx<double, 7, 1>(cross_sum[0], cross_sum[1], cross_sum[2], n[0], n[1], n[2], d);
  }
  // Pseudo-inverse of H, directions below rcond of the largest singular value dropped (as numpy's pinv).
  constexpr double kRcond = 1e-14;
  cv::Mat w, u, vt;
  cv::SVD::compute(cv::Mat(H), w, u, vt, cv::SVD::FULL_UV);
  const double w_max = w.at<double>(0);
  if (!(w_max > 0) || !std::isfinite(w_max)) return out;
  cv::Mat inv_w = cv::Mat::zeros(7, 7, CV_64F);
  double w_min = w_max;
  for (int i = 0; i < 7; ++i) {
    const double wi = w.at<double>(i);
    if (wi > kRcond * w_max) {
      inv_w.at<double>(i, i) = 1.0 / wi;
      w_min = std::min(w_min, wi);
    }
  }
  const cv::Mat pinv = vt.t() * inv_w * u.t();
  double sum_sq = 0, sum_sq_y = 0;
  for (const auto& row : rows) {
    const cv::Mat gk = pinv * cv::Mat(row);
    const double tx = gk.at<double>(3), ty = gk.at<double>(4), tz = gk.at<double>(5);
    sum_sq += tx * tx + ty * ty + tz * tz;
    sum_sq_y += ty * ty;
  }
  out.translation = std::sqrt(sum_sq);
  out.dt_y = std::sqrt(sum_sq_y);
  out.condition = w_max / w_min;
  out.ok = std::isfinite(out.translation) && std::isfinite(out.dt_y);
  return out;
}

double rotation_angle_deg(const cv::Matx33d& a, const cv::Matx33d& b) {
  const cv::Matx33d d = a.t() * b;
  const double c = std::clamp((cv::trace(d) - 1.0) / 2.0, -1.0, 1.0);
  return std::acos(c) * 180.0 / kPi;
}

}  // namespace mscal::algorithms::lidar_camera
