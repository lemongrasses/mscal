#include "lidar_odometry.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <unordered_map>

#include <opencv2/calib3d.hpp>

namespace mscal::algorithms::lidar_imu {
namespace {

using Key = std::int64_t;

Key key_of(const cv::Vec3d& p, double cell) {
  const auto u = [&](double v) { return static_cast<Key>(std::floor(v / cell) + (1 << 20)) & 0x1FFFFF; };
  return (u(p[0]) << 42) | (u(p[1]) << 21) | u(p[2]);
}

Key shifted(Key k, int dx, int dy, int dz) {
  const Key x = ((k >> 42) & 0x1FFFFF) + dx, y = ((k >> 21) & 0x1FFFFF) + dy, z = (k & 0x1FFFFF) + dz;
  return (x << 42) | (y << 21) | z;
}

struct CellPlane {
  cv::Vec3d c, n;
};

// Plane cells of a point set: mean and smallest-eigenvalue normal of every cell that is planar.
std::unordered_map<Key, CellPlane> plane_cells(const std::vector<cv::Vec3d>& pts, const OdometryParams& p) {
  struct Acc {
    int n = 0;
    cv::Vec3d s{0, 0, 0};
    cv::Matx33d ss = cv::Matx33d::zeros();
  };
  std::unordered_map<Key, Acc> acc;
  acc.reserve(pts.size() / 8 + 1);
  for (const auto& q : pts) {
    auto& a = acc[key_of(q, p.cell_m)];
    ++a.n;
    a.s += q;
    a.ss += q * q.t();
  }
  std::unordered_map<Key, CellPlane> out;
  out.reserve(acc.size());
  for (const auto& [k, a] : acc) {
    if (a.n < p.min_cell_points) continue;
    const cv::Vec3d m = a.s * (1.0 / a.n);
    const cv::Matx33d cov = a.ss * (1.0 / a.n) - m * m.t();
    cv::Mat w, v;
    cv::eigen(cv::Mat(cov), w, v);  // descending
    const double l0 = w.at<double>(2), l1 = w.at<double>(1), l2 = w.at<double>(0);
    if (!(l2 > 0) || l0 / l2 > p.max_planarity || l1 / l2 < p.min_spread) continue;
    out[k] = {m, cv::Vec3d(v.at<double>(2, 0), v.at<double>(2, 1), v.at<double>(2, 2))};
  }
  return out;
}

std::vector<cv::Vec3d> voxel_centroids(const std::vector<cv::Vec3d>& pts, double voxel) {
  std::unordered_map<Key, std::pair<cv::Vec3d, int>> acc;
  acc.reserve(pts.size() / 4 + 1);
  for (const auto& q : pts) {
    auto& a = acc[key_of(q, voxel)];
    a.first += q;
    ++a.second;
  }
  std::vector<cv::Vec3d> out;
  out.reserve(acc.size());
  for (const auto& [k, a] : acc) out.push_back(a.first * (1.0 / a.second));
  return out;
}

struct Motion {  // p_prev = R p_cur + t (pose of the current scan in the previous scan's frame)
  cv::Matx33d R = cv::Matx33d::eye();
  cv::Vec3d t{0, 0, 0};
};

// Points at their firing time moved into the frame at the scan timestamp: `at(tau)` is the pose of
// the LiDAR at tau after the timestamp in the frame at the timestamp. Times are binned at 0.1 ms.
std::vector<cv::Vec3d> deskew_with(const Scan& s, const std::function<Motion(double)>& at) {
  constexpr double kBin = 1e-4;
  std::unordered_map<long, Motion> cache;
  std::vector<cv::Vec3d> out(s.points.size());
  for (std::size_t i = 0; i < s.points.size(); ++i) {
    const long b = std::lround(s.time_s[i] / kBin);
    auto it = cache.find(b);
    if (it == cache.end()) it = cache.emplace(b, at(static_cast<double>(b) * kBin)).first;
    out[i] = it->second.R * s.points[i] + it->second.t;
  }
  return out;
}

// Constant velocity: the scan moves with `rel` per `dt` seconds.
std::vector<cv::Vec3d> deskew(const Scan& s, const Motion& rel, double dt, bool enabled) {
  if (!enabled || s.time_s.empty() || dt <= 0) return s.points;
  const cv::Vec3d w = log_so3(rel.R) * (1.0 / dt), v = rel.t * (1.0 / dt);
  return deskew_with(s, [&](double tau) { return Motion{exp_so3(w * tau), v * tau}; });
}

// Pose at time x on a trajectory (geodesic between neighbouring poses; extrapolated at the ends).
Motion interpolate(const std::vector<ScanPose>& traj, double x) {
  std::size_t j = 0;
  while (j + 2 < traj.size() && traj[j + 1].t <= x) ++j;
  const auto& a = traj[j];
  const auto& b = traj[std::min(j + 1, traj.size() - 1)];
  const double span = b.t - a.t;
  const double alpha = span > 0 ? (x - a.t) / span : 0.0;
  return {a.R_wl * exp_so3(log_so3(a.R_wl.t() * b.R_wl) * alpha), a.p_wl + (b.p_wl - a.p_wl) * alpha};
}

// The nearest rotation to a matrix that is one but for rounding (one Newton step of the polar decomposition).
cv::Matx33d as_rotation(const cv::Matx33d& R) { return R * (1.5 * cv::Matx33d::eye() - 0.5 * (R.t() * R)); }

Scan range_filtered(Scan s, const OdometryParams& p) {
  Scan f;
  for (std::size_t i = 0; i < s.points.size(); ++i) {
    const double r = cv::norm(s.points[i]);
    if (!std::isfinite(r) || r < p.min_range_m || r > p.max_range_m) continue;
    f.points.push_back(s.points[i]);
    if (!s.time_s.empty()) f.time_s.push_back(s.time_s[i]);
  }
  return f;
}

struct Registration {
  Motion m;
  double rms = 0, matched = 0;
};

Registration register_scan(const std::vector<cv::Vec3d>& source, const std::unordered_map<Key, CellPlane>& cells,
                           Motion init, const OdometryParams& p) {
  Registration r;
  r.m = init;
  const auto lookup = [&](const cv::Vec3d& q, double gate, double* res, cv::Vec3d* n) {
    const Key k = key_of(q, p.cell_m);
    double best = gate;
    bool found = false;
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {
          const auto it = cells.find(shifted(k, dx, dy, dz));
          if (it == cells.end()) continue;
          const cv::Vec3d d = q - it->second.c;
          if (cv::norm(d) > 1.5 * p.cell_m) continue;
          const double e = it->second.n.dot(d);
          if (std::abs(e) < std::abs(best)) best = e, *n = it->second.n, found = true;
        }
      }
    }
    *res = best;
    return found;
  };
  for (int it = 0; it < p.max_iterations; ++it) {
    const double gate = std::max(0.15, 0.6 * std::pow(0.85, it));
    cv::Matx66d A = cv::Matx66d::zeros();
    cv::Vec6d b(0, 0, 0, 0, 0, 0);
    for (const auto& s : source) {
      const cv::Vec3d q = r.m.R * s + r.m.t;
      double e = 0;
      cv::Vec3d n;
      if (!lookup(q, gate, &e, &n)) continue;
      const double w = std::abs(e) <= p.huber_m ? 1.0 : p.huber_m / std::abs(e);
      const cv::Vec3d jw = q.cross(n);
      const cv::Vec6d J(jw[0], jw[1], jw[2], n[0], n[1], n[2]);
      A += w * J * J.t();
      b += w * e * J;
    }
    cv::Vec6d dx;
    if (!cv::solve(A, -b, dx, cv::DECOMP_CHOLESKY)) break;
    const cv::Matx33d dR = exp_so3(cv::Vec3d(dx[0], dx[1], dx[2]));
    r.m.R = dR * r.m.R;
    r.m.t = dR * r.m.t + cv::Vec3d(dx[3], dx[4], dx[5]);
    if (cv::norm(dx) < 1e-6 && gate <= 0.15) break;
  }
  double ss = 0;
  std::size_t n_in = 0;
  for (const auto& s : source) {
    double e = 0;
    cv::Vec3d n;
    if (!lookup(r.m.R * s + r.m.t, 0.15, &e, &n)) continue;
    ss += e * e;
    ++n_in;
  }
  r.matched = source.empty() ? 0.0 : static_cast<double>(n_in) / static_cast<double>(source.size());
  r.rms = n_in ? std::sqrt(ss / static_cast<double>(n_in)) : 1e9;
  return r;
}

}  // namespace

cv::Matx33d exp_so3(const cv::Vec3d& w) {
  cv::Matx33d R;
  cv::Rodrigues(w, R);
  return R;
}

cv::Vec3d log_so3(const cv::Matx33d& R) {
  cv::Vec3d w;
  cv::Rodrigues(R, w);
  return w;
}

namespace {

// Forward pass: each scan de-skewed with the motion of its own pair (constant velocity).
std::vector<ScanPose> forward_pass(const std::vector<double>& t, const std::function<Scan(std::size_t)>& load,
                                   const OdometryParams& p, const std::function<bool()>& cancelled,
                                   const std::function<void()>& scan_done) {
  std::vector<ScanPose> poses(t.size());
  std::unordered_map<Key, CellPlane> target;
  Motion rel;        // motion of the previous pair (constant-velocity prediction and de-skew)
  double rel_dt = 0;
  Scan first;        // scan 0, de-skewed once the first pair's motion is known
  for (std::size_t k = 0; k < t.size(); ++k) {
    if (cancelled && cancelled()) return {};
    poses[k].t = t[k];
    const Scan s = range_filtered(load(k), p);
    if (k == 0) {
      target = plane_cells(s.points, p);
      first = s;
      if (scan_done) scan_done();
      continue;
    }
    const double dt = t[k] - t[k - 1];
    // Prediction: the previous pair's motion scaled to this interval.
    Motion pred;
    if (rel_dt > 0 && dt > 0) {
      pred.R = exp_so3(log_so3(rel.R) * (dt / rel_dt));
      pred.t = rel.t * (dt / rel_dt);
    }
    Registration reg{pred, 0, 0};
    std::vector<cv::Vec3d> desk = deskew(s, pred, dt, p.deskew);
    const bool timed = p.deskew && !s.time_s.empty();
    // Scan 0 has no motion to de-skew it with: the first pair is re-registered against scan 0
    // de-skewed with the first pair's own motion (extra passes).
    for (int pass = 0; pass < (timed ? 4 : 1); ++pass) {
      if (pass > 0) {
        desk = deskew(s, reg.m, dt, true);  // de-skew with this pair's own motion
        if (k == 1) target = plane_cells(deskew(first, reg.m, dt, true), p);
      }
      reg = register_scan(voxel_centroids(desk, p.source_voxel_m), target, pass == 0 ? pred : reg.m, p);
    }
    if (k == 1) first = Scan{};
    const bool ok = reg.rms <= p.max_rms_m && reg.matched >= p.min_match;
    const Motion m = ok ? reg.m : pred;
    poses[k].pair_ok = ok;
    poses[k].rms_m = reg.rms;
    poses[k].matched = reg.matched;
    poses[k].R_wl = poses[k - 1].R_wl * m.R;
    poses[k].p_wl = poses[k - 1].R_wl * m.t + poses[k - 1].p_wl;
    rel = m;
    rel_dt = dt;
    target = plane_cells(ok ? desk : deskew(s, m, dt, p.deskew), p);
    if (scan_done) scan_done();
  }
  return poses;
}

// Refinement pass: every scan de-skewed along the previous pass's trajectory over its own sweep
// (no lag), then registered to a local map: the last `map_scans` scans, de-skewed the same way and
// placed in the world frame (0.1 m voxel centroids). Registering to the previous scan alone pulls
// the estimate towards no motion, because both scans share the sensor's ring pattern (about 3 %
// short on the Hilti Ouster data against Vicon); the map's sampling does not move with the sensor.
std::vector<ScanPose> refine_pass(const std::vector<double>& t, const std::function<Scan(std::size_t)>& load,
                                  const OdometryParams& p, const std::vector<ScanPose>& prev,
                                  const std::function<bool()>& cancelled, const std::function<void()>& scan_done = {}) {
  std::vector<ScanPose> poses(t.size());
  std::deque<std::vector<cv::Vec3d>> window;  // world-frame map points of the last scans
  for (std::size_t k = 0; k < t.size(); ++k) {
    if (cancelled && cancelled()) return {};
    poses[k].t = t[k];
    const Scan s = range_filtered(load(k), p);
    const Motion at_k = interpolate(prev, t[k]);
    const auto desk = s.time_s.empty() ? s.points : deskew_with(s, [&](double tau) {
      const Motion m = interpolate(prev, t[k] + tau);
      return Motion{at_k.R.t() * m.R, at_k.R.t() * (m.t - at_k.t)};
    });
    if (k > 0) {
      // World pose predicted from this pass's previous pose and the previous pass's relative motion.
      const cv::Matx33d rel_R = prev[k - 1].R_wl.t() * prev[k].R_wl;
      const cv::Vec3d rel_t = prev[k - 1].R_wl.t() * (prev[k].p_wl - prev[k - 1].p_wl);
      // Made a rotation again: as a product of three poses it takes over what each of them lacks, and without this the
      // lack grows by about twice the number of scans in every pass, until the path is wrong (KI-55).
      const Motion init{as_rotation(poses[k - 1].R_wl * rel_R), poses[k - 1].R_wl * rel_t + poses[k - 1].p_wl};
      std::vector<cv::Vec3d> map;
      for (const auto& w : window) map.insert(map.end(), w.begin(), w.end());
      const auto reg = register_scan(voxel_centroids(desk, p.source_voxel_m), plane_cells(map, p), init, p);
      const bool ok = reg.rms <= p.max_rms_m && reg.matched >= p.min_match;
      const Motion m = ok ? reg.m : init;
      poses[k].pair_ok = ok;
      poses[k].rms_m = reg.rms;
      poses[k].matched = reg.matched;
      poses[k].R_wl = m.R;
      poses[k].p_wl = m.t;
    }
    auto pts = voxel_centroids(desk, p.map_voxel_m);
    for (auto& q : pts) q = poses[k].R_wl * q + poses[k].p_wl;
    window.push_back(std::move(pts));
    while (window.size() > static_cast<std::size_t>(std::max(1, p.map_scans))) window.pop_front();
    if (scan_done) scan_done();
  }
  return poses;
}

// ---- Surroundings

// Pose at time x on a smooth curve: cubic through the two poses before and the two after x, in the tangent space of the pose before x
// (fewer at the ends and beside a missing scan). A straight line leaves out how the motion bends within a sweep of T seconds; a swing of
// f Hz then comes out about (2 pi f T)^2 / 12 too large, 2 % at 0.8 Hz and 10 scans a second.
// A pose that failed is no part of the curve: beside one, it goes through the good poses near x, up to two on each side. Only where fewer than two
// are near do the failed ones count, because there is nothing better; the scans there have failed themselves or stand alone.
Motion on_curve(const std::vector<ScanPose>& path, double x) {
  const auto after = std::upper_bound(path.begin(), path.end(), x, [](double v, const ScanPose& p) { return v < p.t; });
  const std::size_t last = path.size() - 1;
  const std::size_t j = std::min(after == path.begin() ? 0 : static_cast<std::size_t>(after - path.begin()) - 1, last > 0 ? last - 1 : 0);
  const std::size_t b = std::min(j + 1, last);
  const auto& a = path[j];
  const double span = path[b].t - a.t;
  if (!(span > 0)) return {a.R_wl, a.p_wl};
  const auto near = [&](std::size_t i, std::size_t k) { return path[k].t > path[i].t && path[k].t - path[i].t < 1.5 * span; };
  const std::size_t lo = j > 0 && near(j - 1, j) ? j - 1 : j, hi = b < last && near(b, b + 1) ? b + 1 : b;
  std::array<std::size_t, 4> through{};
  std::size_t n = 0;
  bool all_good = true;
  for (std::size_t i = lo; i <= hi; ++i) through[n++] = i, all_good = all_good && path[i].pair_ok;
  if (!all_good) {
    std::array<std::size_t, 4> good{};
    std::size_t m = 0;
    const auto usable = [&](std::size_t i) {
      if (!path[i].pair_ok || std::abs(path[i].t - x) >= 3 * span) return false;
      return std::none_of(good.begin(), good.begin() + static_cast<std::ptrdiff_t>(m), [&](std::size_t g) { return path[g].t == path[i].t; });  // two scans, one stamp
    };
    for (std::size_t i = j + 1, found = 0; i-- > 0 && found < 2 && x - path[i].t < 3 * span;) {
      if (usable(i)) good[m++] = i, ++found;
    }
    for (std::size_t i = j + 1, found = 0; i <= last && found < 2 && path[i].t - x < 3 * span; ++i) {
      if (usable(i)) good[m++] = i, ++found;
    }
    if (m >= 2) through = good, n = m;
  }
  cv::Vec3d w(0, 0, 0), p(0, 0, 0);
  for (std::size_t u = 0; u < n; ++u) {
    const std::size_t i = through[u];
    double l = 1;  // Lagrange's weight of pose i at x
    for (std::size_t v = 0; v < n; ++v) {
      if (const std::size_t k = through[v]; k != i) l *= (x - path[k].t) / (path[i].t - path[k].t);
    }
    w += l * log_so3(a.R_wl.t() * path[i].R_wl);
    p += l * (path[i].p_wl - a.p_wl);
  }
  return {a.R_wl * exp_so3(w), a.p_wl + p};
}

// Plane cells of several sizes, each half the one before; scans can be put in and taken out again. A point belongs to the largest cell
// around it that is flat. `take_out` forgets a cell that nothing is left in; `hide` keeps it, for a scan that is put back at once.
class PlaneMap {
 public:
  explicit PlaneMap(const OdometryParams& p) : p_(p) {
    for (int i = 0; i < p.flat_levels; ++i) sizes_.push_back(p.flat_cell_m / (1 << i));
    cells_.resize(sizes_.size());
  }

  void put(const std::vector<cv::Vec3f>& scan, const ScanPose& at) { change(scan, at, 1); }
  void clear() {
    for (auto& level : cells_) level.clear();
  }
  void hide(const std::vector<cv::Vec3f>& scan, const ScanPose& at) { change(scan, at, -1); }
  void take_out(const std::vector<cv::Vec3f>& scan, const ScanPose& at) {
    change(scan, at, -1);
    for (const auto& point : scan) {
      const cv::Vec3d q = at.R_wl * cv::Vec3d(point) + at.p_wl;
      for (std::size_t l = 0; l < sizes_.size(); ++l) {
        const auto it = cells_[l].find(key_of(q, sizes_[l]));
        if (it != cells_[l].end() && it->second.n == 0) cells_[l].erase(it);
      }
    }
  }

  // Distance (signed) of q from its plane; false where nothing flat is known.
  bool plane(const cv::Vec3d& q, double* distance, cv::Vec3d* normal) {
    for (std::size_t l = 0; l < sizes_.size(); ++l) {
      const auto it = cells_[l].find(key_of(q, sizes_[l]));
      if (it == cells_[l].end() || it->second.n < p_.flat_points) return false;  // a smaller cell holds even fewer
      Cell& c = it->second;
      if (!c.known) look_at(c);
      if (!c.flat) continue;
      *distance = c.normal.dot(q - c.centre);
      *normal = c.normal;
      return true;
    }
    return false;
  }

 private:
  struct Cell {
    int n = 0;
    cv::Vec3d origin, s, centre, normal;  // sums count from the first point, so that they stay small far from the start
    cv::Matx33d ss;
    bool known = false, flat = false;
  };

  void change(const std::vector<cv::Vec3f>& scan, const ScanPose& at, int sign) {
    for (const auto& point : scan) {
      const cv::Vec3d q = at.R_wl * cv::Vec3d(point) + at.p_wl;
      for (std::size_t l = 0; l < sizes_.size(); ++l) {
        Cell& c = cells_[l][key_of(q, sizes_[l])];
        if (c.n == 0) c.origin = q, c.s = {0, 0, 0}, c.ss = cv::Matx33d::zeros();
        const cv::Vec3d d = q - c.origin;
        c.n += sign;
        c.s += sign * d;
        c.ss += static_cast<double>(sign) * (d * d.t());
        c.known = false;
      }
    }
  }

  void look_at(Cell& c) const {
    const cv::Vec3d m = c.s * (1.0 / c.n);
    const cv::Matx33d cov = c.ss * (1.0 / c.n) - m * m.t();
    cv::Mat w, v;
    cv::eigen(cv::Mat(cov), w, v);  // descending
    const double l0 = w.at<double>(2), l1 = w.at<double>(1), l2 = w.at<double>(0);
    c.known = true;
    c.flat = l0 < p_.flat_m * p_.flat_m && l1 > p_.min_spread * l2 && l1 > 4 * l0;  // thin, and spread in two directions
    c.centre = c.origin + m;
    c.normal = {v.at<double>(2, 0), v.at<double>(2, 1), v.at<double>(2, 2)};
  }

  const OdometryParams& p_;
  std::vector<double> sizes_;
  std::vector<std::unordered_map<Key, Cell>> cells_;
};

// One pass over all scans, each de-skewed along the path of the pass before and matched with a map.
// `growing`: the map holds the scans before this one, where this pass has put them. It never holds a wall twice, whatever the drift of the
// pass before, so it comes first. Otherwise: the scans before and after, where the pass before has put them; no scan leans on the ones just
// before it alone, so errors do not add up along the path. The scan itself is not among them: it would find its own points wherever it was put.
// A scan that one of these passes could not place counts as failed for good and is no part of any map from the next pass on (the growing
// one never takes it in); its pose stays where that pass left it. (As long as no scan has been
// placed at all, the map starts again with the newest one: the first scan itself may be the bad one.) Scans that are displaced together, by the same amount, vouch for
// each other in the passes over the whole map; only the growing one can tell, because its map holds nothing of what comes later.
std::vector<ScanPose> map_pass(const std::vector<double>& t, const std::function<Scan(std::size_t)>& load, const OdometryParams& p,
                               const std::vector<ScanPose>& prev, bool growing, const std::function<bool()>& cancelled,
                               const std::function<void()>& scan_done) {
  std::vector<double> way(t.size(), 0);  // length of the path up to each scan
  for (std::size_t k = 1; k < t.size(); ++k) way[k] = way[k - 1] + cv::norm(prev[k].p_wl - prev[k - 1].p_wl);
  std::vector<ScanPose> poses(prev);
  PlaneMap map(p);
  std::deque<std::vector<cv::Vec3f>> held;  // scans first .. next - 1, thinned, each in its own frame
  std::vector<char> in_map(t.size(), 0);
  bool any_placed = false;
  std::size_t first = 0, next = 0;
  for (std::size_t k = 0; k < t.size(); ++k) {
    if (cancelled && cancelled()) return {};
    for (; next < t.size() && (next <= k || (!growing && next - k <= p.map_reach_scans && way[next] - way[k] <= p.map_reach_m)); ++next) {
      const Scan s = range_filtered(load(next), p);
      const Motion at = on_curve(prev, t[next]);
      const auto straight = s.time_s.empty() ? s.points : deskew_with(s, [&](double tau) {
        const Motion m = on_curve(prev, t[next] + tau);
        return Motion{at.R.t() * m.R, at.R.t() * (m.t - at.t)};
      });
      const auto thin = voxel_centroids(straight, p.flat_voxel_m);
      held.emplace_back(thin.begin(), thin.end());
      if (!growing && prev[next].pair_ok) map.put(held.back(), prev[next]), in_map[next] = 1;
    }
    for (; way[k] - way[first] > p.map_reach_m || k - first > p.map_reach_scans; ++first) {
      if (in_map[first]) map.take_out(held.front(), growing ? poses[first] : prev[first]);
      held.pop_front();
    }
    const auto& scan = held[k - first];
    if (growing && k == 0) {
      map.put(scan, poses[0]), in_map[0] = 1;
      if (scan_done) scan_done();
      continue;
    }
    if (in_map[k]) map.hide(scan, prev[k]);
    cv::Matx33d R = prev[k].R_wl;
    cv::Vec3d c = prev[k].p_wl;
    if (growing) {  // from this pass's pose before it, with the motion of the pass before
      const cv::Matx33d turn = poses[k - 1].R_wl * prev[k - 1].R_wl.t();
      R = turn * R;
      c = turn * (c - prev[k - 1].p_wl) + poses[k - 1].p_wl;
    }
    double e = 0;
    cv::Vec3d n;
    for (int it = 0; it < 15; ++it) {
      cv::Matx66d A = cv::Matx66d::zeros();
      cv::Vec6d b(0, 0, 0, 0, 0, 0);
      for (const auto& s : scan) {
        const cv::Vec3d a = R * cv::Vec3d(s);  // turns about the LiDAR, not about the start of the path
        if (!map.plane(a + c, &e, &n) || std::abs(e) > p.flat_gate_m) continue;
        const double w = std::abs(e) <= p.huber_m ? 1.0 : p.huber_m / std::abs(e);
        const cv::Vec3d j = a.cross(n);
        const cv::Vec6d J(j[0], j[1], j[2], n[0], n[1], n[2]);
        A += w * J * J.t();
        b += w * e * J;
      }
      cv::Vec6d dx;
      if (!cv::solve(A, -b, dx, cv::DECOMP_CHOLESKY)) break;
      R = exp_so3(cv::Vec3d(dx[0], dx[1], dx[2])) * R;
      c += cv::Vec3d(dx[3], dx[4], dx[5]);
      if (cv::norm(dx) < 1e-6) break;
    }
    double ss = 0;
    std::size_t in = 0;
    for (const auto& s : scan) {
      if (map.plane(R * cv::Vec3d(s) + c, &e, &n) && std::abs(e) <= p.flat_gate_m) ss += e * e, ++in;
    }
    auto& out = poses[k];
    out.rms_m = in > 0 ? std::sqrt(ss / static_cast<double>(in)) : 1e9;
    out.matched = scan.empty() ? 0.0 : static_cast<double>(in) / static_cast<double>(scan.size());
    const bool placed = out.rms_m <= p.max_rms_m && out.matched >= p.min_match;
    out.pair_ok = placed && (growing || prev[k].pair_ok);
    if (!placed && growing) {  // carried on with the motion of the pass before
      const cv::Matx33d turn = poses[k - 1].R_wl * prev[k - 1].R_wl.t();
      R = turn * prev[k].R_wl;
      c = turn * (prev[k].p_wl - prev[k - 1].p_wl) + poses[k - 1].p_wl;
    }
    if (out.pair_ok || growing) {
      out.R_wl = as_rotation(R);  // KI-55
      out.p_wl = c;
    }
    if (growing) {
      if (!placed && !any_placed) map.clear(), std::fill(in_map.begin(), in_map.end(), 0);
      if (placed || !any_placed) map.put(scan, out), in_map[k] = 1;
      any_placed = any_placed || placed;
    } else if (in_map[k]) {
      map.put(scan, prev[k]);
    }
    if (scan_done) scan_done();
  }
  return poses;
}

constexpr int kSurroundingsPasses = 4;  // the first one, the growing map, twice the whole one

// The middle of a sweep, counted from the scan's timestamp: the median of up to nine scans spread over the recording. A recording can begin or end
// within a sweep, so no single scan can say it (KI-67).
double middle_of_the_sweep(std::size_t scans, const std::function<Scan(std::size_t)>& load) {
  constexpr std::size_t kAsked = 9;
  const std::size_t n = std::min(scans, kAsked);
  std::vector<double> middles;
  for (std::size_t i = 0; i < n; ++i) {
    const auto times = load(n == 1 ? 0 : i * (scans - 1) / (n - 1)).time_s;
    if (times.empty()) continue;
    const auto [lo, hi] = std::minmax_element(times.begin(), times.end());
    middles.push_back(0.5 * (static_cast<double>(*lo) + static_cast<double>(*hi)));
  }
  if (middles.empty()) return 0;
  const auto mid = middles.begin() + static_cast<std::ptrdiff_t>(middles.size() / 2);
  std::nth_element(middles.begin(), mid, middles.end());
  return *mid;
}

std::vector<ScanPose> surroundings_odometry(const std::vector<double>& t, const std::function<Scan(std::size_t)>& load,
                                            const OdometryParams& p, const std::function<bool()>& cancelled,
                                            const std::function<void()>& scan_done) {
  const double middle = p.deskew ? middle_of_the_sweep(t.size(), load) : 0;
  std::vector<double> at = t;
  for (double& x : at) x += middle;
  const auto centred = [&](std::size_t k) {
    Scan s = load(k);
    if (!p.deskew) s.time_s.clear();
    for (float& x : s.time_s) x -= static_cast<float>(middle);
    return s;
  };
  auto poses = forward_pass(at, centred, p, cancelled, scan_done);
  for (const bool growing : {true, false, false}) {
    if (poses.empty()) return poses;
    poses = map_pass(at, centred, p, poses, growing, cancelled, scan_done);
  }
  if (poses.empty()) return poses;
  const cv::Matx33d R0 = poses[0].R_wl.t();  // the world is the first scan's frame
  const cv::Vec3d p0 = poses[0].p_wl;
  for (auto& q : poses) q.R_wl = R0 * q.R_wl, q.p_wl = R0 * (q.p_wl - p0);
  return poses;
}

}  // namespace

std::vector<ScanPose> refine_odometry(const std::vector<double>& t, const std::function<Scan(std::size_t)>& load,
                                      const OdometryParams& p, std::vector<ScanPose> poses, int passes,
                                      const std::function<bool()>& cancelled) {
  for (int pass = 0; pass < passes && !poses.empty(); ++pass) poses = refine_pass(t, load, p, poses, cancelled);
  return poses;
}

std::vector<ScanPose> run_odometry(const std::vector<double>& t, const std::function<Scan(std::size_t)>& load,
                                   const OdometryParams& p, const std::function<bool()>& cancelled,
                                   const std::function<void(std::size_t, std::size_t)>& progress) {
  const bool surroundings = p.map == OdometryMap::Surroundings;
  const int passes = surroundings ? kSurroundingsPasses : p.deskew ? std::max(1, p.passes) : 1;
  const std::size_t total = t.size() * static_cast<std::size_t>(passes);
  std::size_t done = 0;
  const auto scan_done = [&] {
    ++done;
    if (progress) progress(done, total);
  };
  if (surroundings) return surroundings_odometry(t, load, p, cancelled, scan_done);
  auto poses = forward_pass(t, load, p, cancelled, scan_done);
  if (poses.empty()) return poses;
  for (int pass = 1; pass < passes; ++pass) {
    poses = refine_pass(t, load, p, poses, cancelled, scan_done);
    if (poses.empty()) return poses;
  }
  return poses;
}

}  // namespace mscal::algorithms::lidar_imu
