#include "lidar_odometry.hpp"

#include <algorithm>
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
  const int passes = p.deskew ? std::max(1, p.passes) : 1;
  const std::size_t total = t.size() * static_cast<std::size_t>(passes);
  std::size_t done = 0;
  const auto scan_done = [&] {
    ++done;
    if (progress) progress(done, total);
  };
  auto poses = forward_pass(t, load, p, cancelled, scan_done);
  if (poses.empty()) return poses;
  for (int pass = 1; pass < passes; ++pass) {
    poses = refine_pass(t, load, p, poses, cancelled, scan_done);
    if (poses.empty()) return poses;
  }
  return poses;
}

}  // namespace mscal::algorithms::lidar_imu
