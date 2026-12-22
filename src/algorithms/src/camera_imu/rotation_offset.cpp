#include "rotation_offset.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

#include <opencv2/calib3d.hpp>

#include "mscal/data/dataset_reader.hpp"  // kImuGapS

namespace mscal::algorithms::camera_imu {

std::vector<CameraRate> camera_rates(const std::vector<double>& t, const std::vector<cv::Matx33d>& R_ct,
                                     double max_gap_s) {
  std::vector<CameraRate> out;
  for (std::size_t k = 0; k + 1 < t.size(); ++k) {
    const double dt = t[k + 1] - t[k];
    if (!(dt > 0) || dt > max_gap_s) continue;
    const cv::Matx33d dR = R_ct[k] * R_ct[k + 1].t();
    cv::Vec3d rv;
    cv::Rodrigues(dR, rv);
    out.push_back({t[k], t[k + 1], rv * (1.0 / dt)});
  }
  return out;
}

GyroSeries::GyroSeries(std::vector<double> t, std::vector<cv::Vec3d> w) : t_(std::move(t)), w_(std::move(w)) {
  cum_.resize(t_.size());
  for (std::size_t i = 1; i < t_.size(); ++i) {
    cum_[i] = cum_[i - 1] + (w_[i] + w_[i - 1]) * (0.5 * (t_[i] - t_[i - 1]));
    if (t_[i] - t_[i - 1] > data::kImuGapS) gaps_.emplace_back(t_[i - 1], t_[i]);
  }
}

bool GyroSeries::covers(double a, double b) const {
  if (!spans(a, b)) return false;
  const auto g = std::upper_bound(gaps_.begin(), gaps_.end(), a, [](double v, const auto& x) { return v < x.second; });
  return g == gaps_.end() || g->first >= b;  // the first gap that ends after a
}

cv::Vec3d GyroSeries::integral(double t) const {
  const auto it = std::upper_bound(t_.begin(), t_.end(), t);
  std::size_t i = it == t_.begin() ? 0 : static_cast<std::size_t>(it - t_.begin()) - 1;
  if (i + 1 >= t_.size()) i = t_.size() - 2;
  const double h = t_[i + 1] - t_[i];
  const double u = t - t_[i];
  const cv::Vec3d slope = (w_[i + 1] - w_[i]) * (1.0 / h);
  return cum_[i] + w_[i] * u + slope * (0.5 * u * u);
}

cv::Vec3d GyroSeries::mean(double a, double b) const { return (integral(b) - integral(a)) * (1.0 / (b - a)); }

namespace {

double correlation(const std::vector<CameraRate>& cam, const GyroSeries& g, double shift, std::size_t* n_out) {
  double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
  std::size_t n = 0;
  for (const auto& c : cam) {
    if (!g.covers(c.t0 + shift, c.t1 + shift)) continue;
    const double x = cv::norm(c.w), y = cv::norm(g.mean(c.t0 + shift, c.t1 + shift));
    sx += x, sy += y, sxx += x * x, syy += y * y, sxy += x * y;
    ++n;
  }
  if (n_out) *n_out = n;
  if (n < 10) return -1;
  const double dn = static_cast<double>(n);
  const double cov = sxy - sx * sy / dn, vx = sxx - sx * sx / dn, vy = syy - sy * sy / dn;
  return (vx > 0 && vy > 0) ? cov / std::sqrt(vx * vy) : -1;
}

}  // namespace

ShiftEstimate estimate_shift(const std::vector<CameraRate>& cam, const GyroSeries& gyro, double max_shift, double step) {
  ShiftEstimate e;
  const int steps = static_cast<int>(std::round(max_shift / step));
  int best = 0;
  double best_c = -2;
  for (int i = -steps; i <= steps; ++i) {
    const double s = i * step;
    const double c = correlation(cam, gyro, s, nullptr);
    e.curve.emplace_back(s, c);
    if (c > best_c) {
      best_c = c;
      best = i;
    }
  }
  if (best_c <= -1) return e;
  e.shift_s = best * step;
  e.peak = best_c;
  // Parabolic refinement around the grid maximum.
  if (best > -steps && best < steps) {
    const double cm = e.curve[static_cast<std::size_t>(best + steps - 1)].second;
    const double cp = e.curve[static_cast<std::size_t>(best + steps + 1)].second;
    const double den = cm - 2 * best_c + cp;
    if (den < 0) e.shift_s += 0.5 * step * (cm - cp) / den;
  }
  e.ok = true;
  return e;
}

double shift_diff_ms(const ShiftEstimate& first, const ShiftEstimate& second) {
  return first.ok && second.ok ? std::abs(first.shift_s - second.shift_s) * 1e3 : 1e9;
}

RotationEstimate estimate_rotation(const std::vector<CameraRate>& cam, const GyroSeries& gyro, double shift) {
  RotationEstimate r;
  std::vector<cv::Vec3d> wc, wg;
  for (const auto& c : cam) {
    if (!gyro.covers(c.t0 + shift, c.t1 + shift)) continue;
    wc.push_back(c.w);
    wg.push_back(gyro.mean(c.t0 + shift, c.t1 + shift));
  }
  r.pairs = wc.size();
  if (r.pairs < 10) return r;
  std::vector<char> inlier(r.pairs, 1);
  cv::Matx33d R = cv::Matx33d::eye();
  cv::Vec3d b(0, 0, 0);
  for (int iter = 0; iter < 8; ++iter) {
    // Kabsch: minimise sum |wc - R (wg - b)|^2 over inliers.
    cv::Matx33d H = cv::Matx33d::zeros();
    std::size_t n = 0;
    for (std::size_t i = 0; i < r.pairs; ++i) {
      if (!inlier[i]) continue;
      const cv::Vec3d a = wg[i] - b;
      H += a * wc[i].t();
      ++n;
    }
    cv::Mat w, u, vt;
    cv::SVD::compute(cv::Mat(H), w, u, vt);
    const cv::Matx33d U(u), V(cv::Mat(vt.t()));
    const double d = cv::determinant(V * U.t()) < 0 ? -1.0 : 1.0;
    R = V * cv::Matx33d(1, 0, 0, 0, 1, 0, 0, 0, d) * U.t();
    // Bias: mean of wg - R^T wc over inliers.
    cv::Vec3d sum(0, 0, 0);
    for (std::size_t i = 0; i < r.pairs; ++i) {
      if (inlier[i]) sum += wg[i] - R.t() * wc[i];
    }
    b = sum * (1.0 / static_cast<double>(n));
    // Re-classify outliers (missed or wrong poses) by residual.
    std::vector<double> res(r.pairs);
    for (std::size_t i = 0; i < r.pairs; ++i) res[i] = cv::norm(wc[i] - R * (wg[i] - b));
    std::vector<double> sorted = res;
    std::nth_element(sorted.begin(), sorted.begin() + static_cast<std::ptrdiff_t>(sorted.size() / 2), sorted.end());
    const double limit = std::max(3.0 * sorted[sorted.size() / 2], 0.02);
    for (std::size_t i = 0; i < r.pairs; ++i) inlier[i] = res[i] < limit;
  }
  double ss = 0;
  cv::Matx33d M = cv::Matx33d::zeros();
  r.inliers = 0;
  for (std::size_t i = 0; i < r.pairs; ++i) {
    if (!inlier[i]) continue;
    const cv::Vec3d e = wc[i] - R * (wg[i] - b);
    ss += e.dot(e);
    const cv::Vec3d a = wg[i] - b;
    M += a * a.t();
    ++r.inliers;
  }
  r.R_cam_imu = R;
  r.gyro_bias = b;
  r.residual_rms = std::sqrt(ss / static_cast<double>(std::max<std::size_t>(1, r.inliers)));
  for (int i = 0; i < 3; ++i) r.rate_rms[i] = std::sqrt(M(i, i) / static_cast<double>(std::max<std::size_t>(1, r.inliers)));
  cv::Mat ev;
  cv::eigen(cv::Mat(M * (1.0 / static_cast<double>(std::max<std::size_t>(1, r.inliers)))), ev);
  for (int i = 0; i < 3; ++i) r.excitation[2 - i] = std::sqrt(std::max(0.0, ev.at<double>(i)));
  r.ok = true;
  return r;
}

RefinedShift refine_shift(const std::vector<CameraRate>& cam, const GyroSeries& gyro, double start_shift,
                          const RotationEstimate& start, double range_s, double step_s) {
  RefinedShift out;
  if (!start.ok) return out;
  double shift = start_shift;
  RotationEstimate rot = start;
  for (int round = 0; round < 2; ++round) {
    // Cap from the residuals at the current shift.
    std::vector<double> res0;
    for (const auto& c : cam) {
      if (gyro.covers(c.t0 + shift, c.t1 + shift)) res0.push_back(cv::norm(c.w - rot.R_cam_imu * (gyro.mean(c.t0 + shift, c.t1 + shift) - rot.gyro_bias)));
    }
    if (res0.size() < 10) return out;
    std::nth_element(res0.begin(), res0.begin() + static_cast<std::ptrdiff_t>(res0.size() / 2), res0.end());
    const double cap = std::max(3.0 * res0[res0.size() / 2], 1e-4);
    const auto cost = [&](double s) {
      double sum = 0;
      std::size_t n = 0;
      for (const auto& c : cam) {
        if (!gyro.covers(c.t0 + s, c.t1 + s)) continue;
        const double e = cv::norm(c.w - rot.R_cam_imu * (gyro.mean(c.t0 + s, c.t1 + s) - rot.gyro_bias));
        sum += std::min(e, cap) * std::min(e, cap);
        ++n;
      }
      return n ? sum / static_cast<double>(n) : 1e300;
    };
    const double range = round == 0 ? range_s : 2 * step_s, step = round == 0 ? step_s : step_s / 10;
    double best = shift, best_cost = cost(shift);
    for (double s = shift - range; s <= shift + range + 1e-12; s += step) {
      const double c = cost(s);
      if (c < best_cost) best_cost = c, best = s;
    }
    shift = best;
    rot = estimate_rotation(cam, gyro, shift);
    if (!rot.ok) return out;
  }
  out.ok = true;
  out.shift_s = shift;
  out.rotation = rot;
  return out;
}

double rotation_angle_deg(const cv::Matx33d& a, const cv::Matx33d& b) {
  cv::Vec3d rv;
  cv::Rodrigues(a.t() * b, rv);
  return cv::norm(rv) * 180.0 / M_PI;
}

cv::Vec4d quaternion_xyzw(const cv::Matx33d& R) {
  const double tr = R(0, 0) + R(1, 1) + R(2, 2);
  double x, y, z, w;
  if (tr > 0) {
    const double s = std::sqrt(tr + 1.0) * 2;
    w = 0.25 * s, x = (R(2, 1) - R(1, 2)) / s, y = (R(0, 2) - R(2, 0)) / s, z = (R(1, 0) - R(0, 1)) / s;
  } else if (R(0, 0) > R(1, 1) && R(0, 0) > R(2, 2)) {
    const double s = std::sqrt(1.0 + R(0, 0) - R(1, 1) - R(2, 2)) * 2;
    w = (R(2, 1) - R(1, 2)) / s, x = 0.25 * s, y = (R(0, 1) + R(1, 0)) / s, z = (R(0, 2) + R(2, 0)) / s;
  } else if (R(1, 1) > R(2, 2)) {
    const double s = std::sqrt(1.0 + R(1, 1) - R(0, 0) - R(2, 2)) * 2;
    w = (R(0, 2) - R(2, 0)) / s, x = (R(0, 1) + R(1, 0)) / s, y = 0.25 * s, z = (R(1, 2) + R(2, 1)) / s;
  } else {
    const double s = std::sqrt(1.0 + R(2, 2) - R(0, 0) - R(1, 1)) * 2;
    w = (R(1, 0) - R(0, 1)) / s, x = (R(0, 2) + R(2, 0)) / s, y = (R(1, 2) + R(2, 1)) / s, z = 0.25 * s;
  }
  return {x, y, z, w};
}

}  // namespace mscal::algorithms::camera_imu
