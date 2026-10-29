#include "allan.hpp"

#include <algorithm>
#include <cmath>

namespace mscal::algorithms::imu_noise {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRad2Deg = 180.0 / kPi;

struct Selection {
  std::vector<double> tau, adev;
};

template <class Pred>
Selection select(const AllanCurve& c, Pred pred) {
  Selection s;
  for (std::size_t i = 0; i < c.tau_s.size(); ++i) {
    // Non-positive or NaN adev cannot be log-scaled (MATLAB would produce -Inf/NaN).
    if (pred(c.tau_s[i]) && c.adev[i] > 0.0) {
      s.tau.push_back(c.tau_s[i]);
      s.adev.push_back(c.adev[i]);
    }
  }
  return s;
}

std::vector<double> log_slopes(const Selection& s) {
  std::vector<double> out;
  for (std::size_t i = 1; i < s.tau.size(); ++i) {
    const double dt = std::log10(s.tau[i]) - std::log10(s.tau[i - 1]);
    out.push_back(dt != 0.0 ? (std::log10(s.adev[i]) - std::log10(s.adev[i - 1])) / dt : 0.0);
  }
  return out;
}

// Index of the slope closest to `target` (MATLAB: [~, i] = min(abs(dlogadev - target))).
std::size_t closest(const std::vector<double>& slopes, double target) {
  std::size_t best = 0;
  for (std::size_t i = 1; i < slopes.size(); ++i) {
    if (std::fabs(slopes[i] - target) < std::fabs(slopes[best] - target)) best = i;
  }
  return best;
}

}  // namespace

std::vector<std::size_t> cluster_sizes(std::size_t L, std::size_t max_num_m) {
  std::vector<std::size_t> out;
  if (max_num_m == 0 || L < 4) return out;
  const std::size_t max_m = std::size_t{1} << static_cast<std::size_t>(std::floor(std::log2(static_cast<double>(L) / 2.0)));
  if (max_num_m == 1) return {1};
  const double step = std::log10(static_cast<double>(max_m)) / static_cast<double>(max_num_m - 1);
  for (std::size_t k = 0; k < max_num_m; ++k) {
    // Clamp the last value: 10^log10(1024) can round to 1023.999... and ceil() must give maxM.
    const double v = (k == max_num_m - 1) ? static_cast<double>(max_m) : std::pow(10.0, step * static_cast<double>(k));
    const auto m = static_cast<std::size_t>(std::ceil(v));
    if (out.empty() || m != out.back()) out.push_back(m);
  }
  return out;
}

AllanCurve allan_deviation(std::vector<double>&& theta, double t0, const std::vector<std::size_t>& ms,
                           const std::function<bool()>& cancelled) {
  AllanCurve c;
  const std::size_t L = theta.size();
  if (L == 0 || !(t0 > 0)) return c;
  // MATLAB: theta = cumsum(data) * t0   (in place)
  double acc = 0.0;
  for (std::size_t i = 0; i < L; ++i) {
    acc += theta[i];
    theta[i] = acc * t0;
  }
  for (const std::size_t m : ms) {
    if (cancelled && cancelled()) break;
    const double tau = static_cast<double>(m) * t0;
    c.tau_s.push_back(tau);
    c.m.push_back(m);
    if (m == 0 || 2 * m >= L) {
      c.adev.push_back(std::numeric_limits<double>::quiet_NaN());
      continue;
    }
    // MATLAB: avar = sum((theta(1+2m:L) - 2 theta(1+m:L-m) + theta(1:L-2m)).^2) / (2 tau^2 (L-2m))
    const std::size_t n = L - 2 * m;
    double sum = 0.0;
    for (std::size_t k = 0; k < n; ++k) {
      const double d = theta[k + 2 * m] - 2.0 * theta[k + m] + theta[k];
      sum += d * d;
    }
    c.adev.push_back(std::sqrt(sum / (2.0 * tau * tau * static_cast<double>(n))));
  }
  return c;
}

NoiseFit fit_noise(const AllanCurve& c, std::size_t max_num_m, const FitLimits& lim) {
  NoiseFit f;
  {  // N: slope -1/2, logN = b (evaluated at tau = 1 s)
    const auto s = select(c, [&](double t) { return t < lim.rw_tau_max_s; });
    const auto sl = log_slopes(s);
    if (!sl.empty()) {
      const std::size_t i = closest(sl, -0.5);
      f.n = std::pow(10.0, std::log10(s.adev[i]) + 0.5 * std::log10(s.tau[i]));
      f.n_ok = true;
    }
  }
  {  // K: slope +1/2, logK = 0.5 log10(3) + b (evaluated at tau = 3 s)
    const auto s = select(c, [&](double t) { return t > lim.rrw_tau_min_s; });
    const auto sl = log_slopes(s);
    if (!sl.empty()) {
      const std::size_t i = closest(sl, 0.5);
      const double b = std::log10(s.adev[i]) - 0.5 * std::log10(s.tau[i]);
      f.k = std::pow(10.0, 0.5 * std::log10(3.0) + b);
      f.k_ok = true;
      f.tau_k_s = s.tau[i];
      f.k_slope = sl[i];
    }
  }
  {  // B: flat region (|slope| < sqrt(1/maxNumM)), lowest adev, divided by scfB = sqrt(2 ln2 / pi)
    const auto s = select(c, [&](double t) {
      if (lim.matlab_bias_upper_only) return lim.bias_tau_max_s > 1.0 && t < lim.bias_tau_max_s;  // AllanVar.m filter
      return t >= lim.bias_tau_min_s && t < lim.bias_tau_max_s;
    });
    const auto sl = log_slopes(s);
    const double tol = max_num_m ? std::sqrt(1.0 / static_cast<double>(max_num_m)) : 0.0;
    std::size_t best = sl.size();
    for (std::size_t i = 0; i < sl.size(); ++i) {
      if (std::fabs(sl[i]) < tol && (best == sl.size() || s.adev[i] < s.adev[best])) best = i;
    }
    if (best < sl.size()) {
      f.b = s.adev[best] / std::sqrt(2.0 * std::log(2.0) / kPi);
      f.tau_b_s = s.tau[best];
      f.b_ok = true;
    }
  }
  return f;
}

// 1/sqrt(s) = 60/sqrt(h);  1/s = 3600/h;  1/s^1.5 = 3600^1.5/h^1.5.
double gyro_n_to_deg_per_sqrt_h(double n) { return n * kRad2Deg * 60.0; }
double gyro_k_to_deg_per_h_per_sqrt_h(double k) { return k * kRad2Deg * 3600.0 * 60.0; }
double gyro_b_to_deg_per_h(double b) { return b * kRad2Deg * 3600.0; }
double accel_n_to_m_per_s_per_sqrt_h(double n) { return n * 60.0; }
double accel_k_to_m_per_s2_per_sqrt_h(double k) { return k * 60.0; }
double accel_b_to_micro_g(double b) { return b / 9.80665 * 1e6; }

}  // namespace mscal::algorithms::imu_noise
