#pragma once

// Allan variance and IMU noise coefficients (ported from legacy backends/allan_variance,
// itself a line-by-line port of references/matlab/imu_allan/AllanVar.m).
//
// Units (SI, for a gyro axis in rad/s or an accel axis in m/s^2; "u" = rad or m):
//   N  white-noise density (slope -1/2):      u/s/sqrt(Hz) = u/sqrt(s)    [ARW / VRW]
//   K  rate random walk  (slope +1/2):         u/s^2/sqrt(Hz) = u/s^1.5   [bias random walk]
//   B  bias instability  (slope 0, /scfB):     u/s
// with sigma(tau) = N / sqrt(tau),  sigma(tau) = K * sqrt(tau / 3),  min sigma = B * sqrt(2 ln2 / pi).

#include <cstddef>
#include <functional>
#include <limits>
#include <vector>

namespace mscal::algorithms::imu_noise {

struct AllanCurve {
  std::vector<double> tau_s;
  std::vector<std::size_t> m;
  std::vector<double> adev;  // NaN where L - 2m <= 0 (as in AllanVar.m)
};

struct NoiseFit {
  bool n_ok = false, k_ok = false, b_ok = false;
  double n = std::numeric_limits<double>::quiet_NaN();
  double k = std::numeric_limits<double>::quiet_NaN();
  double b = std::numeric_limits<double>::quiet_NaN();
  double tau_b_s = std::numeric_limits<double>::quiet_NaN();
  // Where K was read: tau and the local log-log slope there (+1/2 on a real rate-random-walk region).
  double tau_k_s = std::numeric_limits<double>::quiet_NaN();
  double k_slope = std::numeric_limits<double>::quiet_NaN();
};

struct FitLimits {
  double rw_tau_max_s = 1e2;    // N fit uses tau < this
  double rrw_tau_min_s = 1e1;   // K fit uses tau > this
  double bias_tau_min_s = 1e0;  // B fit range (lower bound ignored in MATLAB-compatible mode)
  double bias_tau_max_s = 1e3;
  bool matlab_bias_upper_only = true;
};

// MATLAB: m = unique(ceil(logspace(0, log10(2^floor(log2(L/2))), max_num_m))).
std::vector<std::size_t> cluster_sizes(std::size_t L, std::size_t max_num_m);

// Overlapping Allan deviation. `data` is consumed (overwritten by its cumulative sum) to
// keep peak memory at one copy per axis for long recordings.
// `cancelled` (optional) is polled between cluster sizes; the curve is then left incomplete.
AllanCurve allan_deviation(std::vector<double>&& data, double t0, const std::vector<std::size_t>& m,
                           const std::function<bool()>& cancelled = {});

NoiseFit fit_noise(const AllanCurve& curve, std::size_t max_num_m, const FitLimits& limits);

// Display conversions, derived from the SI units above (not copied from ErrorModel.m;
// see docs/evidence/imu_noise.md for why its K factor differs).
double gyro_n_to_deg_per_sqrt_h(double n_rad_per_sqrt_s);        // x (180/pi) * 60
double gyro_k_to_deg_per_h_per_sqrt_h(double k_rad_per_s1_5);    // x (180/pi) * 3600^1.5
double gyro_b_to_deg_per_h(double b_rad_per_s);                  // x (180/pi) * 3600
double accel_n_to_m_per_s_per_sqrt_h(double n_m_per_s1_5);       // x 60
double accel_k_to_m_per_s2_per_sqrt_h(double k_m_per_s2_5);      // x 60
double accel_b_to_micro_g(double b_m_per_s2);                    // / 9.80665 * 1e6

}  // namespace mscal::algorithms::imu_noise
