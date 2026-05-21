// Implementation of the Allan-deviation low-level primitives.
//
// Math reference: references/matlab/imu_allan/AllanVar.m (kept in-tree
// as the algorithmic contract). Every step below is annotated with the
// MATLAB line it mirrors so future readers can audit parity at a
// glance.

#include "mscal/backend/allan_variance/allan_deviation.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace mscal::backend::allan_variance {

std::vector<std::size_t> generate_cluster_sizes(std::size_t L,
                                                std::size_t max_num_m) {
  std::vector<std::size_t> out;
  if (max_num_m == 0)         return out;
  if (L < 4)                  return out;   // maxM = 2^floor(log2(L/2)) < 1

  // MATLAB: maxM = 2^floor(log2(L/2))
  const double L_over_2 = static_cast<double>(L) / 2.0;
  const std::size_t exp_of_two =
      static_cast<std::size_t>(std::floor(std::log2(L_over_2)));
  std::size_t maxM = std::size_t{1} << exp_of_two;
  if (maxM < 1) maxM = 1;

  // MATLAB: m = logspace(log10(1), log10(maxM), max_num_m)
  //
  // logspace(a, b, n) returns n logarithmically equally-spaced values
  // from 10^a to 10^b *inclusive of both endpoints*. We need that
  // inclusivity so the first entry is exactly 1 and the last is
  // exactly maxM, otherwise ceil(...) at the endpoints can shift.
  out.reserve(max_num_m);
  if (max_num_m == 1) {
    out.push_back(static_cast<std::size_t>(std::ceil(1.0)));
  } else {
    const double log10_maxM = std::log10(static_cast<double>(maxM));
    const double step       = log10_maxM /
                              static_cast<double>(max_num_m - 1);
    std::size_t last_pushed = 0;
    for (std::size_t k = 0; k < max_num_m; ++k) {
      double v = std::pow(10.0, step * static_cast<double>(k));
      // The final step value must be exactly 10^log10_maxM = maxM but
      // floating-point rounding can leave it as 1023.999... for
      // maxM = 1024. Clamp the endpoint so ceil() agrees with MATLAB.
      if (k == max_num_m - 1) v = static_cast<double>(maxM);
      const std::size_t m = static_cast<std::size_t>(std::ceil(v));
      // MATLAB's `unique` preserves order; because the input is
      // non-decreasing here, "unique" reduces to "skip when same as
      // previous".
      if (out.empty() || m != last_pushed) {
        out.push_back(m);
        last_pushed = m;
      }
    }
  }
  return out;
}

AllanAxisCurve compute_overlapping_allan_deviation(
    const std::vector<double>&     data,
    double                         t0,
    const std::vector<std::size_t>& cluster_sizes) {
  AllanAxisCurve curve;
  const std::size_t L = data.size();
  if (L == 0 || t0 <= 0.0 || cluster_sizes.empty()) return curve;

  // MATLAB: theta = cumsum(data, 1) * t0
  std::vector<double> theta(L, 0.0);
  double acc = 0.0;
  for (std::size_t i = 0; i < L; ++i) {
    acc += data[i];
    theta[i] = acc * t0;
  }

  curve.tau_s.reserve(cluster_sizes.size());
  curve.cluster_size_m.reserve(cluster_sizes.size());
  curve.adev.reserve(cluster_sizes.size());
  curve.effective_sample_count.reserve(cluster_sizes.size());

  for (const std::size_t mi : cluster_sizes) {
    // MATLAB: avar(i,:) = sum((theta(1+2*mi:L)
    //                         - 2*theta(1+mi:L-mi)
    //                         + theta(1:L-2*mi)).^2)
    //         / (2 * tau.^2 * (L - 2*mi))
    //
    // AllanVar.m does not drop cluster sizes when L - 2*mi <= 0; the
    // sum is empty and the division yields NaN in adev. Match that
    // behavior so the tau grid length agrees with MATLAB golden parity.
    const double tau = static_cast<double>(mi) * t0;
    curve.tau_s.push_back(tau);
    curve.cluster_size_m.push_back(mi);

    if (mi == 0 || 2 * mi >= L) {
      curve.adev.push_back(std::numeric_limits<double>::quiet_NaN());
      curve.effective_sample_count.push_back(0);
      continue;
    }

    const std::size_t N_eff = L - 2 * mi;
    double sum_sq = 0.0;
    for (std::size_t k = 0; k < N_eff; ++k) {
      const double d = theta[k + 2 * mi]
                     - 2.0 * theta[k + mi]
                     + theta[k];
      sum_sq += d * d;
    }
    const double avar = sum_sq /
                        (2.0 * tau * tau * static_cast<double>(N_eff));
    const double adev = std::sqrt(avar);
    curve.adev.push_back(adev);
    curve.effective_sample_count.push_back(N_eff);
  }

  return curve;
}

}  // namespace mscal::backend::allan_variance
