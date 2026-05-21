// Allan noise-coefficient fitting primitives.
//
// One function per coefficient (N, K, B). Each consumes an
// AllanAxisCurve and a selection rule (tau bound + slope target),
// returns a fitted coefficient plus the anchor index inside the
// original curve, and applies the exact same selection / slope / fit
// math as AllanVar.m.
//
// The functions are pure and have no opinion about which curve they
// receive — gyro and accel curves are processed the same way.

#pragma once

#include <cstddef>

#include "mscal/backend/allan_variance/allan_result.hpp"

namespace mscal::backend::allan_variance {

// MATLAB's bias-instability scale factor scfB = sqrt(2*log(2)/pi).
// Exposed so callers (and tests) do not silently reinvent it.
double matlab_bias_scale_factor() noexcept;

struct RandomWalkFit {
  double      coefficient = 0.0;   // N = 10^b      (slope -1/2)
  std::size_t fit_index   = AllanAxisNoise::kInvalidFitIndex;
  bool        ok          = false;
};

struct RateRandomWalkFit {
  double      coefficient = 0.0;   // K = 10^(0.5*log10(3) + b)  (slope +1/2)
  std::size_t fit_index   = AllanAxisNoise::kInvalidFitIndex;
  bool        ok          = false;
};

struct BiasInstabilityFit {
  double      coefficient = 0.0;   // B = 10^(b - log10(scfB))   (slope 0)
  double      tau_s       = 0.0;
  std::size_t fit_index   = AllanAxisNoise::kInvalidFitIndex;
  bool        ok          = false;
};

// Fit the Random Walk coefficient N (AllanVar.m §Random Walk).
//
//   selected = tau < rw_tau_lim
//   dlogadev = diff(log10(adev_sel)) / diff(log10(tau_sel))
//   i        = argmin |dlogadev - (-0.5)|
//   b        = log10(adev_sel[i]) - (-0.5) * log10(tau_sel[i])
//   N        = 10^b   (because MATLAB's slope*log(1)+b = b)
RandomWalkFit fit_random_walk(const AllanAxisCurve& curve,
                              double                rw_tau_lim_s);

// Fit the Rate Random Walk coefficient K (AllanVar.m §Rate Random
// Walk).
//
//   selected = tau > rrw_tau_lim
//   dlogadev = diff(log10(adev_sel)) / diff(log10(tau_sel))
//   i        = argmin |dlogadev - (+0.5)|
//   b        = log10(adev_sel[i]) - 0.5 * log10(tau_sel[i])
//   K        = 10^(0.5*log10(3) + b)
RateRandomWalkFit fit_rate_random_walk(const AllanAxisCurve& curve,
                                       double                rrw_tau_lower_s);

// Fit the Bias Instability coefficient B (AllanVar.m §Bias
// Instability).
//
//   if matlab_legacy_upper_bound_only:
//     selected = tau where (tau_upper > 1) && (tau < tau_upper)
//   else:
//     selected = tau where (tau >= tau_lower) && (tau < tau_upper)
//
//   tol      = sqrt(1 / max_num_m)
//   cand     = indices where |dlogadev - 0| < tol
//   c        = argmin over cand of log10(adev_sel[cand])
//   b        = log10(adev_sel[c])
//   tauB     = tau_sel[c]
//   B        = 10^(b - log10(scfB))   where scfB = sqrt(2*log(2)/pi)
//
// Returns ok=false when no near-zero-slope candidate exists. The
// caller is expected to add a warning to the result.
BiasInstabilityFit fit_bias_instability(const AllanAxisCurve& curve,
                                        double                tau_lower_s,
                                        double                tau_upper_s,
                                        std::size_t           max_num_m,
                                        bool                  matlab_legacy_upper_bound_only);

}  // namespace mscal::backend::allan_variance
