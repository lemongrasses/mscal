// Implementation of the Allan noise-coefficient fits (N, K, B).
//
// Math reference: references/matlab/imu_allan/AllanVar.m. Every fit
// below is a 0-based C++ port of the MATLAB selection / slope-match /
// intercept / coefficient pipeline. See docs/imu_allan_algorithm.md
// for the algorithmic contract.

#include "mscal/backend/allan_variance/allan_noise_fit.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "mscal/backend/allan_variance/allan_result.hpp"

namespace mscal::backend::allan_variance {
namespace {

// Build the (tau_sel, adev_sel) selection together with a mapping back
// to the original curve so caller can record fit_index as a position in
// the *original* AllanAxisCurve, not in the selection.
struct Selection {
  std::vector<double>      tau;        // log-space inputs
  std::vector<double>      adev;
  std::vector<std::size_t> original_index;
};

template <typename Pred>
Selection select(const AllanAxisCurve& curve, Pred pred) {
  Selection s;
  s.tau.reserve(curve.tau_s.size());
  s.adev.reserve(curve.tau_s.size());
  s.original_index.reserve(curve.tau_s.size());
  for (std::size_t i = 0; i < curve.tau_s.size(); ++i) {
    if (pred(curve.tau_s[i])) {
      // adev <= 0 cannot be log-scaled; AllanVar.m silently lets MATLAB
      // produce -Inf, which then poisons the slope match. We mirror
      // that behavior conservatively by dropping non-positive adev
      // entries. Such entries only happen on perfectly constant
      // signals, which are excluded from physical IMU data.
      if (!(curve.adev[i] > 0.0)) continue;
      s.tau.push_back(curve.tau_s[i]);
      s.adev.push_back(curve.adev[i]);
      s.original_index.push_back(i);
    }
  }
  return s;
}

// Local slope of log10(adev) vs. log10(tau) between adjacent
// selection points. Length is selection.size() - 1.
std::vector<double> local_log_slopes(const Selection& sel) {
  std::vector<double> out;
  if (sel.tau.size() < 2) return out;
  out.reserve(sel.tau.size() - 1);
  for (std::size_t i = 1; i < sel.tau.size(); ++i) {
    const double dlog_adev = std::log10(sel.adev[i]) -
                             std::log10(sel.adev[i - 1]);
    const double dlog_tau  = std::log10(sel.tau[i]) -
                             std::log10(sel.tau[i - 1]);
    out.push_back(dlog_tau != 0.0 ? (dlog_adev / dlog_tau) : 0.0);
  }
  return out;
}

}  // namespace

double matlab_bias_scale_factor() noexcept {
  // scfB = sqrt(2*log(2)/pi). MATLAB's `log` is the natural log.
  static const double scfB = std::sqrt(2.0 * std::log(2.0) / M_PI);
  return scfB;
}

RandomWalkFit fit_random_walk(const AllanAxisCurve& curve,
                              double                rw_tau_lim_s) {
  RandomWalkFit out;
  auto sel = select(curve, [&](double t) { return t < rw_tau_lim_s; });
  const auto slopes = local_log_slopes(sel);
  if (slopes.empty()) return out;

  // MATLAB: [~, i] = min(abs(dlogadev - (-0.5)))
  std::size_t best = 0;
  double      best_err = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < slopes.size(); ++i) {
    const double err = std::fabs(slopes[i] - (-0.5));
    if (err < best_err) {
      best_err = err;
      best     = i;
    }
  }

  // MATLAB index i used in logadev(i) / logtau(i) — same i as in
  // the slope vector, applied to the original selection arrays (the
  // diff vector's i-th entry references the i-th *left endpoint*).
  const double log_tau  = std::log10(sel.tau[best]);
  const double log_adev = std::log10(sel.adev[best]);
  const double slope    = -0.5;
  const double b        = log_adev - slope * log_tau;
  // MATLAB: logN = slope*log(1) + b. log(1) = 0, so logN = b. N = 10^b.
  out.coefficient = std::pow(10.0, b);
  out.fit_index   = sel.original_index[best];
  out.ok          = true;
  return out;
}

RateRandomWalkFit fit_rate_random_walk(const AllanAxisCurve& curve,
                                       double                rrw_tau_lower_s) {
  RateRandomWalkFit out;
  auto sel = select(curve, [&](double t) { return t > rrw_tau_lower_s; });
  const auto slopes = local_log_slopes(sel);
  if (slopes.empty()) return out;

  std::size_t best = 0;
  double      best_err = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < slopes.size(); ++i) {
    const double err = std::fabs(slopes[i] - 0.5);
    if (err < best_err) {
      best_err = err;
      best     = i;
    }
  }

  const double log_tau  = std::log10(sel.tau[best]);
  const double log_adev = std::log10(sel.adev[best]);
  const double slope    = 0.5;
  const double b        = log_adev - slope * log_tau;
  // MATLAB: logK = 0.5 * log10(3) + b.
  const double logK = 0.5 * std::log10(3.0) + b;
  out.coefficient = std::pow(10.0, logK);
  out.fit_index   = sel.original_index[best];
  out.ok          = true;
  return out;
}

BiasInstabilityFit fit_bias_instability(
    const AllanAxisCurve& curve,
    double                tau_lower_s,
    double                tau_upper_s,
    std::size_t           max_num_m,
    bool                  matlab_legacy_upper_bound_only) {
  BiasInstabilityFit out;

  // MATLAB:
  //   selected = tau(b_tau_lim(2) > 1 & tau < b_tau_lim(2))
  // The scalar `b_tau_lim(2) > 1` is true whenever the upper bound is
  // greater than 1 (which is always the case for the project's
  // defaults), and false otherwise. In legacy mode we replicate the
  // bug-for-bug behavior; in non-legacy mode we apply both bounds.
  auto pred = [&](double t) {
    if (matlab_legacy_upper_bound_only) {
      return (tau_upper_s > 1.0) && (t < tau_upper_s);
    }
    return (t >= tau_lower_s) && (t < tau_upper_s);
  };
  auto sel = select(curve, pred);
  if (sel.tau.size() < 2) return out;

  const auto slopes = local_log_slopes(sel);
  if (slopes.empty()) return out;

  // MATLAB: nearslope = abs(dlogadev - 0) < sqrt(1 / maxNumM)
  const double tol = (max_num_m > 0)
                        ? std::sqrt(1.0 / static_cast<double>(max_num_m))
                        : 0.0;
  std::vector<std::size_t> candidates;
  candidates.reserve(slopes.size());
  for (std::size_t i = 0; i < slopes.size(); ++i) {
    if (std::fabs(slopes[i]) < tol) candidates.push_back(i);
  }
  if (candidates.empty()) return out;

  // MATLAB: [~, i] = min(logadev(j))  → pick the candidate with the
  // smallest log10(adev). The candidate indices reference the *left
  // endpoint* of each slope window (positions in `sel`).
  std::size_t best_c = candidates.front();
  double      best_log_adev = std::log10(sel.adev[best_c]);
  for (std::size_t k = 1; k < candidates.size(); ++k) {
    const std::size_t c   = candidates[k];
    const double      val = std::log10(sel.adev[c]);
    if (val < best_log_adev) {
      best_log_adev = val;
      best_c        = c;
    }
  }

  const double b = best_log_adev;  // slope = 0, so the intercept is the value itself.
  const double scfB = matlab_bias_scale_factor();
  const double logB = b - std::log10(scfB);

  out.coefficient = std::pow(10.0, logB);
  out.tau_s       = sel.tau[best_c];
  out.fit_index   = sel.original_index[best_c];
  out.ok          = true;
  return out;
}

}  // namespace mscal::backend::allan_variance
