// AllanResult / AllanAxisCurve / AllanAxisNoise — output of the
// MATLAB-compatible Allan-variance computation for an IMU dataset.
//
// All values are stored in canonical SI units (rad/s for gyro, m/s^2
// for accel). Unit conversions to MATLAB report conventions (deg/h,
// mGal, ...) are done by the caller, not by this module.
//
// Public dependencies: standard library only.

#pragma once

#include <cstddef>
#include <limits>
#include <string>
#include <vector>

namespace mscal::backend::allan_variance {

// Per-axis Allan-deviation curve.
//
// All four vectors have the same length and are indexed by cluster
// position: tau_s[i] corresponds to cluster_size_m[i] and adev[i]. The
// effective sample count at position i is (L - 2*m_i) and is the number
// of overlapping triples summed into avar[i]. This is the same count
// the divisor uses in AllanVar.m.
struct AllanAxisCurve {
  std::vector<double>      tau_s;
  std::vector<std::size_t> cluster_size_m;
  std::vector<double>      adev;
  std::vector<std::size_t> effective_sample_count;

  bool empty() const noexcept { return tau_s.empty(); }
};

// Per-axis noise coefficients fitted from the curve.
//
// Each coefficient is in canonical SI units (rad/s family for gyro,
// m/s^2 family for accel). `*_fit_index` is the cluster-position index
// (into AllanAxisCurve::tau_s / ::adev) where the fit was anchored.
// Sentinel value std::numeric_limits<std::size_t>::max() indicates the
// fit failed (insufficient samples in the selection window or no
// near-zero-slope region for the bias fit); a corresponding warning is
// pushed into ImuAllanResult::warnings.
//
// Coefficient definitions follow AllanVar.m:
//   - random_walk      (N) — slope -1/2 family, units rad/s/sqrt(Hz)
//                            for gyro or (m/s^2)/sqrt(Hz) for accel.
//   - rate_random_walk (K) — slope +1/2 family, units rad/s*sqrt(Hz)
//                            for gyro or (m/s^2)*sqrt(Hz) for accel.
//   - bias_instability (B) — flat-floor coefficient, units rad/s for
//                            gyro or m/s^2 for accel. The MATLAB scale
//                            factor scfB = sqrt(2*log(2)/pi) is
//                            already absorbed into this value (see
//                            allan_noise_fit.cpp).
struct AllanAxisNoise {
  double random_walk           = 0.0;
  double rate_random_walk      = 0.0;
  double bias_instability      = 0.0;
  double bias_instability_tau_s = 0.0;

  static constexpr std::size_t kInvalidFitIndex =
      std::numeric_limits<std::size_t>::max();

  std::size_t random_walk_fit_index      = kInvalidFitIndex;
  std::size_t rate_random_walk_fit_index = kInvalidFitIndex;
  std::size_t bias_fit_index             = kInvalidFitIndex;

  bool random_walk_ok() const noexcept {
    return random_walk_fit_index != kInvalidFitIndex;
  }
  bool rate_random_walk_ok() const noexcept {
    return rate_random_walk_fit_index != kInvalidFitIndex;
  }
  bool bias_ok() const noexcept {
    return bias_fit_index != kInvalidFitIndex;
  }
};

struct ImuAllanResult {
  // Per-axis curves. All six axes share the same cluster-size schedule
  // because the schedule depends only on L and maxNumM.
  AllanAxisCurve gyro_x;
  AllanAxisCurve gyro_y;
  AllanAxisCurve gyro_z;
  AllanAxisCurve accel_x;
  AllanAxisCurve accel_y;
  AllanAxisCurve accel_z;

  AllanAxisNoise gyro_x_noise;
  AllanAxisNoise gyro_y_noise;
  AllanAxisNoise gyro_z_noise;
  AllanAxisNoise accel_x_noise;
  AllanAxisNoise accel_y_noise;
  AllanAxisNoise accel_z_noise;

  // Sampling interval used for the computation (mean dt across the
  // dataset, in seconds). MATLAB-compat mode never uses median dt.
  double sample_interval_s = 0.0;
  double sample_rate_hz    = 0.0;

  // Number of samples (L in AllanVar.m).
  std::size_t sample_count = 0;

  // Any warnings raised during computation: timestamp jitter,
  // insufficient samples for a particular fit, ignored MATLAB
  // outlier-removal path, etc.
  std::vector<std::string> warnings;
};

}  // namespace mscal::backend::allan_variance
