// AllanOptions — knobs for MATLAB-compatible Allan-variance computation.
//
// The defaults intentionally match ErrorModel.m so out-of-the-box runs
// reproduce the user's MATLAB pipeline. Every field is documented at
// the point of definition; see docs/imu_allan_algorithm.md for the
// algorithmic contract.
//
// Public dependencies: standard library only.

#pragma once

#include <cstddef>

namespace mscal::backend::allan_variance {

// The only Allan computation mode implemented in M2a. Reserved as an
// enum so future modes (e.g. classic non-overlapping, total-variance,
// fully-overlapping with prewhitening) can be added without breaking
// the function signature.
enum class AllanComputationMode {
  MatlabCompatibleOverlapping,
};

struct AllanOptions {
  // Algorithm selection. Only MatlabCompatibleOverlapping is wired today.
  AllanComputationMode mode = AllanComputationMode::MatlabCompatibleOverlapping;

  // MATLAB's `maxNumM`: number of log-spaced cluster sizes between 1 and
  // 2^floor(log2(L/2)) before ceil-and-unique. Default mirrors
  // ErrorModel.m (sampling density 100).
  std::size_t max_num_m = 100;

  // ---- Gyro fit thresholds (ErrorModel.m defaults) -------------------------

  // ARW (Angle Random Walk, slope -1/2) fit selects tau < this limit.
  double gyro_random_walk_tau_limit_s = 1.0e2;

  // ARRW (Rate Random Walk, slope +1/2) fit selects tau > this limit.
  double gyro_rate_random_walk_tau_lower_s = 1.0e1;

  // Bias-instability fit nominal range. In MATLAB-compat mode (see
  // matlab_legacy_bias_upper_bound_only) only the *upper* bound is
  // actually applied because of the way AllanVar.m wrote the filter.
  double gyro_bias_tau_lower_s = 1.0e0;
  double gyro_bias_tau_upper_s = 1.0e3;

  // ---- Accel fit thresholds (ErrorModel.m defaults) ------------------------

  // VRW (Velocity Random Walk, slope -1/2) fit selects tau < this limit.
  double accel_random_walk_tau_limit_s = 1.0e2;

  // ACRW (Acceleration Random Walk, slope +1/2) fit selects tau > this
  // limit.
  double accel_rate_random_walk_tau_lower_s = 1.0e1;

  // Accel bias-instability fit nominal range. Same legacy upper-only
  // behavior in MATLAB-compat mode.
  double accel_bias_tau_lower_s = 1.0e0;
  double accel_bias_tau_upper_s = 1.0e3;

  // If true, replicates the AllanVar.m bias-fit filter exactly:
  //   selected = tau(b_tau_lim(2) > 1 & tau < b_tau_lim(2))
  // which collapses to `tau < upper_bound` whenever upper_bound > 1 and
  // ignores `gyro_bias_tau_lower_s` / `accel_bias_tau_lower_s`. Set
  // this to false to use both bounds (more intuitive but no longer
  // MATLAB-identical). M2a defaults to true.
  bool matlab_legacy_bias_upper_bound_only = true;

  // ---- Timestamp sanity policy --------------------------------------------

  // Reject duplicate timestamps before computing the sampling interval.
  // ErrorModel.m uses mean(diff(Timestamp)); duplicates would skew it
  // toward zero. Disable only for tests that intentionally craft
  // degenerate datasets.
  bool reject_duplicate_timestamps = true;

  // Reject non-monotonic timestamps before computing the sampling
  // interval.
  bool reject_non_monotonic_timestamps = true;

  // If the relative deviation of dt around its mean exceeds this ratio,
  // a warning is appended to AllanResult::warnings. 0.05 means "warn
  // when jitter exceeds 5% of the mean sampling interval".
  double timestamp_jitter_warning_ratio = 0.05;
};

}  // namespace mscal::backend::allan_variance
