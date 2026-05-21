// Top-level glue for MATLAB-compatible Allan-variance computation.
//
// Sequence of operations (matches ErrorModel.m):
//   1. Sanity-check timestamps from the canonical ImuDataset.
//   2. Compute the mean sampling interval t0 = mean(diff(timestamps)).
//   3. Generate the MATLAB cluster-size schedule once for all six axes
//      (length depends only on L and max_num_m).
//   4. For each axis, run compute_overlapping_allan_deviation().
//   5. For each axis, fit N (slope -1/2), K (+1/2), and B (slope 0) with
//      the appropriate per-family tau thresholds.

#include "mscal/backend/allan_variance/imu_allan.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <sstream>
#include <string>
#include <vector>

#include "mscal/backend/allan_variance/allan_deviation.hpp"
#include "mscal/backend/allan_variance/allan_noise_fit.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"
#include "mscal/sensors/imu_sample.hpp"

namespace mscal::backend::allan_variance {
namespace {

struct TimingInfo {
  double                   t0_s        = 0.0;
  double                   fs_hz       = 0.0;
  double                   jitter_ratio = 0.0;
  std::vector<std::string> warnings;
};

::mscal::Expected<TimingInfo> validate_timing(
    const ::mscal::ImuDataset& dataset,
    const AllanOptions&        options) {
  using ::mscal::ErrorCode;
  using ::mscal::Status;

  TimingInfo info;
  const auto& s = dataset.samples;
  if (s.size() < 4) {
    return Status::fail(ErrorCode::DatasetError,
        "imu-allan: need at least 4 samples; got " +
        std::to_string(s.size()));
  }

  // Pass 1: monotonicity / duplicates.
  std::int64_t prev_ns = s.front().t.nanoseconds();
  for (std::size_t i = 1; i < s.size(); ++i) {
    const std::int64_t cur_ns = s[i].t.nanoseconds();
    const std::int64_t dt_ns  = cur_ns - prev_ns;
    if (dt_ns == 0 && options.reject_duplicate_timestamps) {
      return Status::fail(ErrorCode::ImuTimestampNonMonotonic,
          "imu-allan: duplicate timestamp at sample index " +
          std::to_string(i));
    }
    if (dt_ns < 0 && options.reject_non_monotonic_timestamps) {
      return Status::fail(ErrorCode::ImuTimestampNonMonotonic,
          "imu-allan: non-monotonic timestamp at sample index " +
          std::to_string(i));
    }
    prev_ns = cur_ns;
  }

  // Pass 2: mean dt and jitter.
  const std::int64_t first_ns = s.front().t.nanoseconds();
  const std::int64_t last_ns  = s.back().t.nanoseconds();
  const double total_s = static_cast<double>(last_ns - first_ns) * 1.0e-9;
  if (!(total_s > 0.0)) {
    return Status::fail(ErrorCode::DatasetError,
        "imu-allan: total duration is non-positive; "
        "timestamps may be in the wrong unit");
  }
  // mean(diff(t)) over (s.size() - 1) gaps equals total_s / (size - 1)
  // exactly; no need to sum all the diffs.
  const double mean_dt = total_s / static_cast<double>(s.size() - 1);
  if (!(mean_dt > 0.0)) {
    return Status::fail(ErrorCode::DatasetError,
        "imu-allan: mean sampling interval is non-positive");
  }
  info.t0_s  = mean_dt;
  info.fs_hz = 1.0 / mean_dt;

  // Jitter: relative deviation of dt around mean_dt. Use the (already
  // canonical) int64 ns differences to avoid double cancellation.
  double max_abs_dev = 0.0;
  for (std::size_t i = 1; i < s.size(); ++i) {
    const double dt = static_cast<double>(s[i].t.nanoseconds() -
                                          s[i - 1].t.nanoseconds()) * 1.0e-9;
    const double dev = std::fabs(dt - mean_dt);
    if (dev > max_abs_dev) max_abs_dev = dev;
  }
  info.jitter_ratio = (mean_dt > 0.0) ? (max_abs_dev / mean_dt) : 0.0;
  if (info.jitter_ratio > options.timestamp_jitter_warning_ratio) {
    std::ostringstream oss;
    oss << "imu-allan: timestamp jitter " << info.jitter_ratio
        << " exceeds warning ratio "
        << options.timestamp_jitter_warning_ratio
        << "; MATLAB-compat mode uses mean dt and does not resample.";
    info.warnings.push_back(oss.str());
  }
  return info;
}

std::vector<double> extract_axis(const ::mscal::ImuDataset& dataset,
                                 int axis,
                                 bool is_gyro) {
  std::vector<double> out;
  out.reserve(dataset.samples.size());
  for (const auto& s : dataset.samples) {
    const ::mscal::Vec3& v = is_gyro ? s.gyro_rad_s : s.accel_m_s2;
    switch (axis) {
      case 0: out.push_back(v.x()); break;
      case 1: out.push_back(v.y()); break;
      default: out.push_back(v.z()); break;
    }
  }
  return out;
}

void run_axis(const std::vector<double>&     data,
              double                         t0,
              const std::vector<std::size_t>& cluster_sizes,
              double                         rw_tau_lim_s,
              double                         rrw_tau_lower_s,
              double                         bias_tau_lower_s,
              double                         bias_tau_upper_s,
              const AllanOptions&            options,
              const std::string&             axis_name,
              AllanAxisCurve&                out_curve,
              AllanAxisNoise&                out_noise,
              std::vector<std::string>&      warnings) {
  out_curve = compute_overlapping_allan_deviation(data, t0, cluster_sizes);

  const auto rw = fit_random_walk(out_curve, rw_tau_lim_s);
  out_noise.random_walk           = rw.coefficient;
  out_noise.random_walk_fit_index = rw.fit_index;
  if (!rw.ok) {
    warnings.push_back("imu-allan: " + axis_name +
                       " — random-walk fit skipped (no tau<rw_tau_lim "
                       "or insufficient points)");
  }

  const auto rrw = fit_rate_random_walk(out_curve, rrw_tau_lower_s);
  out_noise.rate_random_walk           = rrw.coefficient;
  out_noise.rate_random_walk_fit_index = rrw.fit_index;
  if (!rrw.ok) {
    warnings.push_back("imu-allan: " + axis_name +
                       " — rate-random-walk fit skipped (no tau>rrw_tau_lower "
                       "or insufficient points)");
  }

  const auto bi = fit_bias_instability(out_curve,
                                       bias_tau_lower_s,
                                       bias_tau_upper_s,
                                       options.max_num_m,
                                       options.matlab_legacy_bias_upper_bound_only);
  out_noise.bias_instability       = bi.coefficient;
  out_noise.bias_instability_tau_s = bi.tau_s;
  out_noise.bias_fit_index         = bi.fit_index;
  if (!bi.ok) {
    warnings.push_back("imu-allan: " + axis_name +
                       " — bias-instability fit skipped (no near-zero-slope "
                       "region inside [tau_lower, tau_upper))");
  }
}

}  // namespace

::mscal::Expected<ImuAllanResult> compute_imu_allan_matlab_compatible(
    const ::mscal::ImuDataset& dataset,
    const AllanOptions&        options) {
  if (options.mode != AllanComputationMode::MatlabCompatibleOverlapping) {
    return ::mscal::Status::fail(::mscal::ErrorCode::InvalidArgument,
        "imu-allan: only MatlabCompatibleOverlapping is implemented in M2a");
  }

  auto timing = validate_timing(dataset, options);
  if (!timing.ok()) return timing.error();

  ImuAllanResult result;
  result.sample_interval_s = timing.value().t0_s;
  result.sample_rate_hz    = timing.value().fs_hz;
  result.sample_count      = dataset.samples.size();
  result.warnings          = std::move(timing.value().warnings);

  const std::size_t L = dataset.samples.size();
  const auto cluster_sizes = generate_cluster_sizes(L, options.max_num_m);
  if (cluster_sizes.empty()) {
    return ::mscal::Status::fail(::mscal::ErrorCode::DatasetError,
        "imu-allan: cannot generate any cluster sizes "
        "(dataset too short for max_num_m)");
  }

  // Six per-axis runs.
  run_axis(extract_axis(dataset, 0, true), timing.value().t0_s,
           cluster_sizes,
           options.gyro_random_walk_tau_limit_s,
           options.gyro_rate_random_walk_tau_lower_s,
           options.gyro_bias_tau_lower_s,
           options.gyro_bias_tau_upper_s,
           options, "gyro_x",
           result.gyro_x, result.gyro_x_noise, result.warnings);

  run_axis(extract_axis(dataset, 1, true), timing.value().t0_s,
           cluster_sizes,
           options.gyro_random_walk_tau_limit_s,
           options.gyro_rate_random_walk_tau_lower_s,
           options.gyro_bias_tau_lower_s,
           options.gyro_bias_tau_upper_s,
           options, "gyro_y",
           result.gyro_y, result.gyro_y_noise, result.warnings);

  run_axis(extract_axis(dataset, 2, true), timing.value().t0_s,
           cluster_sizes,
           options.gyro_random_walk_tau_limit_s,
           options.gyro_rate_random_walk_tau_lower_s,
           options.gyro_bias_tau_lower_s,
           options.gyro_bias_tau_upper_s,
           options, "gyro_z",
           result.gyro_z, result.gyro_z_noise, result.warnings);

  run_axis(extract_axis(dataset, 0, false), timing.value().t0_s,
           cluster_sizes,
           options.accel_random_walk_tau_limit_s,
           options.accel_rate_random_walk_tau_lower_s,
           options.accel_bias_tau_lower_s,
           options.accel_bias_tau_upper_s,
           options, "accel_x",
           result.accel_x, result.accel_x_noise, result.warnings);

  run_axis(extract_axis(dataset, 1, false), timing.value().t0_s,
           cluster_sizes,
           options.accel_random_walk_tau_limit_s,
           options.accel_rate_random_walk_tau_lower_s,
           options.accel_bias_tau_lower_s,
           options.accel_bias_tau_upper_s,
           options, "accel_y",
           result.accel_y, result.accel_y_noise, result.warnings);

  run_axis(extract_axis(dataset, 2, false), timing.value().t0_s,
           cluster_sizes,
           options.accel_random_walk_tau_limit_s,
           options.accel_rate_random_walk_tau_lower_s,
           options.accel_bias_tau_lower_s,
           options.accel_bias_tau_upper_s,
           options, "accel_z",
           result.accel_z, result.accel_z_noise, result.warnings);

  return result;
}

}  // namespace mscal::backend::allan_variance
