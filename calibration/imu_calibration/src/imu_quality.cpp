#include "mscal/calibration/imu_calibration/imu_quality.hpp"

#include <cmath>
#include <limits>
#include <string>

namespace mscal::calibration::imu_calibration {
namespace {

namespace av = backend::allan_variance;

struct AxisCurveStats {
  std::size_t finite_tau{0};
  std::size_t nan_adev_tail{0};
};

AxisCurveStats curve_stats(const av::AllanAxisCurve& c) {
  AxisCurveStats s;
  for (double a : c.adev) {
    if (std::isfinite(a)) {
      ++s.finite_tau;
    } else {
      ++s.nan_adev_tail;
    }
  }
  return s;
}

void add_rejection(QualityReport& q, const std::string& code,
                   const std::string& reason) {
  q.rejections.push_back(QualityRejection{code, reason});
}

void set_failed(QualityReport& q) {
  q.status = QualityStatus::Failed;
}

void maybe_warn(QualityReport& q, const std::string& msg) {
  q.warnings.push_back(msg);
  if (q.status == QualityStatus::Passed) {
    q.status = QualityStatus::PassedWithWarnings;
  }
}

struct ProfileLimits {
  std::int64_t min_sample_count;
  double       min_duration_s;
  std::size_t  min_finite_adev_per_axis;
  bool         fail_on_missing_fit;
};

ProfileLimits limits_for(ImuQualityProfile profile) {
  switch (profile) {
    case ImuQualityProfile::Relaxed:
      return {32, 0.25, 2, false};
    case ImuQualityProfile::Default:
      return {500, 5.0, 8, true};
  }
  return {500, 5.0, 8, true};
}

void check_axis_fits(QualityReport& q, const char* family, const char* axis,
                     bool n_ok, bool k_ok, bool b_ok, bool fail_on_missing) {
  q.metrics[std::string(family) + "_" + std::string(axis) + "_random_walk_ok"] =
      n_ok ? 1.0 : 0.0;
  q.metrics[std::string(family) + "_" + std::string(axis) +
            "_rate_random_walk_ok"] = k_ok ? 1.0 : 0.0;
  q.metrics[std::string(family) + "_" + std::string(axis) +
            "_bias_instability_ok"] = b_ok ? 1.0 : 0.0;
  if (!n_ok || !k_ok || !b_ok) {
    const std::string msg =
        std::string(family) + " " + axis + " Allan fit incomplete (N/K/B)";
    if (fail_on_missing) {
      add_rejection(q, "allan_fit_incomplete", msg);
      set_failed(q);
    } else {
      maybe_warn(q, msg);
    }
  }
}

}  // namespace

QualityReport evaluate_imu_calibration_quality(
    const ImuDiagnostics& diagnostics,
    const av::ImuAllanResult& allan,
    ImuQualityProfile profile) {
  QualityReport q;
  q.profile = quality_profile_name(profile);
  q.status  = QualityStatus::Passed;

  const auto lim = limits_for(profile);

  q.metrics["sample_count"]              = static_cast<double>(diagnostics.sample_count);
  q.metrics["duration_s"]                = diagnostics.duration_s;
  q.metrics["sample_rate_hz"]            = diagnostics.sample_rate_hz;
  q.metrics["duplicate_timestamp_count"] = static_cast<double>(diagnostics.duplicate_timestamp_count);
  q.metrics["non_monotonic_count"]       = static_cast<double>(diagnostics.non_monotonic_count);
  q.metrics["max_gap_s"]                 = diagnostics.max_gap_s;
  q.metrics["gap_count"]                 = static_cast<double>(diagnostics.gap_count);

  if (diagnostics.sample_count <= 0) {
    add_rejection(q, "empty_dataset", "IMU dataset has no samples");
    set_failed(q);
    return q;
  }

  if (diagnostics.duplicate_timestamp_count > 0) {
    add_rejection(q, "duplicate_timestamps",
                  "duplicate timestamps detected");
    set_failed(q);
  }

  if (!diagnostics.timestamp_monotonic || diagnostics.non_monotonic_count > 0) {
    add_rejection(q, "non_monotonic_timestamps",
                  "non-monotonic timestamps detected");
    set_failed(q);
  }

  if (diagnostics.sample_count < lim.min_sample_count) {
    add_rejection(q, "insufficient_samples",
                  "sample count below minimum for profile");
    set_failed(q);
  }

  if (diagnostics.duration_s < lim.min_duration_s) {
    add_rejection(q, "insufficient_duration",
                  "recording duration below minimum for profile");
    set_failed(q);
  }

  if (diagnostics.sample_rate_hz <= 0.0) {
    add_rejection(q, "invalid_sample_rate", "sample rate is not positive");
    set_failed(q);
  }

  for (const auto& w : diagnostics.warnings) {
    maybe_warn(q, w);
  }
  for (const auto& r : diagnostics.rejection_reasons) {
    add_rejection(q, "dataset_diagnostics", r);
    set_failed(q);
  }

  const av::AllanAxisCurve* curves[] = {
      &allan.gyro_x,  &allan.gyro_y,  &allan.gyro_z,
      &allan.accel_x, &allan.accel_y, &allan.accel_z,
  };
  const char* names[] = {"x", "y", "z"};
  const char* families[] = {"gyro", "gyro", "gyro", "accel", "accel", "accel"};
  const av::AllanAxisNoise* noises[] = {
      &allan.gyro_x_noise,  &allan.gyro_y_noise,  &allan.gyro_z_noise,
      &allan.accel_x_noise, &allan.accel_y_noise, &allan.accel_z_noise,
  };

  for (int i = 0; i < 6; ++i) {
    const auto stats = curve_stats(*curves[i]);
    const std::string prefix = std::string(families[i]) + "_" + names[i % 3];
    q.metrics[prefix + "_finite_adev_count"] =
        static_cast<double>(stats.finite_tau);
    q.metrics[prefix + "_nan_adev_tail_count"] =
        static_cast<double>(stats.nan_adev_tail);

    if (stats.finite_tau < lim.min_finite_adev_per_axis) {
      add_rejection(q, "insufficient_finite_allan_points",
                    prefix + ": too few finite Allan deviation points");
      set_failed(q);
    }

    const auto& n = *noises[i];
    check_axis_fits(q, families[i], names[i % 3], n.random_walk_ok(),
                    n.rate_random_walk_ok(), n.bias_ok(), lim.fail_on_missing_fit);

    if (n.random_walk_ok() && !std::isfinite(n.random_walk)) {
      add_rejection(q, "non_finite_coefficient",
                    prefix + ": N coefficient is non-finite");
      set_failed(q);
    }
    if (n.rate_random_walk_ok() && !std::isfinite(n.rate_random_walk)) {
      add_rejection(q, "non_finite_coefficient",
                    prefix + ": K coefficient is non-finite");
      set_failed(q);
    }
    if (n.bias_ok() && !std::isfinite(n.bias_instability)) {
      add_rejection(q, "non_finite_coefficient",
                    prefix + ": B coefficient is non-finite");
      set_failed(q);
    }
  }

  for (const auto& w : allan.warnings) {
    maybe_warn(q, w);
  }

  return q;
}

}  // namespace mscal::calibration::imu_calibration
