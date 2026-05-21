// Implementation of the format-neutral IMU diagnostics builder.
//
// The math here mirrors the inline computations that lived in the CSV
// adapter in M1: dt statistics, gap detection, gyro/accel norm stats.
// The CSV adapter delegates to this function (via load_imu_csv_from_*
// helpers), and future adapters (rosbag1/2, binary packet logs, …) will
// do the same. No CSV-specific knowledge appears below.

#include "mscal/adapters/common/imu_diagnostics_builder.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "mscal/geometry/vec.hpp"
#include "mscal/time/time_unit.hpp"
#include "mscal/time/timestamp.hpp"

namespace mscal::adapters::common {
namespace {

std::string to_lower(std::string s) {
  for (auto& c : s) {
    c = static_cast<char>(
        std::tolower(static_cast<unsigned char>(c)));
  }
  return s;
}

void update_norm_stats(const ::mscal::Vec3& v,
                       double& min_norm, double& max_norm,
                       double& sum, double& sum_sq, std::int64_t& n) {
  const double nv = v.norm();
  if (n == 0 || nv < min_norm) min_norm = nv;
  if (n == 0 || nv > max_norm) max_norm = nv;
  sum    += nv;
  sum_sq += nv * nv;
  ++n;
}

void finalize_norm_stats(std::int64_t n, double sum, double sum_sq,
                         double& mean, double& std_dev) {
  if (n <= 0) {
    mean = 0.0;
    std_dev = 0.0;
    return;
  }
  mean = sum / static_cast<double>(n);
  const double var = std::max(0.0,
      (sum_sq / static_cast<double>(n)) - mean * mean);
  std_dev = std::sqrt(var);
}

}  // namespace

::mscal::TimeUnit parse_time_unit_label(const std::string& label) noexcept {
  const std::string lc = to_lower(label);
  if (lc == "ns" || lc == "nanoseconds")  return ::mscal::TimeUnit::Nanoseconds;
  if (lc == "us" || lc == "microseconds") return ::mscal::TimeUnit::Microseconds;
  if (lc == "ms" || lc == "milliseconds") return ::mscal::TimeUnit::Milliseconds;
  return ::mscal::TimeUnit::Seconds;
}

std::string time_unit_label(::mscal::TimeUnit unit) noexcept {
  return std::string{::mscal::time_unit_name(unit)};
}

::mscal::ImuDiagnostics build_imu_diagnostics(
    const ::mscal::ImuDataset&     dataset,
    const ImuAdapterMetadata&      metadata,
    double                         gap_threshold_factor) {
  ::mscal::ImuDiagnostics d;
  d.input_path           = metadata.input_path;
  d.sensor_id            = dataset.sensor_id;
  d.inferred_time_unit   = parse_time_unit_label(metadata.timestamp_unit_inferred);
  d.timestamp_monotonic  = true;
  d.sample_count         = static_cast<std::int64_t>(dataset.samples.size());

  // Provenance warnings raised by the adapter feed directly into the
  // diagnostics warnings list so the user sees everything in one place.
  d.warnings           = metadata.warnings;
  d.rejection_reasons  = metadata.rejection_reasons;

  if (dataset.samples.empty()) {
    return d;
  }

  // ---- Timing ---------------------------------------------------------------
  const std::int64_t first_ns = dataset.samples.front().t.nanoseconds();
  const std::int64_t last_ns  = dataset.samples.back().t.nanoseconds();
  d.duration_s = static_cast<double>(last_ns - first_ns) * 1.0e-9;

  std::vector<double> dts;
  dts.reserve(dataset.samples.size() > 0 ? dataset.samples.size() - 1 : 0);
  std::int64_t non_mono = 0;
  std::int64_t dups     = 0;
  double max_pos_dt     = 0.0;
  for (std::size_t i = 1; i < dataset.samples.size(); ++i) {
    const std::int64_t dt_ns = dataset.samples[i].t.nanoseconds() -
                               dataset.samples[i - 1].t.nanoseconds();
    const double dt = static_cast<double>(dt_ns) * 1.0e-9;
    if (dt_ns < 0) {
      ++non_mono;
    } else if (dt_ns == 0) {
      ++dups;
    } else {
      dts.push_back(dt);
      if (dt > max_pos_dt) max_pos_dt = dt;
    }
  }
  d.non_monotonic_count       = non_mono;
  d.duplicate_timestamp_count = dups;
  d.timestamp_monotonic       = (non_mono == 0);
  d.max_gap_s                 = max_pos_dt;

  double median_dt = 0.0;
  if (!dts.empty()) {
    const std::size_t mid = dts.size() / 2;
    std::nth_element(dts.begin(),
                     dts.begin() + static_cast<std::ptrdiff_t>(mid),
                     dts.end());
    median_dt = dts[mid];
  }
  d.median_dt_s    = median_dt;
  d.sample_rate_hz = (median_dt > 0.0) ? (1.0 / median_dt) : 0.0;

  const double gap_threshold = (median_dt > 0.0)
                                   ? gap_threshold_factor * median_dt
                                   : 0.0;
  d.gap_threshold_s = gap_threshold;
  std::int64_t gap_count = 0;
  if (gap_threshold > 0.0) {
    for (double dt : dts) if (dt > gap_threshold) ++gap_count;
  }
  d.gap_count = gap_count;

  // ---- Norm statistics ------------------------------------------------------
  double g_min = 0.0, g_max = 0.0, g_sum = 0.0, g_sq = 0.0;
  double a_min = 0.0, a_max = 0.0, a_sum = 0.0, a_sq = 0.0;
  std::int64_t gn = 0, an = 0;
  for (const auto& s : dataset.samples) {
    update_norm_stats(s.gyro_rad_s,  g_min, g_max, g_sum, g_sq, gn);
    update_norm_stats(s.accel_m_s2,  a_min, a_max, a_sum, a_sq, an);
  }
  d.gyro_norm_min = g_min;
  d.gyro_norm_max = g_max;
  finalize_norm_stats(gn, g_sum, g_sq,
                      d.gyro_norm_mean, d.gyro_norm_std);
  d.accel_norm_min = a_min;
  d.accel_norm_max = a_max;
  finalize_norm_stats(an, a_sum, a_sq,
                      d.accel_norm_mean, d.accel_norm_std);

  if (d.duration_s <= 0.0) {
    d.warnings.push_back(
        metadata.input_path + ": non-positive total duration (" +
        std::to_string(d.duration_s) + " s)");
  }

  return d;
}

}  // namespace mscal::adapters::common
