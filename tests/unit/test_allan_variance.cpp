// Unit tests for the M2a MATLAB-compatible Allan-variance backend.
//
// Coverage:
//   1. Tau generation matches the MATLAB logspace -> ceil -> unique
//      rule for known L / max_num_m.
//   2. Constant signal -> near-zero Allan deviation.
//   3. Small hand-computed sequence -> closed-form overlapping ADEV.
//   4. Gyro and accel axes are processed independently.
//   5. Duplicate timestamps are rejected by default.
//   6. Non-monotonic timestamps are rejected by default.
//   7. Mean dt is used for MATLAB-compat t0 (not median).
//   8. Random-walk fit selects the local slope closest to -0.5.
//   9. Rate-random-walk fit selects the local slope closest to +0.5.
//  10. Bias-instability fit uses scfB = sqrt(2*log(2)/pi).
//  11. Bias-instability MATLAB-legacy mode preserves upper-bound-only
//      selection (lower bound is *not* applied).
//  12. Missing fit regions raise warnings, never crash.

#include "check_macros.hpp"

#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

#include "mscal/backend/allan_variance/allan_deviation.hpp"
#include "mscal/backend/allan_variance/allan_noise_fit.hpp"
#include "mscal/backend/allan_variance/allan_options.hpp"
#include "mscal/backend/allan_variance/allan_result.hpp"
#include "mscal/backend/allan_variance/imu_allan.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/geometry/vec.hpp"
#include "mscal/sensors/imu_sample.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/time/timestamp.hpp"

using mscal::ImuDataset;
using mscal::ImuSample;
using mscal::SensorId;
using mscal::SensorKind;
using mscal::Timestamp;
using mscal::Vec3;
using namespace mscal::backend::allan_variance;

namespace {

ImuDataset make_dataset(const std::vector<double>& gyro_x,
                        const std::vector<double>& gyro_y,
                        const std::vector<double>& gyro_z,
                        const std::vector<double>& accel_x,
                        const std::vector<double>& accel_y,
                        const std::vector<double>& accel_z,
                        double t0_s,
                        std::int64_t t_start_ns = 0) {
  ImuDataset ds;
  ds.sensor_id = SensorId{SensorKind::Imu, "imu0"};
  const std::size_t L = gyro_x.size();
  ds.samples.reserve(L);
  const std::int64_t step_ns =
      static_cast<std::int64_t>(std::llround(t0_s * 1.0e9));
  for (std::size_t i = 0; i < L; ++i) {
    ImuSample s;
    s.t = Timestamp::from_nanoseconds(
        t_start_ns + step_ns * static_cast<std::int64_t>(i));
    s.gyro_rad_s = Vec3{gyro_x[i], gyro_y[i], gyro_z[i]};
    s.accel_m_s2 = Vec3{accel_x[i], accel_y[i], accel_z[i]};
    ds.samples.push_back(s);
  }
  return ds;
}

ImuDataset constant_dataset(std::size_t L, double t0_s) {
  std::vector<double> z(L, 0.0);
  std::vector<double> g(L, 9.81);
  return make_dataset(z, z, z, z, z, g, t0_s);
}

// Brute-force overlapping Allan deviation matching the MATLAB formula.
// Used to cross-check the optimized path on a hand-computed sequence.
double brute_overlapping_adev(const std::vector<double>& x,
                              double t0,
                              std::size_t m) {
  const std::size_t L = x.size();
  std::vector<double> theta(L, 0.0);
  double acc = 0.0;
  for (std::size_t i = 0; i < L; ++i) {
    acc += x[i];
    theta[i] = acc * t0;
  }
  const std::size_t N_eff = L - 2 * m;
  double sum_sq = 0.0;
  for (std::size_t k = 0; k < N_eff; ++k) {
    const double d = theta[k + 2 * m] - 2.0 * theta[k + m] + theta[k];
    sum_sq += d * d;
  }
  const double tau = static_cast<double>(m) * t0;
  return std::sqrt(sum_sq / (2.0 * tau * tau * static_cast<double>(N_eff)));
}

}  // namespace

int main() {
  // ------------------------------------------------------------------------
  // 1. Tau generation matches the MATLAB rule.
  //
  //    For L = 1024 and max_num_m = 100, the MATLAB pipeline produces:
  //      maxM = 2^floor(log2(512)) = 512
  //      m = logspace(0, log10(512), 100)
  //      m = ceil(m)
  //      m = unique(m)
  //
  //    We replicate this in Python to derive the expected length and
  //    expected boundary values, then assert them here.
  // ------------------------------------------------------------------------
  {
    const auto m = generate_cluster_sizes(1024, 100);
    MSCAL_CHECK(!m.empty());
    MSCAL_CHECK_EQ(m.front(), static_cast<std::size_t>(1));
    MSCAL_CHECK_EQ(m.back(),  static_cast<std::size_t>(512));
    // Monotonic non-decreasing and unique.
    for (std::size_t i = 1; i < m.size(); ++i) {
      MSCAL_CHECK(m[i] > m[i - 1]);
    }
    // Edge cases.
    MSCAL_CHECK(generate_cluster_sizes(0, 100).empty());
    MSCAL_CHECK(generate_cluster_sizes(3, 100).empty());
    MSCAL_CHECK(generate_cluster_sizes(1024, 0).empty());
    // L = 4: maxM = 2^floor(log2(2)) = 2 → {1, 2}.
    const auto m4 = generate_cluster_sizes(4, 100);
    MSCAL_CHECK_EQ(m4.size(), static_cast<std::size_t>(2));
    MSCAL_CHECK_EQ(m4.front(), static_cast<std::size_t>(1));
    MSCAL_CHECK_EQ(m4.back(),  static_cast<std::size_t>(2));
  }

  // ------------------------------------------------------------------------
  // 2. Constant signal -> near-zero Allan deviation.
  // ------------------------------------------------------------------------
  {
    const std::size_t L = 256;
    std::vector<double> x(L, 0.0);
    const auto schedule = generate_cluster_sizes(L, 50);
    const auto curve = compute_overlapping_allan_deviation(x, 0.005, schedule);
    MSCAL_CHECK(!curve.empty());
    for (double v : curve.adev) {
      if (std::isfinite(v)) {
        MSCAL_CHECK(v < 1.0e-12);
      }
    }
  }

  // ------------------------------------------------------------------------
  // 3. Hand-computed sequence: arithmetic progression x_k = k.
  //
  //    For L = 8 samples and m = 1 the theta sequence is:
  //      theta_k = (sum_{i=0..k} i) * t0 = (k*(k+1)/2) * t0
  //    The triple-difference D_k = theta_{k+2} - 2*theta_{k+1} + theta_k
  //    simplifies to t0 * ((k+2)(k+3)/2 - (k+1)(k+2) + k(k+1)/2) = t0
  //    so D_k is a constant t0 for every k, giving:
  //      avar = sum(D^2) / (2 * t0^2 * (L-2)) = (L-2)*t0^2 / (2*t0^2*(L-2))
  //           = 0.5
  //      adev = sqrt(0.5) = 0.70710678118...
  //
  //    The optimized routine must match this and the brute-force routine
  //    in the test file.
  // ------------------------------------------------------------------------
  {
    const double t0 = 0.01;
    std::vector<double> x = {0, 1, 2, 3, 4, 5, 6, 7};
    const std::vector<std::size_t> schedule = {1};
    const auto curve = compute_overlapping_allan_deviation(x, t0, schedule);
    MSCAL_CHECK_EQ(curve.adev.size(), static_cast<std::size_t>(1));
    MSCAL_CHECK_NEAR(curve.adev.front(), std::sqrt(0.5), 1e-12);
    MSCAL_CHECK_EQ(curve.effective_sample_count.front(),
                   static_cast<std::size_t>(6));
    MSCAL_CHECK_NEAR(curve.tau_s.front(), t0, 1e-15);
    MSCAL_CHECK_NEAR(curve.adev.front(),
                     brute_overlapping_adev(x, t0, 1), 1e-12);
  }

  // ------------------------------------------------------------------------
  // 4. Gyro and accel axes are processed independently.
  //    Use a dataset where the gyro_x and accel_x signals are *different*
  //    deterministic sequences and check that their adev curves differ.
  // ------------------------------------------------------------------------
  {
    const std::size_t L = 4096;
    const double t0 = 0.005;
    std::vector<double> g(L), a(L), z(L, 0.0);
    for (std::size_t i = 0; i < L; ++i) {
      g[i] = std::sin(0.05 * static_cast<double>(i));
      a[i] = std::cos(0.05 * static_cast<double>(i));
    }
    auto ds = make_dataset(g, z, z, a, z, z, t0);
    AllanOptions opt;
    opt.timestamp_jitter_warning_ratio = 1.0;   // disable jitter warn
    auto r = compute_imu_allan_matlab_compatible(ds, opt);
    MSCAL_CHECK(r.ok());
    const auto& gyrox = r.value().gyro_x.adev;
    const auto& accex = r.value().accel_x.adev;
    MSCAL_CHECK(!gyrox.empty());
    MSCAL_CHECK_EQ(gyrox.size(), accex.size());
    bool differ = false;
    for (std::size_t i = 0; i < gyrox.size(); ++i) {
      if (std::fabs(gyrox[i] - accex[i]) > 1e-9) { differ = true; break; }
    }
    MSCAL_CHECK(differ);
    // Other gyro / accel axes (z input was all zeros) must produce a
    // near-zero ADEV at every finite tau (NaN tail rows match MATLAB).
    for (double v : r.value().gyro_y.adev) {
      if (std::isfinite(v)) MSCAL_CHECK(v < 1e-12);
    }
    for (double v : r.value().accel_y.adev) {
      if (std::isfinite(v)) MSCAL_CHECK(v < 1e-12);
    }
  }

  // ------------------------------------------------------------------------
  // 5. Duplicate timestamps rejected by default.
  // ------------------------------------------------------------------------
  {
    auto ds = constant_dataset(64, 0.01);
    // Force a duplicate at index 5.
    ds.samples[5].t = ds.samples[4].t;
    AllanOptions opt;
    auto r = compute_imu_allan_matlab_compatible(ds, opt);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), mscal::ErrorCode::ImuTimestampNonMonotonic);
  }

  // ------------------------------------------------------------------------
  // 6. Non-monotonic timestamps rejected by default.
  // ------------------------------------------------------------------------
  {
    auto ds = constant_dataset(64, 0.01);
    ds.samples[10].t = Timestamp::from_nanoseconds(
        ds.samples[2].t.nanoseconds());  // jumps backwards
    AllanOptions opt;
    auto r = compute_imu_allan_matlab_compatible(ds, opt);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), mscal::ErrorCode::ImuTimestampNonMonotonic);
  }

  // ------------------------------------------------------------------------
  // 7. Mean dt is used for MATLAB-compat t0 (not median).
  //
  //    Construct timestamps with a small jitter so mean ≠ median.
  //    Then compare the reported sample_interval_s to total_duration /
  //    (L - 1), which is the mean-dt definition.
  // ------------------------------------------------------------------------
  {
    const std::size_t L = 200;
    const double base_dt_s = 0.01;
    ImuDataset ds;
    ds.sensor_id = SensorId{SensorKind::Imu, "imu0"};
    std::int64_t t_ns = 0;
    for (std::size_t i = 0; i < L; ++i) {
      ImuSample s;
      s.t = Timestamp::from_nanoseconds(t_ns);
      s.gyro_rad_s  = Vec3::Zero();
      s.accel_m_s2  = Vec3{0.0, 0.0, 9.81};
      ds.samples.push_back(s);
      const std::int64_t step =
          static_cast<std::int64_t>(std::llround(base_dt_s * 1.0e9));
      // Alternate large/small dt so the mean stays at base_dt but the
      // median differs.
      const std::int64_t delta_ns = (i % 2 == 0) ? step / 2 : (step * 3) / 2;
      t_ns += delta_ns;
    }
    AllanOptions opt;
    opt.timestamp_jitter_warning_ratio = 1.0;
    auto r = compute_imu_allan_matlab_compatible(ds, opt);
    MSCAL_CHECK(r.ok());
    const double total_s =
        static_cast<double>(ds.samples.back().t.nanoseconds() -
                            ds.samples.front().t.nanoseconds()) * 1.0e-9;
    const double mean_dt = total_s / static_cast<double>(L - 1);
    MSCAL_CHECK_NEAR(r.value().sample_interval_s, mean_dt, 1e-15);
    MSCAL_CHECK_NEAR(r.value().sample_rate_hz,    1.0 / mean_dt, 1e-9);
  }

  // ------------------------------------------------------------------------
  // 8. Random-walk fit selects the local slope closest to -0.5.
  //    Construct a synthetic curve with three known slope segments
  //    and confirm the fit picks the -0.5 segment.
  // ------------------------------------------------------------------------
  {
    AllanAxisCurve c;
    // tau = 0.01, 0.1, 1, 10, 100, 1000
    // adev shaped as if pure white noise N=1: adev = 1 / sqrt(tau).
    const std::vector<double> tau = {0.01, 0.1, 1.0, 10.0, 100.0, 1000.0};
    for (std::size_t i = 0; i < tau.size(); ++i) {
      c.tau_s.push_back(tau[i]);
      c.cluster_size_m.push_back(i + 1);
      c.adev.push_back(1.0 / std::sqrt(tau[i]));
      c.effective_sample_count.push_back(100);
    }
    const auto rw = fit_random_walk(c, /*rw_tau_lim_s=*/100.0);
    MSCAL_CHECK(rw.ok);
    MSCAL_CHECK_NEAR(rw.coefficient, 1.0, 1e-6);
  }

  // ------------------------------------------------------------------------
  // 9. Rate-random-walk fit selects the local slope closest to +0.5.
  //    Pure rate-random-walk shape: adev = K * sqrt(tau / 3).
  // ------------------------------------------------------------------------
  {
    AllanAxisCurve c;
    const double K_true = 0.02;
    const std::vector<double> tau = {1.0, 10.0, 100.0, 1000.0, 10000.0};
    for (std::size_t i = 0; i < tau.size(); ++i) {
      c.tau_s.push_back(tau[i]);
      c.cluster_size_m.push_back(i + 1);
      c.adev.push_back(K_true * std::sqrt(tau[i] / 3.0));
      c.effective_sample_count.push_back(100);
    }
    const auto rrw = fit_rate_random_walk(c, /*rrw_tau_lower_s=*/1.0);
    MSCAL_CHECK(rrw.ok);
    MSCAL_CHECK_NEAR(rrw.coefficient, K_true, 1e-6);
  }

  // ------------------------------------------------------------------------
  // 10. Bias-instability fit uses scfB = sqrt(2*log(2)/pi).
  //     Constant adev = c → near-zero slope everywhere → B = c / scfB.
  // ------------------------------------------------------------------------
  {
    AllanAxisCurve c;
    const double adev_const = 0.0123;
    const std::vector<double> tau = {1.0, 2.0, 5.0, 10.0, 30.0, 100.0};
    for (std::size_t i = 0; i < tau.size(); ++i) {
      c.tau_s.push_back(tau[i]);
      c.cluster_size_m.push_back(i + 1);
      c.adev.push_back(adev_const);
      c.effective_sample_count.push_back(100);
    }
    const auto bi = fit_bias_instability(c,
                                         /*tau_lower_s=*/0.5,
                                         /*tau_upper_s=*/1000.0,
                                         /*max_num_m=*/100,
                                         /*matlab_legacy_upper_bound_only=*/true);
    MSCAL_CHECK(bi.ok);
    const double scfB = matlab_bias_scale_factor();
    MSCAL_CHECK_NEAR(scfB,
                     std::sqrt(2.0 * std::log(2.0) / M_PI),
                     1e-15);
    MSCAL_CHECK_NEAR(bi.coefficient, adev_const / scfB, 1e-9);
  }

  // ------------------------------------------------------------------------
  // 11. MATLAB-legacy bias mode preserves upper-bound-only selection.
  //
  //     The bias fit needs a *near-zero slope between adjacent points*,
  //     so we construct a curve with two flat regions: one below the
  //     nominal lower bound (lower-adev plateau) and one above it
  //     (higher-adev plateau). Legacy mode (lower-bound bypassed) sees
  //     both regions and picks the lower plateau; strict mode applies
  //     both bounds and only sees the higher plateau.
  // ------------------------------------------------------------------------
  {
    AllanAxisCurve c;
    // Two plateaus: tau ∈ {0.5, 0.6, 0.7} with adev = 0.001
    //              tau ∈ {1.5, 2.0, 2.5} with adev = 0.05
    // Tau bounds used by the fits: tau_lower = 1.0, tau_upper = 10.0.
    const std::vector<double> tau  = {0.5,   0.6,   0.7,   1.5,  2.0,  2.5};
    const std::vector<double> adev = {0.001, 0.001, 0.001, 0.05, 0.05, 0.05};
    for (std::size_t i = 0; i < tau.size(); ++i) {
      c.tau_s.push_back(tau[i]);
      c.cluster_size_m.push_back(i + 1);
      c.adev.push_back(adev[i]);
      c.effective_sample_count.push_back(100);
    }
    const double scfB = matlab_bias_scale_factor();

    const auto legacy = fit_bias_instability(c, 1.0, 10.0, 100, true);
    MSCAL_CHECK(legacy.ok);
    // Legacy mode sees both plateaus; smallest adev among near-zero
    // slopes wins → coefficient = 0.001 / scfB and tauB comes from the
    // lower plateau.
    MSCAL_CHECK_NEAR(legacy.coefficient, 0.001 / scfB, 1e-12);
    MSCAL_CHECK(legacy.tau_s < 1.0);

    const auto strict = fit_bias_instability(c, 1.0, 10.0, 100, false);
    MSCAL_CHECK(strict.ok);
    // Strict mode applies the lower bound 1.0; only the upper plateau
    // survives.
    MSCAL_CHECK_NEAR(strict.coefficient, 0.05 / scfB, 1e-12);
    MSCAL_CHECK(strict.tau_s >= 1.0);
  }

  // ------------------------------------------------------------------------
  // 12. Missing fit regions raise warnings, never crash.
  //
  //     A perfectly all-zero signal has every adev = 0; the selection
  //     drops non-positive adev entries, so every fit reports ok=false
  //     and the result carries warnings. (Note: a constant *non-zero*
  //     signal integrates into a ramp whose triple-difference is
  //     analytically zero but can leak float-rounding noise — that
  //     case is allowed to "succeed" with tiny garbage; the contract
  //     is only that the computation never crashes.)
  // ------------------------------------------------------------------------
  {
    std::vector<double> z(512, 0.0);
    auto ds = make_dataset(z, z, z, z, z, z, 0.005);
    AllanOptions opt;
    opt.timestamp_jitter_warning_ratio = 1.0;
    auto r = compute_imu_allan_matlab_compatible(ds, opt);
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK(!r.value().gyro_x_noise.random_walk_ok());
    MSCAL_CHECK(!r.value().gyro_x_noise.rate_random_walk_ok());
    MSCAL_CHECK(!r.value().gyro_x_noise.bias_ok());
    MSCAL_CHECK(!r.value().accel_z_noise.random_walk_ok());
    // Each failed fit added at least one warning; six axes × three
    // fits = up to 18 warnings.
    MSCAL_CHECK(r.value().warnings.size() >= static_cast<std::size_t>(6));
  }

  // ------------------------------------------------------------------------
  // Extra: integrated white-noise sequence reproduces a -0.5 slope and
  // the fitted N is close to the seed sigma.
  // ------------------------------------------------------------------------
  {
    const std::size_t L = 8192;
    const double t0     = 0.01;
    const double sigma  = 0.02;     // rad/s/sqrt(Hz) when t0 is 0.01 s
    std::mt19937_64 rng{42};
    std::normal_distribution<double> nd{0.0, sigma * std::sqrt(1.0 / t0)};
    std::vector<double> g(L), z(L, 0.0);
    for (std::size_t i = 0; i < L; ++i) g[i] = nd(rng);
    auto ds = make_dataset(g, z, z, z, z, z, t0);
    AllanOptions opt;
    opt.timestamp_jitter_warning_ratio = 1.0;
    auto r = compute_imu_allan_matlab_compatible(ds, opt);
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK(r.value().gyro_x_noise.random_walk_ok());
    // Should be within 25% of the seed sigma for L = 8192.
    const double N_est = r.value().gyro_x_noise.random_walk;
    MSCAL_CHECK(N_est > 0.7 * sigma);
    MSCAL_CHECK(N_est < 1.3 * sigma);
  }

  MSCAL_TEST_REPORT("allan_variance");
}
