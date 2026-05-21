// Unit tests for production IMU calibration orchestration (M2b).

#include "check_macros.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>

#include "mscal/backend/allan_variance/allan_result.hpp"
#include "mscal/calibration/imu_calibration/imu_calibration_options.hpp"
#include "mscal/calibration/imu_calibration/imu_calibration_runner.hpp"
#include "mscal/calibration/imu_calibration/imu_quality.hpp"
#include "mscal/calibration/imu_calibration/imu_unit_conversions.hpp"
#include "mscal/io/yaml_io.hpp"
#include "mscal/reports/diagnostics.hpp"
#include "mscal/sensors/imu_sample.hpp"

using mscal::ImuDataset;
using mscal::ImuDiagnostics;
using mscal::ImuNoiseAxisFit;
using mscal::ImuSample;
using mscal::QualityStatus;
using mscal::SensorId;
using mscal::SensorKind;
using mscal::Timestamp;
using mscal::Vec3;
using namespace mscal::calibration::imu_calibration;
namespace av = mscal::backend::allan_variance;

namespace {

ImuDataset make_constant_dataset(std::size_t n, double dt_s) {
  ImuDataset ds;
  ds.sensor_id = SensorId{SensorKind::Imu, "imu0"};
  ds.samples.reserve(n);
  const auto step_ns = static_cast<std::int64_t>(std::llround(dt_s * 1.0e9));
  for (std::size_t i = 0; i < n; ++i) {
    ImuSample s;
    s.t = Timestamp::from_nanoseconds(step_ns * static_cast<std::int64_t>(i));
    s.gyro_rad_s  = Vec3{0.001, -0.002, 0.003};
    s.accel_m_s2  = Vec3{0.01, -0.02, 9.81};
    ds.samples.push_back(s);
  }
  return ds;
}

ImuDiagnostics make_diag_from_dataset(const ImuDataset& ds,
                                      const std::string& path) {
  ImuDiagnostics d;
  d.input_path   = path;
  d.sensor_id    = ds.sensor_id;
  d.sample_count = static_cast<std::int64_t>(ds.samples.size());
  if (ds.samples.size() >= 2) {
    const double dt = ds.samples[1].t.seconds() - ds.samples[0].t.seconds();
    d.median_dt_s     = dt;
    d.sample_rate_hz  = 1.0 / dt;
    d.duration_s =
        ds.samples.back().t.seconds() - ds.samples.front().t.seconds();
  }
  d.timestamp_monotonic = true;
  return d;
}

av::AllanAxisCurve make_curve_with_nan_tail() {
  av::AllanAxisCurve c;
  c.tau_s = {1.0, 2.0, 4.0};
  c.cluster_size_m = {1, 2, 4};
  c.effective_sample_count = {100, 80, 0};
  c.adev = {0.01, 0.005, std::numeric_limits<double>::quiet_NaN()};
  return c;
}

}  // namespace

int main() {
  // Unit conversions (ErrorModel.m).
  MSCAL_CHECK_NEAR(gyro_noise_density_to_deg_per_sqrt_hour(1.0), 180.0 / M_PI * 60.0,
                   1e-9);
  MSCAL_CHECK_NEAR(gyro_rate_random_walk_to_deg_per_sqrt_hour(60.0),
                   180.0 / M_PI, 1e-6);
  MSCAL_CHECK_NEAR(gyro_bias_instability_to_deg_per_hour(1.0 / 3600.0),
                   180.0 / M_PI, 1e-6);
  MSCAL_CHECK_NEAR(accel_noise_density_to_m_per_s_per_sqrt_hour(1.0), 60.0, 1e-9);
  MSCAL_CHECK_NEAR(accel_rate_random_walk_to_m_per_s2_per_sqrt_hour(60.0), 1.0, 1e-9);
  MSCAL_CHECK_NEAR(accel_bias_instability_to_mgal(0.00001), 1.0, 1e-6);

  // Map backend noise to result axis fit.
  av::AllanAxisNoise n;
  n.random_walk      = 1e-4;
  n.rate_random_walk = 2e-5;
  n.bias_instability = 3e-6;
  n.bias_instability_tau_s = 10.0;
  n.random_walk_fit_index = 1;
  n.rate_random_walk_fit_index = 2;
  n.bias_fit_index = 3;
  ImuNoiseAxisFit fit;
  map_gyro_axis_fit(fit, n);
  MSCAL_CHECK_NEAR(fit.noise_density, 1e-4, 1e-15);
  MSCAL_CHECK_NEAR(fit.random_walk, 2e-5, 1e-15);
  MSCAL_CHECK(fit.random_walk_ok);
  MSCAL_CHECK(fit.rate_random_walk_ok);
  MSCAL_CHECK(fit.bias_instability_ok);
  MSCAL_CHECK(std::isfinite(fit.noise_density_converted));

  // NaN tail preserved in CSV writer path (quality ignores for stats).
  av::ImuAllanResult allan;
  allan.gyro_x = make_curve_with_nan_tail();
  allan.gyro_y = allan.gyro_x;
  allan.gyro_z = allan.gyro_x;
  allan.accel_x = allan.gyro_x;
  allan.accel_y = allan.gyro_x;
  allan.accel_z = allan.gyro_x;
  allan.sample_count = 200;
  allan.sample_rate_hz = 100.0;
  ImuDiagnostics diag = make_diag_from_dataset(make_constant_dataset(200, 0.01),
                                             "/tmp/test.csv");
  auto q_relaxed = evaluate_imu_calibration_quality(diag, allan,
                                                  ImuQualityProfile::Relaxed);
  MSCAL_CHECK(q_relaxed.metrics.at("gyro_x_nan_adev_tail_count") >= 1.0);

  // Missing fit → warning under relaxed, not crash.
  allan.gyro_x_noise = {};
  auto q2 = evaluate_imu_calibration_quality(diag, allan, ImuQualityProfile::Relaxed);
  MSCAL_CHECK(q2.status == QualityStatus::PassedWithWarnings ||
              q2.status == QualityStatus::Failed);

  // Profile default vs relaxed on short dataset.
  ImuDataset short_ds = make_constant_dataset(40, 0.01);
  ImuDiagnostics short_diag = make_diag_from_dataset(short_ds, "/tmp/short.csv");
  ImuCalibrationOptions opt;
  opt.run_id = "unit-run";
  opt.profile = ImuQualityProfile::Relaxed;
  auto out_relaxed = run_imu_calibration(short_ds, short_diag, opt);
  MSCAL_CHECK(out_relaxed.ok());

  opt.profile = ImuQualityProfile::Default;
  auto out_default = run_imu_calibration(short_ds, short_diag, opt);
  MSCAL_CHECK(out_default.ok());
  MSCAL_CHECK(out_default.value().quality.status == QualityStatus::Failed);

  // run_id propagated to YAML outputs.
  ImuCalibrationOutput full = out_relaxed.value();
  full.result.run_id = "test-run-prop";
  full.diagnostics.run_id = "test-run-prop";
  full.quality.profile = "relaxed";
  const std::string out_dir = "/tmp/mscal_imu_cal_test_out";
  std::error_code ec;
  std::filesystem::create_directories(out_dir, ec);
  MSCAL_CHECK(write_imu_calibration_artifacts(out_dir, full).ok());
  auto yaml_txt =
      mscal::io::load_artifact_index_from_file(out_dir + "/artifacts.yaml");
  MSCAL_CHECK(yaml_txt.ok());
  MSCAL_CHECK(yaml_txt.value().run_id == "test-run-prop");
  MSCAL_CHECK(yaml_txt.value().named.count("result") == 1);
  MSCAL_CHECK(yaml_txt.value().named.count("allan_curve") == 1);
  MSCAL_CHECK(yaml_txt.value().named.count("allan_noise_summary") == 1);
  for (const auto& [key, rel] : yaml_txt.value().named) {
    const std::string path = out_dir + "/" + rel;
    MSCAL_CHECK(std::filesystem::is_regular_file(path));
    (void)key;
  }

  std::ifstream curve(out_dir + "/allan_curve.csv");
  MSCAL_CHECK(curve.good());
  std::string header;
  std::getline(curve, header);
  MSCAL_CHECK(header.find("tau_s") != std::string::npos);
  MSCAL_TEST_REPORT("imu_calibration");
}
