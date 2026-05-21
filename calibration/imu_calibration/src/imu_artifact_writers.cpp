#include "mscal/calibration/imu_calibration/imu_artifact_writers.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

#include "mscal/io/yaml_io.hpp"
#include "mscal/reports/artifact_index.hpp"

namespace mscal::calibration::imu_calibration {
namespace fs = std::filesystem;

namespace {

void write_allan_curve_csv(const std::string& path,
                           const backend::allan_variance::ImuAllanResult& a) {
  std::ofstream f{path};
  if (!f) {
    throw std::runtime_error("cannot write " + path);
  }
  f << "tau_s,cluster_size_m,effective_sample_count,"
       "gyro_x_adev_rad_per_s,gyro_y_adev_rad_per_s,gyro_z_adev_rad_per_s,"
       "accel_x_adev_m_per_s2,accel_y_adev_m_per_s2,accel_z_adev_m_per_s2\n";
  f << std::setprecision(17);
  const std::size_t n = a.gyro_x.tau_s.size();
  for (std::size_t i = 0; i < n; ++i) {
    f << a.gyro_x.tau_s[i] << ","
      << a.gyro_x.cluster_size_m[i] << ","
      << a.gyro_x.effective_sample_count[i] << ","
      << a.gyro_x.adev[i] << ","
      << a.gyro_y.adev[i] << ","
      << a.gyro_z.adev[i] << ","
      << a.accel_x.adev[i] << ","
      << a.accel_y.adev[i] << ","
      << a.accel_z.adev[i] << "\n";
  }
}

void emit_noise_summary_row(std::ostream& f, const char* sensor_type,
                            const char* axis, const ImuNoiseAxisFit& fit) {
  const double tau_h = fit.bias_instability_tau_s / 3600.0;
  f << sensor_type << "," << axis << ","
    << fit.noise_density << ","
    << fit.noise_density_converted << ","
    << fit.random_walk << ","
    << fit.random_walk_converted << ","
    << fit.bias_instability << ","
    << fit.bias_instability_converted << ","
    << fit.bias_instability_tau_s << ","
    << tau_h << ","
    << fit.random_walk_fit_index << ","
    << fit.rate_random_walk_fit_index << ","
    << fit.bias_fit_index << ","
    << (fit.random_walk_ok ? "true" : "false") << ","
    << (fit.rate_random_walk_ok ? "true" : "false") << ","
    << (fit.bias_instability_ok ? "true" : "false") << "\n";
}

void write_allan_noise_summary_csv(const std::string& path,
                                   const ImuNoiseResult& r) {
  std::ofstream f{path};
  if (!f) {
    throw std::runtime_error("cannot write " + path);
  }
  f << "sensor_type,axis,random_walk,random_walk_converted,"
       "rate_random_walk,rate_random_walk_converted,bias_instability,"
       "bias_instability_converted,bias_instability_tau_s,"
       "bias_instability_tau_h,random_walk_fit_index,"
       "rate_random_walk_fit_index,bias_fit_index,random_walk_ok,"
       "rate_random_walk_ok,bias_instability_ok\n";
  f << std::setprecision(17);
  emit_noise_summary_row(f, "gyro", "x", r.gyro_x);
  emit_noise_summary_row(f, "gyro", "y", r.gyro_y);
  emit_noise_summary_row(f, "gyro", "z", r.gyro_z);
  emit_noise_summary_row(f, "accel", "x", r.accel_x);
  emit_noise_summary_row(f, "accel", "y", r.accel_y);
  emit_noise_summary_row(f, "accel", "z", r.accel_z);
}

}  // namespace

Status write_imu_calibration_artifacts_impl(const std::string& out_dir,
                                              const ImuCalibrationOutput& output) {
  try {
    const auto result_path = (fs::path{out_dir} / "result.yaml").string();
    const auto quality_path = (fs::path{out_dir} / "quality.yaml").string();
    const auto diag_path = (fs::path{out_dir} / "diagnostics.yaml").string();
    const auto curve_path = (fs::path{out_dir} / "allan_curve.csv").string();
    const auto summary_path =
        (fs::path{out_dir} / "allan_noise_summary.csv").string();
    const auto art_path = (fs::path{out_dir} / "artifacts.yaml").string();

    if (auto s = io::save_imu_noise_result_to_file(output.result, result_path);
        !s.ok()) {
      return s;
    }
    if (auto s = io::save_quality_report_to_file(output.quality, quality_path);
        !s.ok()) {
      return s;
    }
    if (auto s = io::save_diagnostics_to_file(output.diagnostics, diag_path);
        !s.ok()) {
      return s;
    }

    write_allan_curve_csv(curve_path, output.allan);
    write_allan_noise_summary_csv(summary_path, output.result);

    ArtifactIndex artifacts;
    artifacts.schema  = "mscal.artifacts.v1";
    artifacts.run_id  = output.result.run_id;
    artifacts.out_dir = out_dir;
    artifacts.named["result"]              = "result.yaml";
    artifacts.named["quality"]             = "quality.yaml";
    artifacts.named["diagnostics"]         = "diagnostics.yaml";
    artifacts.named["allan_curve"]         = "allan_curve.csv";
    artifacts.named["allan_noise_summary"] = "allan_noise_summary.csv";

    if (auto s = io::save_artifact_index_to_file(artifacts, art_path); !s.ok()) {
      return s;
    }
    return Status{};
  } catch (const std::exception& e) {
    return Status::fail(ErrorCode::IoError, e.what());
  }
}

}  // namespace mscal::calibration::imu_calibration
