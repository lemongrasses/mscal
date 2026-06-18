#include "mscal/calibration/imu_calibration/imu_artifact_writers.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

#include "mscal/io/yaml_io.hpp"
#include "mscal/reports/artifact_index.hpp"
#include "mscal/reports/quality_report.hpp"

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

// Emit one axis block in imu-allan-debug-compatible YAML format.
// ImuNoiseAxisFit mapping:
//   noise_density  = N (ARW/VRW) — written as N_raw
//   random_walk    = K (ARRW)    — written as K_raw
//   bias_instability = B         — written as B_raw
void emit_yaml_axis(std::ostream& f, const char* family, const char* axis,
                    const ImuNoiseAxisFit& fit, bool is_gyro) {
  f << family << "_" << axis << ":\n";
  f << "  N_raw: " << fit.noise_density << "\n";
  f << "  K_raw: " << fit.random_walk << "\n";
  f << "  B_raw: " << fit.bias_instability << "\n";
  f << "  B_tau_s: " << fit.bias_instability_tau_s << "\n";
  f << "  B_tau_h: " << (fit.bias_instability_tau_s / 3600.0) << "\n";
  if (is_gyro) {
    f << "  N_unit_raw: rad/s/sqrt(Hz)\n";
    f << "  K_unit_raw: rad/s*sqrt(Hz)\n";
    f << "  B_unit_raw: rad/s\n";
    f << "  N_converted: " << fit.noise_density_converted
      << "  # deg/sqrt(h)\n";
    f << "  K_converted: " << fit.random_walk_converted
      << "  # deg/s*sqrt(h)\n";
    f << "  B_converted: " << fit.bias_instability_converted
      << "  # deg/h\n";
  } else {
    f << "  N_unit_raw: (m/s^2)/sqrt(Hz)\n";
    f << "  K_unit_raw: (m/s^2)*sqrt(Hz)\n";
    f << "  B_unit_raw: m/s^2\n";
    f << "  N_converted: " << fit.noise_density_converted
      << "  # (m/s)/sqrt(h)\n";
    f << "  K_converted: " << fit.random_walk_converted
      << "  # (m/s^2)/sqrt(h)\n";
    f << "  B_converted: " << fit.bias_instability_converted
      << "  # mGal\n";
  }
  f << "  fit_ok: { N: " << (fit.random_walk_ok ? "true" : "false")
    << ", K: "           << (fit.rate_random_walk_ok ? "true" : "false")
    << ", B: "           << (fit.bias_instability_ok ? "true" : "false")
    << " }\n";
}

void write_allan_noise_summary_yaml(const std::string& path,
                                    const ImuNoiseResult& r) {
  std::ofstream f{path};
  if (!f) {
    throw std::runtime_error("cannot write " + path);
  }
  f << std::setprecision(17);
  f << "schema: mscal.imu_allan_noise.v1\n";
  f << "sensor_id: " << r.sensor_id.id() << "\n";
  f << "run_id: " << r.run_id << "\n";
  f << "sample_count: " << r.sample_count << "\n";
  f << "sample_rate_hz: " << r.sample_rate_hz << "\n";
  f << "duration_s: " << r.duration_s << "\n";
  f << "matlab_compatible_overlapping: true\n";
  emit_yaml_axis(f, "gyro",  "x", r.gyro_x,  true);
  emit_yaml_axis(f, "gyro",  "y", r.gyro_y,  true);
  emit_yaml_axis(f, "gyro",  "z", r.gyro_z,  true);
  emit_yaml_axis(f, "accel", "x", r.accel_x, false);
  emit_yaml_axis(f, "accel", "y", r.accel_y, false);
  emit_yaml_axis(f, "accel", "z", r.accel_z, false);
  f << "warnings:\n";
  if (r.warnings.empty()) {
    f << "  []\n";
  } else {
    for (const auto& w : r.warnings) {
      f << "  - " << w << "\n";
    }
  }
}

void write_calibration_report_md(const std::string& path,
                                  const ImuNoiseResult& r,
                                  const QualityReport& quality) {
  std::ofstream f{path};
  if (!f) {
    throw std::runtime_error("cannot write " + path);
  }
  f << "# IMU Allan Calibration Report\n\n";

  f << "| Field | Value |\n";
  f << "|-------|-------|\n";
  f << "| sensor_id | " << r.sensor_id.to_string() << " |\n";
  f << "| run_id | " << r.run_id << " |\n";
  if (!r.input_path.empty()) {
    f << "| input | " << r.input_path << " |\n";
  }
  if (r.sample_count > 0) {
    f << "| sample_count | " << r.sample_count << " |\n";
    f << "| sample_rate_hz | " << r.sample_rate_hz << " |\n";
    f << "| duration_s | " << r.duration_s << " |\n";
  }
  f << "| quality | " << quality_status_name(quality.status) << " |\n";
  f << "\n";

  f << "## Output files\n\n";
  f << "- `allan_curve.csv` — per-axis Allan deviation curve data\n";
  f << "- `allan_noise_summary.csv` — noise parameter table (CSV)\n";
  f << "- `allan_noise_summary.yaml` — noise parameter table (YAML)\n";
  f << "- `result.yaml` — full numerical result\n";
  f << "- `quality.yaml` — quality gate results\n";
  f << "- `diagnostics.yaml` — dataset diagnostics\n";
  f << "\n";

  f << "## Noise summary\n\n";
  f << "| Parameter | Axis | Value (raw SI) | Converted | Unit |\n";
  f << "|-----------|------|----------------|-----------|------|\n";

  auto row = [&](const char* param, const char* axis, double raw, double conv,
                 const char* raw_unit, const char* conv_unit) {
    f << "| " << param << " | " << axis
      << " | " << raw
      << " | " << conv
      << " | " << raw_unit << " / " << conv_unit << " |\n";
  };

  struct AxisEntry { const char* label; const ImuNoiseAxisFit* fit; bool gyro; };
  const AxisEntry axes[] = {
    {"gyro x",   &r.gyro_x,   true},
    {"gyro y",   &r.gyro_y,   true},
    {"gyro z",   &r.gyro_z,   true},
    {"accel x",  &r.accel_x,  false},
    {"accel y",  &r.accel_y,  false},
    {"accel z",  &r.accel_z,  false},
  };

  for (const auto& ax : axes) {
    if (ax.gyro) {
      row("noise density",    ax.label, ax.fit->noise_density,
          ax.fit->noise_density_converted, "rad/s/sqrt(Hz)", "deg/sqrt(h)");
      row("random walk",      ax.label, ax.fit->random_walk,
          ax.fit->random_walk_converted,   "rad/s*sqrt(Hz)", "deg/s*sqrt(h)");
      row("bias instability", ax.label, ax.fit->bias_instability,
          ax.fit->bias_instability_converted, "rad/s", "deg/h");
    } else {
      row("noise density",    ax.label, ax.fit->noise_density,
          ax.fit->noise_density_converted, "(m/s^2)/sqrt(Hz)", "(m/s)/sqrt(h)");
      row("random walk",      ax.label, ax.fit->random_walk,
          ax.fit->random_walk_converted,   "(m/s^2)*sqrt(Hz)", "(m/s^2)/sqrt(h)");
      row("bias instability", ax.label, ax.fit->bias_instability,
          ax.fit->bias_instability_converted, "m/s^2", "mGal");
    }
  }
  f << "\n";

  if (!quality.warnings.empty()) {
    f << "## Warnings\n\n";
    for (const auto& w : quality.warnings) {
      f << "- " << w << "\n";
    }
    f << "\n";
  }

  if (!r.warnings.empty()) {
    f << "## Allan computation warnings\n\n";
    for (const auto& w : r.warnings) {
      f << "- " << w << "\n";
    }
    f << "\n";
  }

  f << "Allan curve data: see `allan_curve.csv`.\n";
  f << "Noise summary: see `allan_noise_summary.yaml` or `allan_noise_summary.csv`.\n";
}

}  // namespace

Status write_imu_calibration_artifacts_impl(const std::string& out_dir,
                                              const ImuCalibrationOutput& output) {
  try {
    const auto result_path    = (fs::path{out_dir} / "result.yaml").string();
    const auto quality_path   = (fs::path{out_dir} / "quality.yaml").string();
    const auto diag_path      = (fs::path{out_dir} / "diagnostics.yaml").string();
    const auto curve_path     = (fs::path{out_dir} / "allan_curve.csv").string();
    const auto summary_csv    = (fs::path{out_dir} / "allan_noise_summary.csv").string();
    const auto summary_yaml   = (fs::path{out_dir} / "allan_noise_summary.yaml").string();
    const auto report_path    = (fs::path{out_dir} / "calibration_report.md").string();
    const auto art_path       = (fs::path{out_dir} / "artifacts.yaml").string();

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
    write_allan_noise_summary_csv(summary_csv, output.result);
    write_allan_noise_summary_yaml(summary_yaml, output.result);
    write_calibration_report_md(report_path, output.result, output.quality);

    ArtifactIndex artifacts;
    artifacts.schema           = "mscal.artifacts.v1";
    artifacts.calibration_type = "imu_allan";
    artifacts.sensor_id        = output.result.sensor_id.id();
    artifacts.run_id           = output.result.run_id;
    artifacts.out_dir          = out_dir;
    artifacts.named["result"]                 = "result.yaml";
    artifacts.named["quality"]                = "quality.yaml";
    artifacts.named["diagnostics"]            = "diagnostics.yaml";
    artifacts.named["allan_curve"]            = "allan_curve.csv";
    artifacts.named["allan_noise_summary"]    = "allan_noise_summary.csv";
    artifacts.named["allan_noise_summary_yaml"] = "allan_noise_summary.yaml";
    artifacts.named["calibration_report"]     = "calibration_report.md";

    if (auto s = io::save_artifact_index_to_file(artifacts, art_path); !s.ok()) {
      return s;
    }
    return Status{};
  } catch (const std::exception& e) {
    return Status::fail(ErrorCode::IoError, e.what());
  }
}

}  // namespace mscal::calibration::imu_calibration
